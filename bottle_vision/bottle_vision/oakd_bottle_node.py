import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import depthai as dai
import numpy as np
import rclpy
import torch
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from ultralytics import YOLO

from bottle_vision.region_pricing import lookup_region_pricing

# --- Config ---
MODEL_PATH = '/home/projects/yolov8n.pt'
BOTTLE_CLASS_ID = 39   # COCO class ID for 'bottle'
CONF_THRESH = 0.18
DEFAULT_FPS = 6
STREAM_PORT = 5000
ENABLE_DEPTH = True

torch.set_num_threads(1)
cv2.setNumThreads(1)


class MjpegStreamServer:
    def __init__(self, port=5000, fps=DEFAULT_FPS):
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._latest_jpeg = None
        self._fps = max(1, int(fps))
        ref = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                try:
                    while not ref._stop_event.is_set():
                        jpeg = ref.get_frame()
                        if jpeg is None:
                            time.sleep(0.05)
                            continue
                        self.wfile.write(
                            b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpeg + b'\r\n'
                        )
                        ref._stop_event.wait(1.0 / ref._fps)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass

            def log_message(self, format, *args):
                return

        self._server = ThreadingHTTPServer(('0.0.0.0', port), Handler)
        self._server.daemon_threads = True
        threading.Thread(target=self._server.serve_forever, daemon=True).start()

    def update(self, frame):
        ok, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if ok:
            with self._lock:
                self._latest_jpeg = buf.tobytes()

    def get_frame(self):
        with self._lock:
            return self._latest_jpeg

    def shutdown(self):
        self._stop_event.set()
        self._server.shutdown()
        self._server.server_close()


class OakDBottleNode(Node):
    def __init__(self):
        super().__init__('oakd_bottle_node')
        self.declare_parameter('enable_stream', False)
        self.declare_parameter('fps', DEFAULT_FPS)
        self.declare_parameter('override_lat', float('nan'))
        self.declare_parameter('override_lon', float('nan'))
        self.declare_parameter('copper_piece_lbs', 0.25)

        self.enable_stream = bool(self.get_parameter('enable_stream').value)
        self.fps = max(1, int(self.get_parameter('fps').value))
        self.override_lat = float(self.get_parameter('override_lat').value)
        self.override_lon = float(self.get_parameter('override_lon').value)
        self.copper_piece_lbs = float(self.get_parameter('copper_piece_lbs').value)

        self.det_pub = self.create_publisher(String, '/bottle_detections', 10)
        self.create_subscription(NavSatFix, '/fix', self.fix_cb, 10)
        self.create_subscription(String, '/mission_stats', self.stats_cb, 10)

        self._pricing_lock = threading.Lock()
        self._pricing = {
            'region_label': 'Locating...',
            'subdivision_code': '',
            'country_code': '',
            'bottle_usd': 0.05,
            'copper_usd': 1.00,
            'copper_spot_usd_lb': 5.00,
            'copper_live': False,
            'program': 'Loading',
            'source': 'INIT',
        }
        self._last_geo_lat = None
        self._last_geo_lon = None
        self._geo_inflight = False
        self._used_gps_fix = False
        self._mission_stats = {'total_usd': 0.0, 'copper': 0, 'bottles': 0, 'other': 0}

        # Start initial online lookup (override coords if given, else IP geolocation until GPS /fix arrives)
        has_override = not (math.isnan(self.override_lat) or math.isnan(self.override_lon))
        if has_override:
            self._trigger_region_lookup(self.override_lat, self.override_lon, from_gps=True)
        else:
            self._trigger_region_lookup(None, None, from_gps=False)

        self.model = YOLO(MODEL_PATH)
        self.streamer = MjpegStreamServer(STREAM_PORT, self.fps) if self.enable_stream else None
        self._last_det_log = 0.0

        # DepthAI v3 setup (USB 2.0)
        self.device = dai.Device(maxUsbSpeed=dai.UsbSpeed.HIGH)
        self.pipeline = dai.Pipeline(self.device)

        cam_rgb = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_A)
        rgb_out = cam_rgb.requestOutput(
            (640, 360), type=dai.ImgFrame.Type.BGR888p, fps=self.fps
        )
        self.q_rgb = rgb_out.createOutputQueue(maxSize=1, blocking=False)

        self.q_depth = None
        if ENABLE_DEPTH:
            left = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_B)
            right = self.pipeline.create(dai.node.Camera).build(dai.CameraBoardSocket.CAM_C)
            left_out = left.requestOutput((640, 400), fps=self.fps)
            right_out = right.requestOutput((640, 400), fps=self.fps)

            stereo = self.pipeline.create(dai.node.StereoDepth)
            stereo.setLeftRightCheck(True)
            stereo.setExtendedDisparity(True)
            left_out.link(stereo.left)
            right_out.link(stereo.right)
            rgb_out.link(stereo.inputAlignTo)
            self.q_depth = stereo.depth.createOutputQueue(maxSize=1, blocking=False)

        self.pipeline.start()
        self.timer = self.create_timer(1.0 / self.fps, self.process_frame)
        if self.enable_stream:
            self.get_logger().info(
                f'OAK-D Bottle Node running ({self.fps} FPS) | Stream: http://ucsdrobocar-148-04.local:{STREAM_PORT}'
            )
        else:
            self.get_logger().info(
                f'OAK-D Bottle Node running headless ({self.fps} FPS, live stream OFF)'
            )

    def _trigger_region_lookup(self, lat, lon, from_gps=False):
        with self._pricing_lock:
            if self._geo_inflight:
                return
            self._geo_inflight = True

        def worker():
            try:
                res = lookup_region_pricing(lat, lon, copper_piece_lbs=self.copper_piece_lbs, timeout=5.0)
                with self._pricing_lock:
                    self._pricing = res
                    if from_gps and lat is not None and lon is not None:
                        self._last_geo_lat = lat
                        self._last_geo_lon = lon
                        self._used_gps_fix = True
                self.get_logger().info(
                    f"Regional pricing updated [{res['source']}]: {res['region_label']} "
                    f"| copper_scrap=${res['copper_usd']:.2f} (spot ${res['copper_spot_usd_lb']:.2f}/lb) "
                    f"| plastic_bottle=${res['bottle_usd']:.2f} ({res['program']})"
                )
            except Exception as exc:
                self.get_logger().warn(f'Regional pricing lookup error: {exc}')
            finally:
                with self._pricing_lock:
                    self._geo_inflight = False

        threading.Thread(target=worker, daemon=True).start()

    def fix_cb(self, msg: NavSatFix):
        # Respect manual override_lat/lon if explicitly configured
        if not (math.isnan(self.override_lat) or math.isnan(self.override_lon)):
            return
        if msg.status.status < 0 or math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return
        lat, lon = float(msg.latitude), float(msg.longitude)
        if not self._used_gps_fix or self._last_geo_lat is None:
            self._trigger_region_lookup(lat, lon, from_gps=True)
            return
        # Re-query if moved > ~1 km (~0.009 deg)
        if abs(lat - self._last_geo_lat) > 0.009 or abs(lon - self._last_geo_lon) > 0.009:
            self._trigger_region_lookup(lat, lon, from_gps=True)

    def stats_cb(self, msg: String):
        try:
            self._mission_stats = json.loads(msg.data)
        except Exception:
            pass

    def classify_color_hsv(self, bgr_crop):
        if bgr_crop.size == 0:
            return 'unknown', -1.0
        h, w, _ = bgr_crop.shape
        inner = bgr_crop[int(h * 0.25):int(h * 0.75), int(w * 0.25):int(w * 0.75)]
        if inner.size == 0:
            return 'unknown', -1.0

        hsv = cv2.cvtColor(inner, cv2.COLOR_BGR2HSV)
        sat_mask = (hsv[:, :, 1] > 60) & (hsv[:, :, 2] > 50)
        white_mask = (hsv[:, :, 1] <= 65) & (hsv[:, :, 2] >= 115)

        sat_cnt = int(np.count_nonzero(sat_mask))
        white_cnt = int(np.count_nonzero(white_mask))
        total = inner.shape[0] * inner.shape[1]

        # White plastic bottle: low saturation, high brightness dominates inner crop
        if white_cnt >= max(15, int(total * 0.20)) and white_cnt >= sat_cnt * 1.5:
            return 'white', -1.0

        if sat_cnt >= 15:
            med_hue = float(np.median(hsv[:, :, 0][sat_mask]))
            if med_hue < 10 or med_hue > 170:
                return 'red', med_hue
            elif 20 <= med_hue <= 35:
                return 'yellow', med_hue
            elif 40 <= med_hue <= 85:
                return 'green', med_hue
            elif 95 <= med_hue <= 135:
                return 'blue', med_hue
            return 'unknown', med_hue

        if white_cnt >= 15:
            return 'white', -1.0
        return 'unknown', -1.0

    def get_median_depth_mm(self, depth_frame, x1, y1, x2, y2, frame_w, frame_h):
        if depth_frame is None:
            return None
        dh, dw = depth_frame.shape[:2]
        sx, sy = dw / float(frame_w), dh / float(frame_h)
        dx1, dy1 = int(x1 * sx), int(y1 * sy)
        dx2, dy2 = int(x2 * sx), int(y2 * sy)
        w, h = dx2 - dx1, dy2 - dy1
        roi = depth_frame[int(dy1 + h * 0.3):int(dy2 - h * 0.3),
                          int(dx1 + w * 0.3):int(dx2 - w * 0.3)]
        valid = roi[(roi > 200) & (roi < 5000)]
        return int(np.median(valid)) if valid.size > 0 else None

    def process_frame(self):
        if not self.pipeline.isRunning():
            return
        in_rgb = self.q_rgb.tryGet()
        if in_rgb is None:
            return

        frame = in_rgb.getCvFrame()
        frame_h, frame_w, _ = frame.shape

        depth_frame = None
        if self.q_depth is not None:
            in_depth = self.q_depth.tryGet()
            if in_depth is not None:
                depth_frame = in_depth.getFrame()

        # Mask bottom 32px so blue claw tips are never detected as bottles
        infer_frame = frame.copy()
        infer_frame[max(0, frame_h - 32):, :] = 0

        t0 = time.time()
        results = self.model.predict(
            infer_frame,
            classes=[BOTTLE_CLASS_ID],
            conf=CONF_THRESH,
            imgsz=512,
            verbose=False,
        )[0]
        ms = (time.time() - t0) * 1000.0

        with self._pricing_lock:
            pricing = dict(self._pricing)

        detections = []
        for box in results.boxes:
            x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
            x1, y1 = max(0, x1), max(0, y1)
            x2, y2 = min(frame_w, x2), min(frame_h, y2)
            # Ignore tiny/bottom-edge claw artifacts
            if (y2 - y1) < 35 or y1 > (frame_h - 60):
                continue

            conf = float(box.conf[0])
            color, med_hue = self.classify_color_hsv(frame[y1:y2, x1:x2])

            if color == 'blue':
                category = 'copper_scrap'
                cost_usd = round(float(pricing['copper_usd']), 2)
                box_bgr = (0, 165, 255)
                tag = 'COPPER'
            elif color == 'white':
                category = 'plastic_bottle'
                cost_usd = round(float(pricing['bottle_usd']), 2)
                box_bgr = (255, 255, 255)
                tag = 'BOTTLE'
            else:
                category = 'other'
                cost_usd = 0.00
                box_bgr = (0, 220, 140)
                tag = f'{color.upper()}'

            error_x = ((x1 + x2) / 2.0 - frame_w / 2.0) / (frame_w / 2.0)
            bottom_ratio = y2 / float(frame_h)
            z_mm = self.get_median_depth_mm(depth_frame, x1, y1, x2, y2, frame_w, frame_h)

            detections.append({
                'color': color,
                'category': category,
                'points': cost_usd,       # points = dollar amount (USD)
                'cost_usd': cost_usd,
                'region': pricing['region_label'],
                'program': pricing['program'],
                'conf': round(conf, 2),
                'error_x': round(error_x, 3),
                'z_mm': z_mm,
                'bottom_ratio': round(bottom_ratio, 3),
            })

            if self.streamer is not None:
                z_str = f'{z_mm}mm' if z_mm else 'N/A'
                label = f'{tag} ${cost_usd:.2f} ex:{error_x:+.2f} z:{z_str}'
                cv2.rectangle(frame, (x1, y1), (x2, y2), box_bgr, 2)
                cv2.putText(frame, label, (x1, max(20, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.48, box_bgr, 2)

        # Sort closest bottle first (fallback to bottom_ratio if depth is None)
        detections.sort(key=lambda d: d['z_mm'] if d['z_mm'] is not None else 99999)

        msg = String()
        msg.data = json.dumps(detections)
        self.det_pub.publish(msg)

        now = time.monotonic()
        if detections and (now - self._last_det_log) >= 1.0:
            self._last_det_log = now
            top = detections[0]
            self.get_logger().info(
                f"Detected {len(detections)} item(s) | closest: {top['color']}/{top['category']} "
                f"${top['cost_usd']:.2f} ex={top['error_x']:+.2f} z={top['z_mm']}mm ({ms:.0f}ms)"
            )

        if self.streamer is not None:
            st = self._mission_stats
            hud1 = (
                f"ROS2 | {ms:.0f}ms | Earned: ${st.get('total_usd', 0.0):.2f} "
                f"({st.get('copper', 0)} Cu, {st.get('bottles', 0)} bottle)"
            )
            hud2 = (
                f"{pricing['region_label']} [{pricing['source']}] | "
                f"Cu: ${pricing['copper_usd']:.2f} (${pricing['copper_spot_usd_lb']:.2f}/lb) | "
                f"Bottle: ${pricing['bottle_usd']:.2f}"
            )
            cv2.putText(frame, hud1, (10, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 255), 2)
            cv2.putText(frame, hud2, (10, 44),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.46, (200, 255, 200), 1)
            self.streamer.update(frame)

    def cleanup(self):
        if self.streamer is not None:
            self.streamer.shutdown()
        self.pipeline.stop()
        self.device.close()


def main(args=None):
    rclpy.init(args=args)
    node = OakDBottleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
