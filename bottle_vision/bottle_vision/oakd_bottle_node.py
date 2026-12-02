import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import depthai as dai
import numpy as np
import rclpy
import torch
from rclpy.node import Node
from std_msgs.msg import String
from ultralytics import YOLO

# --- Config ---
MODEL_PATH = '/home/projects/yolov8n.pt'
BOTTLE_CLASS_ID = 39   # COCO class ID for 'bottle'
CONF_THRESH = 0.18
DEFAULT_FPS = 6
STREAM_PORT = 5000
ENABLE_DEPTH = True

torch.set_num_threads(1)
cv2.setNumThreads(1)

COLOR_POINTS = {
    'red': 10,
    'blue': 5,
    'green': 3,
    'yellow': 1,
    'unknown': 0,
}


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

        self.enable_stream = bool(self.get_parameter('enable_stream').value)
        self.fps = max(1, int(self.get_parameter('fps').value))

        self.det_pub = self.create_publisher(String, '/bottle_detections', 10)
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

    def classify_color_hsv(self, bgr_crop):
        if bgr_crop.size == 0:
            return 'unknown', -1.0
        h, w, _ = bgr_crop.shape
        inner = bgr_crop[int(h * 0.25):int(h * 0.75), int(w * 0.25):int(w * 0.75)]
        if inner.size == 0:
            return 'unknown', -1.0

        hsv = cv2.cvtColor(inner, cv2.COLOR_BGR2HSV)
        mask = (hsv[:, :, 1] > 60) & (hsv[:, :, 2] > 50)
        if np.count_nonzero(mask) < 15:
            return 'unknown', -1.0

        med_hue = float(np.median(hsv[:, :, 0][mask]))
        if med_hue < 10 or med_hue > 170:
            return 'red', med_hue
        elif 20 <= med_hue <= 35:
            return 'yellow', med_hue
        elif 40 <= med_hue <= 85:
            return 'green', med_hue
        elif 95 <= med_hue <= 135:
            return 'blue', med_hue
        return 'unknown', med_hue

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

        t0 = time.time()
        results = self.model.predict(
            frame,
            classes=[BOTTLE_CLASS_ID],
            conf=CONF_THRESH,
            imgsz=512,
            verbose=False,
        )[0]
        ms = (time.time() - t0) * 1000.0

        detections = []
        for box in results.boxes:
            x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
            x1, y1 = max(0, x1), max(0, y1)
            x2, y2 = min(frame_w, x2), min(frame_h, y2)

            conf = float(box.conf[0])
            color, med_hue = self.classify_color_hsv(frame[y1:y2, x1:x2])
            points = COLOR_POINTS[color]
            error_x = ((x1 + x2) / 2.0 - frame_w / 2.0) / (frame_w / 2.0)
            bottom_ratio = y2 / float(frame_h)
            z_mm = self.get_median_depth_mm(depth_frame, x1, y1, x2, y2, frame_w, frame_h)

            detections.append({
                'color': color,
                'points': points,
                'conf': round(conf, 2),
                'error_x': round(error_x, 3),
                'z_mm': z_mm,
                'bottom_ratio': round(bottom_ratio, 3),
            })

            if self.streamer is not None:
                z_str = f'{z_mm}mm' if z_mm else 'N/A'
                label = f'{color}({points}pt) H:{med_hue:.0f} ex:{error_x:+.2f} z:{z_str}'
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.putText(frame, label, (x1, max(20, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 0), 2)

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
                f"Detected {len(detections)} bottle(s) | closest: {top['color']} "
                f"ex={top['error_x']:+.2f} z={top['z_mm']}mm ({ms:.0f}ms)"
            )

        if self.streamer is not None:
            cv2.putText(frame, f'ROS2 | Infer: {ms:.0f}ms', (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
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