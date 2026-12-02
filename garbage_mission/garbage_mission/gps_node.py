import math
import socket
import threading
import time

import rclpy
from fusion_engine_client.messages import GNSSSatelliteMessage, PoseMessage, SolutionType
from fusion_engine_client.parsers import FusionEngineDecoder
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus


class GpsNode(Node):
    def __init__(self):
        super().__init__('gps_node')
        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 12345)

        self.host = str(self.get_parameter('host').value)
        self.port = int(self.get_parameter('port').value)
        self.pub = self.create_publisher(NavSatFix, '/fix', 10)

        self._stop = threading.Event()
        self._sock = None
        self._last_log = 0.0
        self._sats_used = 0
        self._sats_seen = 0

        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()

    def _read_loop(self):
        while not self._stop.is_set() and rclpy.ok():
            decoder = FusionEngineDecoder()
            try:
                sock = socket.create_connection((self.host, self.port), timeout=5.0)
                sock.settimeout(2.0)
                self._sock = sock
                self.get_logger().info(
                    f'Connected to p1_runner FusionEngine stream at {self.host}:{self.port}'
                )
                while not self._stop.is_set() and rclpy.ok():
                    try:
                        chunk = sock.recv(4096)
                    except socket.timeout:
                        continue
                    if not chunk:
                        raise ConnectionError('Stream closed by p1_runner')

                    for item in decoder.on_data(chunk):
                        # Handle both (header, msg) and [header, msg, raw_bytes] decoder formats
                        if isinstance(item, (tuple, list)):
                            fe_msg = item[1] if len(item) >= 2 else item[0]
                        else:
                            fe_msg = item
                        self._handle_message(fe_msg)

            except OSError as exc:
                if not self._stop.is_set():
                    self.get_logger().warn(f'Waiting for p1_runner at {self.host}:{self.port} ({exc})...')
                    time.sleep(1.5)
            finally:
                if self._sock is not None:
                    try:
                        self._sock.close()
                    except OSError:
                        pass
                    self._sock = None

    def _handle_message(self, fe_msg):
        if isinstance(fe_msg, GNSSSatelliteMessage):
            svs = getattr(fe_msg, 'svs', []) or []
            self._sats_seen = len(svs)
            self._sats_used = sum(1 for sv in svs if getattr(sv, 'in_solution', False))
        elif isinstance(fe_msg, PoseMessage):
            self._publish_pose(fe_msg)

    def _publish_pose(self, pose: PoseMessage):
        sol = pose.solution_type
        lla = pose.lla_deg
        lat = float(lla[0]) if lla is not None and len(lla) >= 3 else math.nan
        lon = float(lla[1]) if lla is not None and len(lla) >= 3 else math.nan
        alt = float(lla[2]) if lla is not None and len(lla) >= 3 else math.nan

        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'gps_link'
        msg.status.service = NavSatStatus.SERVICE_GPS

        invalid = (sol == SolutionType.Invalid) or math.isnan(lat) or math.isnan(lon)
        if invalid:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.latitude = math.nan
            msg.longitude = math.nan
            msg.altitude = math.nan
        else:
            if sol in (SolutionType.RTKFloat, SolutionType.RTKFixed):
                msg.status.status = NavSatStatus.STATUS_GBAS_FIX   # 2
            elif sol == SolutionType.DGPS:
                msg.status.status = NavSatStatus.STATUS_SBAS_FIX   # 1
            else:
                msg.status.status = NavSatStatus.STATUS_FIX        # 0
            msg.latitude = lat
            msg.longitude = lon
            msg.altitude = alt

        self.pub.publish(msg)

        now = time.monotonic()
        if now - self._last_log >= 1.5:
            self._last_log = now
            sol_name = getattr(sol, 'name', str(sol))
            if invalid:
                self.get_logger().info(
                    f'GPS [{sol_name} | used={self._sats_used} seen={self._sats_seen}] waiting for lock...'
                )
            else:
                self.get_logger().info(
                    f'GPS [{sol_name} | used={self._sats_used} seen={self._sats_seen}] '
                    f'lat={lat:.7f}, lon={lon:.7f}'
                )

    def cleanup(self):
        self._stop.set()
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass


def main(args=None):
    rclpy.init(args=args)
    node = GpsNode()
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