import math
import re
import threading
import time

import rclpy
import serial
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

NMEA_GGA_RE = re.compile(r'\$(?:GN|GP)GGA,[^\r\n*]+\*[0-9A-Fa-f]{2}')

QUALITY_LABELS = {
    0: 'NO_FIX',
    1: 'GPS_STD',
    2: 'DGPS',
    4: 'RTK_FIXED',
    5: 'RTK_FLOAT',
}


def parse_gga(sentence: str):
    try:
        body, cs_hex = sentence[1:].split('*', 1)
        calc = 0
        for ch in body:
            calc ^= ord(ch)
        if calc != int(cs_hex, 16):
            return None

        parts = body.split(',')
        if len(parts) < 10:
            return None

        fix_q = int(parts[6]) if parts[6] else 0
        sats = int(parts[7]) if parts[7] else 0
        if fix_q == 0 or not parts[2] or not parts[4]:
            return (fix_q, sats, math.nan, math.nan, math.nan)

        lat_s, lat_d = parts[2], parts[3]
        lon_s, lon_d = parts[4], parts[5]
        lat = int(lat_s[:2]) + float(lat_s[2:]) / 60.0
        if lat_d == 'S':
            lat = -lat
        lon = int(lon_s[:3]) + float(lon_s[3:]) / 60.0
        if lon_d == 'W':
            lon = -lon
        alt = float(parts[9]) if parts[9] else 0.0
        return (fix_q, sats, lat, lon, alt)
    except (ValueError, IndexError):
        return None


class GpsNode(Node):
    def __init__(self):
        super().__init__('gps_node')
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 460800)

        self.port = self.get_parameter('port').value
        self.baud = int(self.get_parameter('baud').value)
        self.pub = self.create_publisher(NavSatFix, '/fix', 10)

        self._stop = threading.Event()
        self._last_log = 0.0
        self._ser = serial.Serial(self.port, self.baud, timeout=0.5)
        self._thread = threading.Thread(target=self._read_loop, daemon=True)
        self._thread.start()
        self.get_logger().info(f'GPS node listening on {self.port} @ {self.baud} baud')

    def _read_loop(self):
        while not self._stop.is_set() and rclpy.ok():
            try:
                raw = self._ser.readline()
                if not raw:
                    continue
                text = raw.decode('ascii', errors='ignore')
                for match in NMEA_GGA_RE.findall(text):
                    parsed = parse_gga(match)
                    if parsed is None:
                        continue
                    fix_q, sats, lat, lon, alt = parsed
                    self._publish_fix(fix_q, sats, lat, lon, alt)
            except serial.SerialException as exc:
                self.get_logger().error(f'Serial error: {exc}')
                time.sleep(0.5)

    def _publish_fix(self, fix_q, sats, lat, lon, alt):
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'gps_link'
        msg.status.service = NavSatStatus.SERVICE_GPS

        if fix_q == 0 or math.isnan(lat):
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.latitude = math.nan
            msg.longitude = math.nan
            msg.altitude = math.nan
        else:
            msg.status.status = (
                NavSatStatus.STATUS_GBAS_FIX if fix_q in (4, 5)
                else NavSatStatus.STATUS_FIX
            )
            msg.latitude = lat
            msg.longitude = lon
            msg.altitude = alt

        self.pub.publish(msg)

        now = time.monotonic()
        if now - self._last_log >= 2.0:
            self._last_log = now
            q_name = QUALITY_LABELS.get(fix_q, f'Q{fix_q}')
            if fix_q == 0:
                self.get_logger().info(f'GPS [{q_name} | sats={sats}] waiting for satellite lock...')
            else:
                self.get_logger().info(
                    f'GPS [{q_name} | sats={sats}] lat={lat:.7f}, lon={lon:.7f}'
                )

    def cleanup(self):
        self._stop.set()
        if self._ser and self._ser.is_open:
            self._ser.close()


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