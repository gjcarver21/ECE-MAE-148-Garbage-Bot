import csv
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix


def approx_dist_m(lat1, lon1, lat2, lon2):
    dx = (lon2 - lon1) * math.cos(math.radians(lat1)) * 111320.0
    dy = (lat2 - lat1) * 111132.0
    return math.hypot(dx, dy)


class RecordPathNode(Node):
    def __init__(self):
        super().__init__('record_path')
        self.declare_parameter('output_file', '/home/projects/garbage_route.csv')
        self.declare_parameter('min_spacing_m', 0.35)
        self.declare_parameter('min_fix_status', 2)  # 2 = STATUS_GBAS_FIX (RTKFloat / RTKFixed only)

        self.output_file = self.get_parameter('output_file').value
        self.min_spacing = float(self.get_parameter('min_spacing_m').value)
        self.min_fix_status = int(self.get_parameter('min_fix_status').value)

        self.last_lat = None
        self.last_lon = None
        self.count = 0

        self.fp = open(self.output_file, 'w', newline='')
        self.writer = csv.writer(self.fp)
        self.writer.writerow(['lat', 'lon'])
        self.fp.flush()

        self.create_subscription(NavSatFix, '/fix', self.fix_cb, 10)
        self.get_logger().info(
            f'Recording to {self.output_file} (every {self.min_spacing}m, min_fix_status={self.min_fix_status}). '
            'Walk the route, Ctrl+C to finish.'
        )

    def fix_cb(self, msg: NavSatFix):
        if msg.status.status < self.min_fix_status or math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return

        lat, lon = msg.latitude, msg.longitude
        if self.last_lat is None or approx_dist_m(self.last_lat, self.last_lon, lat, lon) >= self.min_spacing:
            self.writer.writerow([f'{lat:.8f}', f'{lon:.8f}'])
            self.fp.flush()
            self.last_lat, self.last_lon = lat, lon
            self.count += 1
            self.get_logger().info(f'Saved waypoint #{self.count}: {lat:.7f}, {lon:.7f}')

    def cleanup(self):
        self.fp.close()
        self.get_logger().info(f'Finished recording {self.count} waypoints to {self.output_file}')


def main(args=None):
    rclpy.init(args=args)
    node = RecordPathNode()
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