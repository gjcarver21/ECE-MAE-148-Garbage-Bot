import csv
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String
from std_srvs.srv import Trigger


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class GarbageMissionNode(Node):
    def __init__(self):
        super().__init__('garbage_mission_node')

        # Mode & Route Parameters
        self.declare_parameter('gps_enabled', True)
        self.declare_parameter('route_file', '/home/projects/garbage_route.csv')
        self.declare_parameter('loop_route', True)

        # Driving & Steering Parameters
        self.declare_parameter('cruise_speed', 0.25)
        self.declare_parameter('approach_speed', 0.19)
        self.declare_parameter('steer_sign', -1.0)         # Flip to 1.0 if steering is inverted
        self.declare_parameter('vision_steer_gain', 1.5)
        self.declare_parameter('vision_steer_ki', 0.4)
        self.declare_parameter('vision_steer_kd', 0.25)
        self.declare_parameter('target_ex', -0.06)
        self.declare_parameter('steer_trim', 0.082)
        self.declare_parameter('gps_steer_gain', 2.0)
        self.declare_parameter('lookahead_m', 1.2)
        self.declare_parameter('wheelbase_m', 0.32)

        # Bottle Approach & Grab Parameters
        self.declare_parameter('bottle_trigger_mm', 4800)
        self.declare_parameter('grab_stop_mm', 555)
        self.declare_parameter('grab_bottom_ratio', 0.85)
        self.declare_parameter('confirm_frames', 1)
        self.declare_parameter('grab_hold_sec', 3.0)
        self.declare_parameter('cooldown_sec', 5.0)
        self.declare_parameter('target_strategy', 'closest')  # 'closest' or 'highest_points'
        self.declare_parameter('allow_unknown', True)

        # Hardware Grabber Parameters (set use_grabber:=true once grabber_node is running)
        self.declare_parameter('use_grabber', False)
        self.declare_parameter('grab_timeout_sec', 15.0)

        self.gps_enabled = bool(self.get_parameter('gps_enabled').value)
        self.route_file = self.get_parameter('route_file').value
        self.loop_route = bool(self.get_parameter('loop_route').value)
        self.cruise_speed = float(self.get_parameter('cruise_speed').value)
        self.approach_speed = float(self.get_parameter('approach_speed').value)
        self.steer_sign = float(self.get_parameter('steer_sign').value)
        self.vision_steer_gain = float(self.get_parameter('vision_steer_gain').value)
        self.vision_steer_ki = float(self.get_parameter('vision_steer_ki').value)
        self.vision_steer_kd = float(self.get_parameter('vision_steer_kd').value)
        self.target_ex = float(self.get_parameter('target_ex').value)
        self.steer_trim = float(self.get_parameter('steer_trim').value)
        self.gps_steer_gain = float(self.get_parameter('gps_steer_gain').value)
        self.lookahead_m = float(self.get_parameter('lookahead_m').value)
        self.wheelbase_m = float(self.get_parameter('wheelbase_m').value)
        self.bottle_trigger_mm = int(self.get_parameter('bottle_trigger_mm').value)
        self.grab_stop_mm = int(self.get_parameter('grab_stop_mm').value)
        self.grab_bottom_ratio = float(self.get_parameter('grab_bottom_ratio').value)
        self.confirm_frames = int(self.get_parameter('confirm_frames').value)
        self.grab_hold_sec = float(self.get_parameter('grab_hold_sec').value)
        self.cooldown_sec = float(self.get_parameter('cooldown_sec').value)
        self.target_strategy = self.get_parameter('target_strategy').value
        self.allow_unknown = bool(self.get_parameter('allow_unknown').value)
        self.use_grabber = bool(self.get_parameter('use_grabber').value)
        self.grab_timeout_sec = float(self.get_parameter('grab_timeout_sec').value)

        # GPS / Route State
        self.origin_lat = None
        self.origin_lon = None
        self.route_xy = []
        self.wp_idx = None
        self.x = None
        self.y = None
        self.yaw = None
        self.prev_hdg_x = None
        self.prev_hdg_y = None
        self.last_fix_time = 0.0

        if self.gps_enabled:
            self._load_route()

        # Vision & FSM State
        self.state = 'FOLLOW_GPS' if self.gps_enabled else 'IDLE_WAIT_BOTTLE'
        self.latest_target = None
        self.last_det_time = 0.0
        self.prev_ex = None
        self.prev_ex_time = 0.0
        self.ex_integral = 0.0
        self.consec_hits = 0
        self.state_enter_time = time.monotonic()
        self.cooldown_until = 0.0
        self.last_status_log = 0.0

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.stats_pub = self.create_publisher(String, '/mission_stats', 10)
        self.total_usd = 0.0
        self.copper_collected = 0
        self.bottles_collected = 0
        self.other_collected = 0
        self.grab_target = None
        self.pickup_client = self.create_client(Trigger, 'grabber/pickup')
        self.grab_future = None

        self.create_subscription(String, '/bottle_detections', self.det_cb, 10)
        self.create_subscription(NavSatFix, '/fix', self.fix_cb, 10)
        self.timer = self.create_timer(0.02, self.control_loop)  # 50 Hz

        self.get_logger().info(
            f'Mission Node ready | state={self.state} | gps_enabled={self.gps_enabled} '
            f'| speed={self.approach_speed:.2f} | trim={self.steer_trim:+.2f} '
            f'| target_ex={self.target_ex:+.2f} | kp={self.vision_steer_gain:.1f} '
            f'ki={self.vision_steer_ki:.1f} kd={self.vision_steer_kd:.2f} '
            f'| grab_stop={self.grab_stop_mm}mm | use_grabber={self.use_grabber}'
        )

    def _load_route(self):
        if not os.path.exists(self.route_file):
            self.get_logger().error(f'Route file not found: {self.route_file}')
            return
        latlons = []
        with open(self.route_file, 'r') as fp:
            reader = csv.DictReader(fp)
            for row in reader:
                latlons.append((float(row['lat']), float(row['lon'])))
        if len(latlons) < 2:
            self.get_logger().error('Route file needs at least 2 waypoints.')
            return
        self.origin_lat, self.origin_lon = latlons[0]
        self.route_xy = [self._latlon_to_xy(lat, lon) for lat, lon in latlons]
        self.get_logger().info(f'Loaded {len(self.route_xy)} GPS waypoints from {self.route_file}')

    def _latlon_to_xy(self, lat, lon):
        x = (lon - self.origin_lon) * math.cos(math.radians(self.origin_lat)) * 111320.0
        y = (lat - self.origin_lat) * 111132.0
        return (x, y)

    def _set_state(self, new_state):
        if new_state != self.state:
            self.get_logger().info(f'STATE: {self.state} -> {new_state}')
            self.state = new_state
            self.prev_ex = None
            self.ex_integral = 0.0
            self.state_enter_time = time.monotonic()
            if new_state == 'SIMULATED_GRAB':
                self.grab_future = None

    def fix_cb(self, msg: NavSatFix):
        if not self.gps_enabled or self.origin_lat is None:
            return
        if msg.status.status < 1 or math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return

        x, y = self._latlon_to_xy(msg.latitude, msg.longitude)
        self.x, self.y = x, y
        self.last_fix_time = time.monotonic()

        if self.prev_hdg_x is None:
            self.prev_hdg_x, self.prev_hdg_y = x, y
        else:
            dx = x - self.prev_hdg_x
            dy = y - self.prev_hdg_y
            if math.hypot(dx, dy) >= 0.20:
                self.yaw = math.atan2(dy, dx)
                self.prev_hdg_x, self.prev_hdg_y = x, y

        if self.wp_idx is None and self.route_xy:
            self.wp_idx = min(
                range(len(self.route_xy)),
                key=lambda i: math.hypot(self.route_xy[i][0] - x, self.route_xy[i][1] - y),
            )

    def _pick_target(self, detections):
        valid = []
        for d in detections:
            if not self.allow_unknown and d.get('points', 0) <= 0:
                continue
            z = d.get('z_mm')
            br = d.get('bottom_ratio', 0.0)
            if z is not None and z <= self.bottle_trigger_mm:
                valid.append(d)
            elif z is None and br >= 0.25:
                valid.append(d)

        if not valid:
            return None

        if self.target_strategy == 'highest_points':
            valid.sort(key=lambda d: (-d.get('points', 0), d.get('z_mm') or 99999))
        else:
            valid.sort(key=lambda d: (d.get('z_mm') or 99999, -d.get('bottom_ratio', 0.0)))
        return valid[0]

    def det_cb(self, msg: String):
        try:
            detections = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        target = self._pick_target(detections)
        if target is not None:
            self.latest_target = target
            self.last_det_time = time.monotonic()
            self.consec_hits += 1
        else:
            self.consec_hits = max(0, self.consec_hits - 1)

    def _publish_cmd(self, linear_x: float, angular_z: float):
        cmd = Twist()
        cmd.linear.x = float(linear_x)
        cmd.angular.z = float(clamp(angular_z + self.steer_trim, -1.0, 1.0))
        self.cmd_pub.publish(cmd)

    def _publish_stats(self):
        msg = String()
        msg.data = json.dumps({
            'total_usd': round(self.total_usd, 2),
            'copper': self.copper_collected,
            'bottles': self.bottles_collected,
            'other': self.other_collected,
        })
        self.stats_pub.publish(msg)

    def _finish_grab(self, now, label='SIMULATED GRAB COMPLETE'):
        if 'TIMED OUT' not in label and self.grab_target is not None:
            val = float(self.grab_target.get('points', 0.0))
            cat = self.grab_target.get('category', 'other')
            col = self.grab_target.get('color', 'unknown')
            reg = self.grab_target.get('region', '')
            self.total_usd = round(self.total_usd + val, 2)
            if cat == 'copper_scrap':
                self.copper_collected += 1
            elif cat == 'plastic_bottle':
                self.bottles_collected += 1
            else:
                self.other_collected += 1
            self._publish_stats()
            self.get_logger().info(
                f"{label} | {col} ({cat}) +${val:.2f} | Total: ${self.total_usd:.2f} "
                f"({self.copper_collected} copper, {self.bottles_collected} bottle) | {reg} "
                f"— {self.cooldown_sec:.0f}s lockout."
            )
        else:
            self.get_logger().info(
                f'{label} — {self.cooldown_sec:.0f}s bottle lockout active.'
            )
        self.cooldown_until = now + self.cooldown_sec
        self.consec_hits = 0
        self.latest_target = None
        self.grab_target = None
        self.grab_future = None
        self._set_state('FOLLOW_GPS' if self.gps_enabled else 'IDLE_WAIT_BOTTLE')

    def _compute_gps_cmd(self, now):
        if not self.route_xy or self.x is None or (now - self.last_fix_time) > 2.0:
            if now - self.last_status_log > 2.0:
                self.last_status_log = now
                self.get_logger().warn('Waiting for valid GPS fix / route...')
            return 0.0, 0.0

        n = len(self.route_xy)
        # Advance nearest waypoint within a forward window
        best_i = self.wp_idx
        best_d = float('inf')
        for step in range(min(30, n)):
            idx = (self.wp_idx + step) % n if self.loop_route else min(self.wp_idx + step, n - 1)
            d = math.hypot(self.route_xy[idx][0] - self.x, self.route_xy[idx][1] - self.y)
            if d < best_d:
                best_d = d
                best_i = idx
        if best_d > 2.5:
            # Car was moved / far off window -> re-lock to globally nearest waypoint
            best_i = min(range(n), key=lambda i: math.hypot(self.route_xy[i][0] - self.x, self.route_xy[i][1] - self.y))
        self.wp_idx = best_i

        # Non-loop end check
        if not self.loop_route and self.wp_idx >= n - 1:
            end_dist = math.hypot(self.route_xy[-1][0] - self.x, self.route_xy[-1][1] - self.y)
            if end_dist < 0.6:
                if now - self.last_status_log > 2.0:
                    self.last_status_log = now
                    self.get_logger().info('Reached final GPS waypoint. Holding stop.')
                return 0.0, 0.0

        # If heading isn't initialized yet, roll straight slowly ~20 cm to measure yaw
        if self.yaw is None:
            if now - self.last_status_log > 1.5:
                self.last_status_log = now
                self.get_logger().info('Rolling forward slowly to initialize GPS heading...')
            return self.approach_speed, 0.0

        # Find lookahead waypoint
        target_pt = self.route_xy[self.wp_idx]
        for step in range(n):
            idx = (self.wp_idx + step) % n if self.loop_route else min(self.wp_idx + step, n - 1)
            px, py = self.route_xy[idx]
            if math.hypot(px - self.x, py - self.y) >= self.lookahead_m:
                target_pt = (px, py)
                break
            target_pt = (px, py)

        angle_to_target = math.atan2(target_pt[1] - self.y, target_pt[0] - self.x)
        alpha = normalize_angle(angle_to_target - self.yaw)
        curvature = 2.0 * math.sin(alpha) / max(self.lookahead_m, 0.3)
        steer_rad = math.atan(self.wheelbase_m * curvature)
        angular_z = clamp(self.steer_sign * self.gps_steer_gain * steer_rad, -1.0, 1.0)
        return self.cruise_speed, angular_z

    def control_loop(self):
        now = time.monotonic()

        if self.state in ('IDLE_WAIT_BOTTLE', 'FOLLOW_GPS'):
            # Check for confirmed bottle target outside cooldown
            if now >= self.cooldown_until and self.consec_hits >= self.confirm_frames and self.latest_target:
                self.get_logger().info(
                    f"Locked onto {self.latest_target['color']} ({self.latest_target.get('category', 'item')}) "
                    f"(${float(self.latest_target.get('points', 0.0)):.2f}, z={self.latest_target['z_mm']}mm)"
                )
                self._set_state('APPROACH_BOTTLE')
                return

            if self.state == 'FOLLOW_GPS':
                lin, ang = self._compute_gps_cmd(now)
                self._publish_cmd(lin, ang)
            else:
                self._publish_cmd(0.0, 0.0)

        elif self.state == 'APPROACH_BOTTLE':
            # Lost bottle watchdog (with under-lens claw zone fallback)
            if self.latest_target is None or (now - self.last_det_time) > 0.4:
                lz = self.latest_target.get('z_mm') if self.latest_target else None
                lbr = self.latest_target.get('bottom_ratio', 0.0) if self.latest_target else 0.0
                if (lz is not None and lz <= 700) or (lz is None and lbr >= 0.78):
                    self._publish_cmd(0.0, 0.0)
                    self.get_logger().info(f'Bottle in under-lens claw zone (last z={lz}mm) -> grab')
                    self.grab_target = dict(self.latest_target) if self.latest_target else None
                    self._set_state('SIMULATED_GRAB')
                else:
                    self.get_logger().warn('Lost bottle during approach - resuming.')
                    self.consec_hits = 0
                    self._set_state('FOLLOW_GPS' if self.gps_enabled else 'IDLE_WAIT_BOTTLE')
                return

            t = self.latest_target
            z_mm = t.get('z_mm')
            br = t.get('bottom_ratio', 0.0)
            ex = t.get('error_x', 0.0)

            # Check claw pickup envelope (bottom_ratio fallback only when stereo depth drops out)
            if (z_mm is not None and z_mm <= self.grab_stop_mm) or (z_mm is None and br >= self.grab_bottom_ratio):
                self._publish_cmd(0.0, 0.0)
                self.get_logger().info(
                    f"IN CLAW RANGE! Stopping for grab | color={t['color']} "
                    f"cat={t.get('category', 'item')} val=${float(t.get('points', 0.0)):.2f} "
                    f"ex={ex:+.2f} z={z_mm}mm bottom={br:.2f}"
                )
                self.grab_target = dict(t)
                self._set_state('SIMULATED_GRAB')
                return

            # PID vision steering toward claw center (target_ex)
            err = ex - self.target_ex
            dex = 0.0
            if self.prev_ex is not None and (self.last_det_time - self.prev_ex_time) > 0.02:
                dex = clamp((ex - self.prev_ex) / (self.last_det_time - self.prev_ex_time), -1.5, 1.5)
            if self.last_det_time != self.prev_ex_time:
                dt = clamp(self.last_det_time - self.prev_ex_time, 0.0, 0.5) if self.prev_ex is not None else 0.0
                self.ex_integral = clamp(self.ex_integral + err * dt, -0.35, 0.35)
                self.prev_ex = ex
                self.prev_ex_time = self.last_det_time
            angular_z = clamp(
                -self.steer_sign * (
                    self.vision_steer_gain * err
                    + self.vision_steer_ki * self.ex_integral
                    + self.vision_steer_kd * dex
                ),
                -1.0,
                1.0,
            )
            self._publish_cmd(self.approach_speed, angular_z)

        elif self.state == 'SIMULATED_GRAB':
            self._publish_cmd(0.0, 0.0)
            elapsed = now - self.state_enter_time

            if self.use_grabber:
                if self.grab_future is None:
                    if self.pickup_client.service_is_ready():
                        self.get_logger().info('Calling grabber/pickup service...')
                        self.grab_future = self.pickup_client.call_async(Trigger.Request())
                    elif elapsed >= self.grab_hold_sec:
                        self.get_logger().warn('grabber/pickup service unavailable — falling back to simulated hold.')
                        self._finish_grab(now, 'SIMULATED GRAB COMPLETE')
                else:
                    if self.grab_future.done():
                        try:
                            res = self.grab_future.result()
                            self.get_logger().info(f'Grabber result: success={res.success} ({res.message})')
                        except Exception as exc:
                            self.get_logger().error(f'Grabber service call failed: {exc}')
                        self._finish_grab(now, 'GRAB COMPLETE')
                    elif elapsed >= self.grab_timeout_sec:
                        self.get_logger().warn(f'Grabber timed out after {self.grab_timeout_sec:.1f}s.')
                        self._finish_grab(now, 'GRAB TIMED OUT')
            elif elapsed >= self.grab_hold_sec:
                self._finish_grab(now, 'SIMULATED GRAB COMPLETE')

    def stop_car(self):
        self._publish_cmd(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = GarbageMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_car()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
