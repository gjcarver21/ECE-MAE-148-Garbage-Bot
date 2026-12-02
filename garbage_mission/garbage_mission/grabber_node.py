import time
import rclpy
import serial
from rclpy.node import Node
from std_srvs.srv import Trigger


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class GrabberNode(Node):
    def __init__(self):
        super().__init__('grabber_node')

        # Serial link to Pico (VESC typically uses /dev/ttyACM0)
        self.declare_parameter('port', '/dev/ttyACM1')
        self.declare_parameter('baud', 115200)

        # Pico channel numbers (match these to the servo pins)
        self.declare_parameter('twist_channel', 0)
        self.declare_parameter('grip_channel', 1)

        # Gripper degrees
        self.declare_parameter('grip_open_deg', 40.0)
        self.declare_parameter('grip_closed_deg', 110.0)

        # Twist degrees
        self.declare_parameter('twist_home_deg', 90.0)
        self.declare_parameter('twist_grab_deg', 90.0)
        self.declare_parameter('twist_carry_deg', 150.0)
        self.declare_parameter('twist_min_deg', 20.0)
        self.declare_parameter('twist_max_deg', 160.0)

        # Behavior
        self.declare_parameter('release_after_carry', False)
        self.declare_parameter('settle_s', 0.7)
        self.declare_parameter('slew_deg_per_s', 120.0)

        g = lambda n: self.get_parameter(n).value
        self.twist_ch = int(g('twist_channel'))
        self.grip_ch = int(g('grip_channel'))
        self.grip_open = float(g('grip_open_deg'))
        self.grip_closed = float(g('grip_closed_deg'))
        self.twist_home = float(g('twist_home_deg'))
        self.twist_grab = float(g('twist_grab_deg'))
        self.twist_carry = float(g('twist_carry_deg'))
        self.twist_min = float(g('twist_min_deg'))
        self.twist_max = float(g('twist_max_deg'))
        self.release_after = bool(g('release_after_carry'))
        self.settle = float(g('settle_s'))
        self.slew = float(g('slew_deg_per_s'))

        # Open the Pico serial port
        self.ser = serial.Serial(g('port'), int(g('baud')), timeout=0.1)
        time.sleep(0.5)

        # Move to stowed pose on startup
        self.angles = {self.twist_ch: self.twist_home, self.grip_ch: self.grip_open}
        self._write(self.twist_ch, self.twist_home)
        self._write(self.grip_ch, self.grip_open)

        self.create_service(Trigger, 'grabber/pickup', self.pickup_cb)
        self.create_service(Trigger, 'grabber/open', self.open_cb)
        self.create_service(Trigger, 'grabber/close', self.close_cb)
        self.create_service(Trigger, 'grabber/stow', self.stow_cb)
        self.get_logger().info(f'Grabber node ready on {g("port")}')

    def _write(self, ch, deg):
        """Send one angle command to the Pico: 'S <channel> <angle>'."""
        deg = clamp(deg, 0.0, 180.0)
        try:
            self.ser.write(f'S {ch} {deg:.1f}\n'.encode('ascii'))
        except serial.SerialException as e:
            self.get_logger().error(f'Pico serial error: {e}')
            raise
        self.angles[ch] = deg

    def _move(self, ch, target, lo=0.0, hi=180.0):
        """Ramp to target at slew_deg_per_s to avoid current spikes / jostling."""
        target = clamp(target, lo, hi)
        step_dt = 0.02
        step = max(0.1, self.slew * step_dt)
        cur = self.angles[ch]
        while abs(target - cur) > step:
            cur += step if target > cur else -step
            self._write(ch, cur)
            time.sleep(step_dt)
        self._write(ch, target)

    def _twist(self, deg):
        self._move(self.twist_ch, deg, self.twist_min, self.twist_max)

    def _grip(self, deg):
        lo, hi = sorted((self.grip_open, self.grip_closed))
        self._move(self.grip_ch, deg, lo, hi)

    def pickup_cb(self, req, res):
        try:
            self._grip(self.grip_open)
            self._twist(self.twist_grab)
            time.sleep(self.settle)
            self._grip(self.grip_closed)
            time.sleep(self.settle)
            self._twist(self.twist_carry)
            time.sleep(self.settle)
            if self.release_after:
                self._grip(self.grip_open)
                time.sleep(self.settle)
                self._twist(self.twist_home)
            res.success, res.message = True, 'pickup complete'
        except Exception as e:
            res.success, res.message = False, f'pickup failed: {e}'
        return res

    def open_cb(self, req, res):
        try:
            self._grip(self.grip_open)
            res.success, res.message = True, 'opened'
        except Exception as e:
            res.success, res.message = False, f'open failed: {e}'
        return res

    def close_cb(self, req, res):
        try:
            self._grip(self.grip_closed)
            res.success, res.message = True, 'closed'
        except Exception as e:
            res.success, res.message = False, f'close failed: {e}'
        return res

    def stow_cb(self, req, res):
        try:
            self._twist(self.twist_home)
            self._grip(self.grip_open)
            res.success, res.message = True, 'stowed'
        except Exception as e:
            res.success, res.message = False, f'stow failed: {e}'
        return res

    def cleanup(self):
        if self.ser and self.ser.is_open:
            self.ser.close()


def main(args=None):
    rclpy.init(args=args)
    node = GrabberNode()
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