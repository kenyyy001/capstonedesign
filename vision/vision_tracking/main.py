import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point, Twist


class FollowControllerNode(Node):
    def __init__(self):
        super().__init__('follow_controller_node')

        # strafe: P murni + deadband lunak (tanpa gerbang, tanpa PID)
        self.declare_parameter('kp_strafe', 0.5)
        self.declare_parameter('strafe_deadband', 0.08)
        self.declare_parameter('max_strafe', 0.20)
        self.declare_parameter('min_strafe_command', 0.0)
        self.declare_parameter('offset_smoothing_alpha', 0.3)
        self.declare_parameter('offset_bias', 0.0)

        # yaw (nonaktif)
        self.declare_parameter('enable_yaw', False)
        self.declare_parameter('kp_yaw', 1.0)
        self.declare_parameter('yaw_deadband', 0.10)
        self.declare_parameter('max_yaw', 0.6)

        # jarak
        self.declare_parameter('far_threshold_m', 0.5)
        self.declare_parameter('near_threshold_m', 0.3)
        self.declare_parameter('far_full_m', 1.1)
        self.declare_parameter('near_full_m', 0.2)
        self.declare_parameter('forward_speed', 0.6)
        self.declare_parameter('min_forward_speed', 0.2)
        self.declare_parameter('backward_speed', 0.25)
        self.declare_parameter('min_backward_speed', 0.18)
        self.declare_parameter('forward_hysteresis_m', 0.02)
        self.declare_parameter('back_hysteresis_m', 0.15)
        self.declare_parameter('distance_alpha', 0.3)
        self.declare_parameter('max_valid_distance_m', 5.0)
        self.declare_parameter('back_lockout_s', 0.8)

        # kehilangan marker
        self.declare_parameter('lost_timeout_s', 0.3)
        self.declare_parameter('lost_hold_s', 1.0)
        self.declare_parameter('lost_taper_s', 0.5)

        # pembatas laju
        self.declare_parameter('accel_lin', 0.5)
        self.declare_parameter('accel_strafe', 0.8)
        self.declare_parameter('decel_factor', 1.5)

        g = lambda n: self.get_parameter(n).value
        self.back_lockout = g('back_lockout_s')
        self.no_forward_until = 0.0
        self.kp_strafe = g('kp_strafe')
        self.strafe_deadband = g('strafe_deadband')
        self.max_strafe = g('max_strafe')
        self.min_strafe_command = g('min_strafe_command')
        self.smoothing_alpha = g('offset_smoothing_alpha')
        self.offset_bias = g('offset_bias')
        self.enable_yaw = g('enable_yaw')
        self.kp_yaw = g('kp_yaw')
        self.yaw_deadband = g('yaw_deadband')
        self.max_yaw = g('max_yaw')
        self.far_threshold = g('far_threshold_m')
        self.near_threshold = g('near_threshold_m')
        self.far_full = g('far_full_m')
        self.near_full = g('near_full_m')
        self.forward_speed = g('forward_speed')
        self.min_forward = g('min_forward_speed')
        self.backward_speed = g('backward_speed')
        self.min_backward = g('min_backward_speed')
        self.fwd_hyst = g('forward_hysteresis_m')
        self.back_hyst = g('back_hysteresis_m')
        self.distance_alpha = g('distance_alpha')
        self.max_valid_distance = g('max_valid_distance_m')
        self.lost_timeout = g('lost_timeout_s')
        self.lost_hold = g('lost_hold_s')
        self.lost_taper = g('lost_taper_s')
        self.accel_lin = g('accel_lin')
        self.accel_strafe = g('accel_strafe')
        self.decel_factor = g('decel_factor')

        if self.far_full <= self.far_threshold or self.near_full >= self.near_threshold:
            self.get_logger().error(
                'Konfigurasi salah: harus far_full_m > far_threshold_m dan near_full_m < near_threshold_m')

        self.position = None
        self.last_position_time = None
        self.new_sample = False
        self.last_state = None
        self.last_seen = None
        self.last_cmd = (0.0, 0.0, 0.0)
        self.filter_ready = False
        self.filtered_offset = 0.0
        self.filtered_distance = 0.0
        self.distance_state = 'STOP'
        self.out_cmd = [0.0, 0.0, 0.0]
        self.last_tick = None

        self.create_subscription(Point, '/vision/target_position', self.position_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / 20.0, self.control_loop)

        self.get_logger().info(
            f'Follow controller siap. maju>{self.far_threshold}m, mundur<{self.near_threshold}m')

    def position_callback(self, msg):
        self.position = msg
        self.last_position_time = self.get_clock().now()
        self.new_sample = True

    def position_is_fresh(self):
        if self.last_position_time is None:
            return False
        age = (self.get_clock().now() - self.last_position_time).nanoseconds * 1e-9
        return age < self.lost_timeout

    @staticmethod
    def soft_deadband(e, db):
        if abs(e) <= db:
            return 0.0
        return e - math.copysign(db, e)

    @staticmethod
    def lerp_clamped(x, x0, x1, y0, y1):
        if abs(x1 - x0) < 1e-6:
            return y1
        t = max(0.0, min(1.0, (x - x0) / (x1 - x0)))
        t = t * t * (3.0 - 2.0 * t)
        return y0 + t * (y1 - y0)

    def compute_yaw(self, e):
        u = self.soft_deadband(e, self.yaw_deadband)
        return max(-self.max_yaw, min(self.max_yaw, -self.kp_yaw * u))

    def compute_strafe(self, e):
        u = self.soft_deadband(e, self.strafe_deadband)
        if u == 0.0:
            return 0.0
        mag = min(self.max_strafe, max(self.min_strafe_command, self.kp_strafe * abs(u)))
        return -math.copysign(mag, u)      # offset + (kanan) -> linear.y negatif

    def compute_forward(self, d):
        s = self.distance_state
        now_s = self.get_clock().now().nanoseconds * 1e-9
        far_stop = self.far_threshold - self.fwd_hyst
        near_stop = self.near_threshold + self.back_hyst

        in_back = d < self.near_threshold or (s == 'BACKWARD' and d < near_stop)
        if s == 'BACKWARD' and not in_back:
            self.no_forward_until = now_s + self.back_lockout   # baru selesai mundur

        if in_back:
            self.distance_state = 'BACKWARD'
            return -self.lerp_clamped(d, self.near_threshold, self.near_full,
                                  self.min_backward, self.backward_speed)

        if d > self.far_threshold or (s == 'FORWARD' and d > far_stop):
            if now_s < self.no_forward_until:
                self.distance_state = 'STOP'
                return 0.0
            self.distance_state = 'FORWARD'
            return self.lerp_clamped(d, self.far_threshold, self.far_full,
                                 self.min_forward, self.forward_speed)

        self.distance_state = 'STOP'
        return 0.0

    def ramp(self, prev, target, rate, dt):
        step = rate * dt
        if abs(target) < abs(prev):
            step *= self.decel_factor
        return prev + max(-step, min(step, target - prev))

    def reset_tracking(self):
        self.distance_state = 'STOP'
        self.filter_ready = False
        self.filtered_offset = 0.0
        self.last_cmd = (0.0, 0.0, 0.0)
        self.last_seen = None

    def control_loop(self):
        cmd = Twist()
        state = 'HILANG'
        now = self.get_clock().now()

        if self.position is not None and self.position_is_fresh():
            offset_raw = self.position.x - self.offset_bias

            if not self.filter_ready:
                self.filtered_offset = offset_raw
                self.filtered_distance = self.position.y
                self.filter_ready = True
                self.new_sample = False
            elif self.new_sample:
                self.new_sample = False
                a = self.smoothing_alpha
                self.filtered_offset = a * offset_raw + (1.0 - a) * self.filtered_offset
                self.filtered_distance += self.distance_alpha * (self.position.y - self.filtered_distance)

            distance = self.filtered_distance

            if 0.0 < distance <= self.max_valid_distance:
                cmd.linear.x = self.compute_forward(distance)
                cmd.linear.y = self.compute_strafe(self.filtered_offset)
                if self.distance_state == 'BACKWARD':
                    cmd.linear.y = 0.0
                cmd.angular.z = (self.compute_yaw(self.filtered_offset)
                                 if self.enable_yaw else 0.0)

                self.last_cmd = (cmd.linear.x, cmd.linear.y, cmd.angular.z)
                self.last_seen = now
                state = (f'MENGIKUTI ({self.distance_state}, '
                         f'strafe={cmd.linear.y:.2f}, yaw={cmd.angular.z:.2f})')

        elif self.last_seen is not None:
            age = (now - self.last_seen).nanoseconds * 1e-9
            if age < self.lost_hold:
                taper = min(self.lost_taper, self.lost_hold)
                full_until = self.lost_hold - taper
                f = 1.0 if age <= full_until else (self.lost_hold - age) / taper
                cmd.linear.x = max(0.0, self.last_cmd[0]) * f   # tidak pernah mundur buta
                self.get_logger().info(
                    f'd={distance:.2f} {self.distance_state} vx={cmd.linear.x:.2f}',
                    throttle_duration_sec=0.3)
                cmd.linear.y = 0.0
                cmd.angular.z = self.last_cmd[2] * f
                state = 'HOLD (marker hilang sesaat)'
            else:
                self.reset_tracking()
        else:
            self.reset_tracking()

        t = now.nanoseconds * 1e-9
        dt = 0.05 if self.last_tick is None else min(max(t - self.last_tick, 0.0), 0.2)
        self.last_tick = t
        self.out_cmd[0] = self.ramp(self.out_cmd[0], cmd.linear.x, self.accel_lin, dt)
        self.out_cmd[1] = self.ramp(self.out_cmd[1], cmd.linear.y, self.accel_strafe, dt)
        self.out_cmd[2] = self.ramp(self.out_cmd[2], cmd.angular.z, self.accel_strafe, dt)
        cmd.linear.x, cmd.linear.y, cmd.angular.z = self.out_cmd

        self.cmd_pub.publish(cmd)

        if state != self.last_state:
            self.get_logger().info(f'Status: {state}')
            self.last_state = state


def main(args=None):
    rclpy.init(args=args)
    node = FollowControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()