import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool
from geometry_msgs.msg import Point, Twist


class FollowControllerNode(Node):
    def __init__(self):
        super().__init__('follow_controller_node')

        self.declare_parameter('kp_yaw', 1.0)
        self.declare_parameter('offset_enter', 0.2)
        self.declare_parameter('offset_exit', 0.06)
        self.declare_parameter('offset_smoothing_alpha', 0.5)
        self.declare_parameter('max_yaw', 0.6)
        self.declare_parameter('min_yaw_command', 0.22)
        self.declare_parameter('offset_bias', 0.0)
        self.declare_parameter('yaw_deadband', 0.10)

        self.declare_parameter('kp_strafe', 1.0)
        self.declare_parameter('strafe_deadband', 0.0)
        self.declare_parameter('max_strafe', 0.20)
        self.declare_parameter('min_strafe_command', 0.10)

        self.declare_parameter('far_threshold_m', 0.5)
        self.declare_parameter('near_threshold_m', 0.3)
        self.declare_parameter('forward_speed', 0.6)
        self.declare_parameter('backward_speed', 0.20)
        self.declare_parameter('max_valid_distance_m', 5.0)
        self.declare_parameter('lost_timeout_s', 0.3)
        self.declare_parameter('forward_hysteresis_m', 0.02)
        self.declare_parameter('back_hysteresis_m', 0.05)
        self.declare_parameter('far_full_m', 1.1)
        self.declare_parameter('near_full_m', 0.2)
        self.declare_parameter('min_forward_speed', 0.2)
        self.declare_parameter('min_backward_speed', 0.15)
        self.declare_parameter('distance_alpha', 0.3)


        self.far_full = self.get_parameter('far_full_m').value
        self.near_full = self.get_parameter('near_full_m').value
        self.min_forward = self.get_parameter('min_forward_speed').value
        self.min_backward = self.get_parameter('min_backward_speed').value
        self.distance_alpha = self.get_parameter('distance_alpha').value
        self.filtered_distance = 0.0
        self.fwd_hyst = self.get_parameter('forward_hysteresis_m').value
        self.back_hyst = self.get_parameter('back_hysteresis_m').value

        self.declare_parameter('lost_hold_s', 2.0)   
        self.declare_parameter('lost_taper_s', 1.0)    
        self.declare_parameter('enable_yaw', False)

        self.declare_parameter('accel_lin', 0.5)
        self.declare_parameter('accel_strafe', 0.5)
        self.declare_parameter('decel_factor', 1.5)
        self.declare_parameter('ki_strafe', 0.25)
        self.declare_parameter('kd_strafe', 0.04)
        self.declare_parameter('strafe_ref_distance_m', 0.8)
        self.strafe_ref = self.get_parameter('strafe_ref_distance_m', 0.3).value
        self.declare_parameter('i_limit', 0.07)  
        self.ki_strafe = self.get_parameter('ki_strafe').value
        self.kd_strafe = self.get_parameter('kd_strafe').value
        self.i_limit = self.get_parameter('i_limit').value
        self.strafe_i = 0.0
        self.prev_u = 0.0
        self.d_filt = 0.0
        self.pid_t = None
        self.new_sample = False
        self.accel_lin = self.get_parameter('accel_lin').value
        self.accel_strafe = self.get_parameter('accel_strafe').value
        self.decel_factor = self.get_parameter('decel_factor').value
        self.out_cmd = [0.0, 0.0, 0.0]
        self.last_tick = None

        self.lost_hold = self.get_parameter('lost_hold_s').value
        self.lost_taper = self.get_parameter('lost_taper_s').value
        self.enable_yaw = self.get_parameter('enable_yaw').value

        self.last_cmd = (0.0, 0.0, 0.0)
        self.last_seen = None
        self.filter_ready = False

        self.kp_yaw = self.get_parameter('kp_yaw').value
        self.offset_enter = self.get_parameter('offset_enter').value
        self.offset_exit = self.get_parameter('offset_exit').value
        self.smoothing_alpha = self.get_parameter('offset_smoothing_alpha').value
        self.max_yaw = self.get_parameter('max_yaw').value
        self.min_yaw_command = self.get_parameter('min_yaw_command').value
        self.offset_bias = self.get_parameter('offset_bias').value
        self.yaw_deadband = self.get_parameter('yaw_deadband').value

        self.kp_strafe = self.get_parameter('kp_strafe').value
        self.strafe_deadband = self.get_parameter('strafe_deadband').value
        self.max_strafe = self.get_parameter('max_strafe').value
        self.min_strafe_command = self.get_parameter('min_strafe_command').value

        self.far_threshold = self.get_parameter('far_threshold_m').value
        self.near_threshold = self.get_parameter('near_threshold_m').value
        self.forward_speed = self.get_parameter('forward_speed').value
        self.backward_speed = self.get_parameter('backward_speed').value
        self.max_valid_distance = self.get_parameter('max_valid_distance_m').value

        self.lost_timeout = self.get_parameter('lost_timeout_s').value

        self.target_locked = False
        self.position = None
        self.last_position_time = None
        self.last_state = None

        self.filtered_offset = 0.0
        self.is_turning = False
        self.distance_state = 'STOP'
        if self.far_full <= self.far_threshold or self.near_full >= self.near_threshold:
            self.get_logger().error('Konfigurasi salah: harus far_full_m > far_threshold_m dan near_full_m < near_threshold_m')

        self.create_subscription(Bool, '/vision/target_locked', self.locked_callback, 10)
        self.create_subscription(Point, '/vision/target_position', self.position_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_timer(1.0 / 20.0, self.control_loop)

        self.get_logger().info(
            f'Follow controller v3 (holonomic strafe) siap. Zona jarak: maju>{self.far_threshold}m, '
            f'mundur<{self.near_threshold}m')

    def locked_callback(self, msg):
        self.target_locked = msg.data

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

    def compute_yaw(self, e):
        u = self.soft_deadband(e, self.yaw_deadband)
        v = -self.kp_yaw * u
        return max(-self.max_yaw, min(self.max_yaw, v))

    def compute_strafe(self, e):
        t = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.05 if self.pid_t is None else min(max(t - self.pid_t, 0.001), 0.2)
        self.pid_t = t

        # gerbang zona lurus (hysteresis), tidak berubah
        if self.is_turning:
            if abs(e) < self.offset_exit:
                self.is_turning = False
        elif abs(e) > self.offset_enter:
            self.is_turning = True
            self.strafe_i = 0.0
            self.prev_u = self.soft_deadband(e, self.offset_exit)   # cegah D kick
            self.d_filt = 0.0
        if not self.is_turning:
            self.strafe_i = 0.0
            return 0.0

        u = self.soft_deadband(e, self.offset_exit)
        if u == 0.0:
            return 0.0

        # I dengan batas (anti-windup)
        self.strafe_i += u * dt
        if self.ki_strafe > 0.0:
            i_max = self.i_limit / self.ki_strafe
            self.strafe_i = max(-i_max, min(i_max, self.strafe_i))

        # D difilter
        d_raw = (u - self.prev_u) / dt
        self.prev_u = u
        self.d_filt = 0.7 * self.d_filt + 0.3 * d_raw

        pid = (self.kp_strafe * u + self.ki_strafe * self.strafe_i
               + self.kd_strafe * self.d_filt)

        sgn = -1.0 if u > 0 else 1.0            # offset + (kanan) -> linear.y negatif
        mag = max(0.0, pid * (1.0 if u > 0 else -1.0))   # D tidak boleh membalik arah
        return sgn * min(max(mag, self.min_strafe_command), self.max_strafe)

    @staticmethod
    def lerp_clamped(x, x0, x1, y0, y1):
        if abs(x1 - x0) < 1e-6:
            return y1
        t = max(0.0, min(1.0, (x - x0) / (x1 - x0)))
        t = t * t * (3.0 - 2.0 * t)
        return y0 + t * (y1 - y0)

    def compute_forward(self, d):
        s = self.distance_state
        far_stop = self.far_threshold - self.fwd_hyst
        near_stop = self.near_threshold + self.back_hyst

        if d > self.far_threshold or (s == 'FORWARD' and d > far_stop):
            self.distance_state = 'FORWARD'
            return self.lerp_clamped(d, self.far_threshold, self.far_full,
                                    self.min_forward, self.forward_speed)
        if d < self.near_threshold or (s == 'BACKWARD' and d < near_stop):
            self.distance_state = 'BACKWARD'
            return -self.lerp_clamped(d, self.near_threshold, self.near_full,
                                    self.min_backward, self.backward_speed)
        self.distance_state = 'STOP'
        return 0.0

    def ramp(self, prev, target, rate, dt):
        step = rate * dt
        if abs(target) < abs(prev):
            step *= self.decel_factor
        return prev + max(-step, min(step, target - prev))

    def reset_tracking(self):
        self.distance_state = 'STOP'
        self.is_turning = False
        self.filtered_offset = 0.0
        self.filter_ready = False
        self.last_cmd = (0.0, 0.0, 0.0)
        self.last_seen = None
        self.strafe_i = 0.0
        self.prev_u = 0.0
        self.d_filt = 0.0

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
                scale = min(1.0, distance / self.strafe_ref)
                cmd.linear.y = self.compute_strafe(self.filtered_offset * scale)
                if self.distance_state == 'BACKWARD':
                    cmd.linear.y = 0.0
                cmd.angular.z = (self.compute_yaw(self.filtered_offset)
                                if self.enable_yaw else 0.0)

                self.last_cmd = (cmd.linear.x, cmd.linear.y, cmd.angular.z)
                self.last_seen = now
                state = (f'MENGIKUTI (jarak_state={self.distance_state}, '
                        f'strafe={cmd.linear.y:.2f}, yaw={cmd.angular.z:.2f})')

        elif self.last_seen is not None:
            age = (now - self.last_seen).nanoseconds * 1e-9
            if age < self.lost_hold:
                self.is_turning = False
                self.strafe_i = 0.0
                taper = min(self.lost_taper, self.lost_hold)
                full_until = self.lost_hold - taper
                f = 1.0 if age <= full_until else (self.lost_hold - age) / taper
                cmd.linear.x = max(0.0,self.last_cmd[0]) * f
                cmd.linear.y = 0.0
                cmd.angular.z = self.last_cmd[2] * f
                state = 'HOLD (marker hilang sesaat)'
            else:
                self.reset_tracking()
        else:
            self.reset_tracking()

        # pembatas laju untuk SEMUA cabang (mengikuti, hold, hilang)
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