import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Point, Twist


class FollowControllerNode(Node):
    def __init__(self):
        super().__init__('follow_controller_node')

        # ---------- parameter mengikuti (sama seperti sebelumnya) ----------
        self.declare_parameter('kp_yaw', 1.0)
        self.declare_parameter('offset_smoothing_alpha', 0.3)
        self.declare_parameter('max_yaw', 0.6)
        self.declare_parameter('offset_bias', 0.0)
        self.declare_parameter('yaw_deadband', 0.10)
        self.declare_parameter('enable_yaw', False)

        self.declare_parameter('kp_strafe', 0.5)
        self.declare_parameter('strafe_deadband', 0.08)
        self.declare_parameter('max_strafe', 0.20)

        self.declare_parameter('far_threshold_m', 0.5)
        self.declare_parameter('near_threshold_m', 0.3)
        self.declare_parameter('forward_speed', 0.35)
        self.declare_parameter('backward_speed', 0.2)
        self.declare_parameter('max_valid_distance_m', 5.0)
        self.declare_parameter('lost_timeout_s', 0.5)
        self.declare_parameter('back_hysteresis_m', 0.10)

        # ---------- parameter BARU: perilaku saat marker hilang ----------
        self.declare_parameter('coast_s', 0.5)           # lama meluncur pelan setelah hilang
        self.declare_parameter('side_threshold', 0.3)    # |offset| >= ini = hilang lewat tepi gambar
        self.declare_parameter('wait_no_side_s', 1.5)    # diam dulu jika hilang di tengah gambar
        self.declare_parameter('close_lost_m', 0.45)     # jarak terakhir < ini = jangan cari, diam saja
        self.declare_parameter('search_yaw', 0.40)       # kecepatan putar saat mencari (rad/s)
        self.declare_parameter('search_step_s', 0.5)     # lama satu putaran pendek
        self.declare_parameter('search_pause_s', 0.6)    # lama diam di antara putaran
        self.declare_parameter('search_first_s', 4.0)    # durasi cari ke sisi terakhir
        self.declare_parameter('search_second_s', 8.0)   # durasi cari ke sisi sebaliknya

        gp = lambda n: self.get_parameter(n).value

        self.kp_yaw = gp('kp_yaw')
        self.smoothing_alpha = gp('offset_smoothing_alpha')
        self.max_yaw = gp('max_yaw')
        self.offset_bias = gp('offset_bias')
        self.yaw_deadband = gp('yaw_deadband')
        self.enable_yaw = gp('enable_yaw')

        self.kp_strafe = gp('kp_strafe')
        self.strafe_deadband = gp('strafe_deadband')
        self.max_strafe = gp('max_strafe')

        self.far_threshold = gp('far_threshold_m')
        self.near_threshold = gp('near_threshold_m')
        self.forward_speed = gp('forward_speed')
        self.backward_speed = gp('backward_speed')
        self.max_valid_distance = gp('max_valid_distance_m')
        self.lost_timeout = gp('lost_timeout_s')
        self.back_hyst = gp('back_hysteresis_m')

        self.coast_s = gp('coast_s')
        self.side_threshold = gp('side_threshold')
        self.wait_no_side = gp('wait_no_side_s')
        self.close_lost = gp('close_lost_m')
        self.search_yaw = gp('search_yaw')
        self.search_step = gp('search_step_s')
        self.search_pause = gp('search_pause_s')
        self.search_first = gp('search_first_s')
        self.search_second = gp('search_second_s')

        # ---------- kondisi internal ----------
        self.target_locked = False
        self.position = None
        self.last_position_time = None
        self.last_state = None

        self.filtered_offset = 0.0
        self.filter_ready = False
        self.distance_state = 'STOP'

        # data "terakhir kali marker terlihat"
        self.has_seen = False
        self.last_offset = 0.0
        self.last_distance = 0.0
        self.last_forward = 0.0
        self.lost_start = None

        self.create_subscription(Bool, '/vision/target_locked', self.locked_callback, 10)
        self.create_subscription(Point, '/vision/target_position', self.position_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/follow/state', 10)

        self.create_timer(1.0 / 20.0, self.control_loop)
        self.get_logger().info('Follow controller v4 (dengan perilaku marker hilang) siap.')

    # ------------------------------------------------------------------
    def locked_callback(self, msg):
        self.target_locked = msg.data

    def position_callback(self, msg):
        self.position = msg
        self.last_position_time = self.get_clock().now()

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
        u = self.soft_deadband(e, self.strafe_deadband)
        v = -self.kp_strafe * u
        return max(-self.max_strafe, min(self.max_strafe, v))

    def compute_forward(self, distance):
        s = self.distance_state
        if s == 'BACKWARD':
            if distance >= self.near_threshold + self.back_hyst:
                s = 'STOP'
        elif distance < self.near_threshold:
            s = 'BACKWARD'
        elif distance > self.far_threshold:
            s = 'FORWARD'
        else:
            s = 'STOP'
        self.distance_state = s

        if s == 'FORWARD':
            return self.forward_speed
        if s == 'BACKWARD':
            return -self.backward_speed
        return 0.0

    # ------------------------------------------------------------------
    def handle_lost(self, cmd, age):
        """Dipanggil saat marker tidak terlihat. 'age' = detik sejak hilang.
        Mengisi cmd dan mengembalikan nama status."""

        # 1) Meluncur singkat: maju pelan lalu turun linear ke 0, tanpa geser samping
        if age < self.coast_s:
            f = 1.0 - age / self.coast_s
            cmd.linear.x = max(0.0, self.last_forward) * f
            return 'MELUNCUR'

        # 2) Terakhir terlihat sangat dekat: kemungkinan keluar bingkai. Diam saja.
        if self.last_distance < self.close_lost:
            return 'TUNGGU_DEKAT'

        t = age - self.coast_s

        # 3) Hilang di tengah gambar: bukan keluar lewat samping, beri waktu diam dulu
        clear_side = abs(self.last_offset) >= self.side_threshold
        if not clear_side:
            if t < self.wait_no_side:
                return 'TUNGGU'
            t -= self.wait_no_side

        # 4) Arah cari pertama = sisi tempat marker terakhir terlihat.
        #    Rumus arah sama dengan compute_yaw: offset positif -> yaw negatif.
        direction = -1.0 if self.last_offset > 0 else 1.0

        if t < self.search_first:
            sweep_t, sign = t, direction
        elif t < self.search_first + self.search_second:
            sweep_t, sign = t - self.search_first, -direction
        else:
            return 'HILANG'          # waktu cari habis: berhenti total

        # 5) Putar sebentar - diam sebentar (supaya gambar tidak blur)
        period = self.search_step + self.search_pause
        if (sweep_t % period) < self.search_step:
            cmd.angular.z = sign * self.search_yaw
            return 'CARI_PUTAR'
        return 'CARI_JEDA'

    # ------------------------------------------------------------------
    def control_loop(self):
        cmd = Twist()
        now = self.get_clock().now()

        valid = (self.target_locked
                 and self.position is not None
                 and self.position_is_fresh()
                 and 0.0 < self.position.y <= self.max_valid_distance)

        if valid:
            self.lost_start = None
            offset_raw = self.position.x - self.offset_bias
            distance = self.position.y

            if not self.filter_ready:
                self.filtered_offset = offset_raw
                self.filter_ready = True
            else:
                a = self.smoothing_alpha
                self.filtered_offset = a * offset_raw + (1.0 - a) * self.filtered_offset

            cmd.linear.x = self.compute_forward(distance)
            cmd.linear.y = self.compute_strafe(self.filtered_offset)
            if self.distance_state == 'BACKWARD':
                cmd.linear.y = 0.0
            cmd.angular.z = (self.compute_yaw(self.filtered_offset)
                             if self.enable_yaw else 0.0)

            self.has_seen = True
            self.last_offset = self.filtered_offset
            self.last_distance = distance
            self.last_forward = cmd.linear.x
            state = 'MENGIKUTI'

        elif self.has_seen:
            if self.lost_start is None:       # baru saja hilang
                self.lost_start = now
                self.filter_ready = False     # buang filter lama agar tidak melompat
                self.distance_state = 'STOP'
            age = (now - self.lost_start).nanoseconds * 1e-9
            state = self.handle_lost(cmd, age)

        else:
            state = 'MENUNGGU'                # belum pernah melihat marker

        self.cmd_pub.publish(cmd)
        self.state_pub.publish(String(data=state))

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