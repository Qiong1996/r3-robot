"""wander: tu chay lang thang trong nha va ne vat can, dung du lieu quet /scan (D430 hoac lidar).

Bat/tat bang topic /r3/wander (std_msgs/Bool). Mac dinh TAT.
- Phia truoc thong (> clear_dist): di thang, lai nhe ve phia thoang hon.
- Phia truoc co vat (< stop_dist) hoac khong do duoc: dung, quay tai cho ve phia thoang
  hon cho den khi phia truoc thong.
- Mat du lieu quet > 1 s: dung xe.
"""
import math
import random
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Float32MultiArray, String
from tf2_ros import Buffer, TransformListener


class Wander(Node):
    def __init__(self):
        super().__init__('wander')
        p = self.declare_parameter
        self.speed = p('speed', 0.12).value
        self.turn = p('turn_rate', 0.9).value
        self.stop_dist = p('stop_dist', 0.45).value
        self.clear_dist = p('clear_dist', 0.8).value
        self.enabled = False
        self.scan = None
        self.scan_time = 0.0
        # Goc lap cam bien quet so voi xe (lidar co the lap xoay), lay tu TF mot lan
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.scan_frame = None
        self.scan_yaw = 0.0
        self.turn_dir = 1.0
        self.turning_until = 0.0
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'r3/wander_state', 5)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, 'r3/wander', self.on_enable, 10)
        # Khoang cach tu toan bo anh do sau (thay chan nguoi, ghe... ma hang quet bo sot)
        self.sides = None
        self.sides_time = 0.0
        self.create_subscription(Float32MultiArray, 'r3/front_sides', self.on_sides, 10)
        self.fence = 99.0
        self.create_subscription(Float32, 'r3/fence_dist', lambda m: setattr(self, 'fence', m.data), 10)
        self.create_timer(0.1, self.step)

    def on_enable(self, msg):
        self.enabled = bool(msg.data)
        self.get_logger().info('Lang thang: ' + ('BAT' if self.enabled else 'TAT'))
        if not self.enabled:
            self.pub.publish(Twist())

    def on_sides(self, msg):
        self.sides = list(msg.data)
        self.sides_time = time.time()

    def on_scan(self, msg):
        if msg.header.frame_id != self.scan_frame:
            try:
                q = self.tf.lookup_transform('base_link', msg.header.frame_id, rclpy.time.Time()).transform.rotation
            except Exception:  # noqa: BLE001
                return            # chua co TF -> chua dung scan nay
            self.scan_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.scan_frame = msg.header.frame_id
        self.scan = msg
        self.scan_time = time.time()

    def sector_min(self, a0, a1):
        """Khoang cach nho nhat trong cung goc [a0, a1] (rad, 0 = phia truoc, + = ben trai)."""
        s = self.scan
        best = float('inf')
        valid = 0
        for i, d in enumerate(s.ranges):
            a = s.angle_min + i * s.angle_increment + self.scan_yaw
            a = math.atan2(math.sin(a), math.cos(a))
            if a0 <= a <= a1:
                if s.range_min < d < s.range_max and math.isfinite(d):
                    best = min(best, d)
                    valid += 1
        return best, valid

    def say(self, text):
        self.state_pub.publish(String(data=text))

    def step(self):
        if not self.enabled:
            return
        cmd = Twist()
        if self.scan is None or time.time() - self.scan_time > 1.0:
            self.pub.publish(cmd)
            self.say('Mất dữ liệu camera, đã dừng')
            return
        front, nf = self.sector_min(-0.35, 0.35)
        left, _ = self.sector_min(0.35, 0.8)
        right, _ = self.sector_min(-0.8, -0.35)
        if self.sides and time.time() - self.sides_time < 0.5:
            dl, dm, dr = self.sides
            front = min(front, dm, dl + 0.15, dr + 0.15)
            left, right = min(left, dl), min(right, dr)
            if dm <= 0.0:          # vat sat mui xe, camera khong do duoc
                front, nf = 0.0, 0
        front = min(front, self.fence + 0.1)   # hang rao ao coi nhu vat can
        now = time.time()

        if now < self.turning_until:          # dang quay de thoat vat can
            if front > self.clear_dist and nf > 5:
                self.turning_until = 0.0
            else:
                cmd.angular.z = self.turn * self.turn_dir
                self.pub.publish(cmd)
                self.say('Đang quay tìm đường')
                return

        if front < self.stop_dist or nf < 5:  # vat can phia truoc hoac khong nhin thay gi
            self.turn_dir = 1.0 if left >= right else -1.0
            if abs(left - right) < 0.1:
                self.turn_dir = random.choice([1.0, -1.0])
            self.turning_until = now + random.uniform(0.8, 2.0)
            cmd.angular.z = self.turn * self.turn_dir
            self.say('Có vật cản, quay ' + ('trái' if self.turn_dir > 0 else 'phải'))
        else:
            slow = min(1.0, (front - self.stop_dist) / max(0.01, self.clear_dist - self.stop_dist))
            cmd.linear.x = self.speed * max(0.4, slow)
            bias = (min(left, 3.0) - min(right, 3.0)) * 0.3
            cmd.angular.z = max(-0.4, min(0.4, bias))
            self.say(f'Đi thẳng, phía trước {front:.2f} m')
        self.pub.publish(cmd)


def main():
    rclpy.init()
    n = Wander()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.pub.publish(Twist())
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
