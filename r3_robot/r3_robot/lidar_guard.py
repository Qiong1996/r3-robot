"""lidar_guard: khoang cach vat can phia TRUOC va phia SAU tu lidar 360 do (RPLIDAR S1).

Doi diem quet /scan sang toa do xe (base_link) theo TF, bo cac diem nam tren chinh than xe
(cot camera, day...), roi tinh khoang cach tu MEP xe toi vat gan nhat trong hanh lang rong
bang than xe.

Xuat:
  /r3/lidar_front_dist (Float32): m, tu mui xe toi vat gan nhat phia truoc.
  /r3/rear_dist        (Float32): m, tu duoi xe toi vat gan nhat phia sau (driver dung de cho lui).
  /r3/scan_yaw         (Float32, giu lai): goc lap lidar so voi xe (rad), web dung de ve diem quet.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener


def scan_to_base(ranges, angle_min, angle_inc, rmin, rmax, tx, ty, yaw):
    """Diem quet hop le -> toa do xe (N x 2)."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + np.arange(len(r)) * angle_inc + yaw
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    r, a = r[ok], a[ok]
    return np.stack([tx + r * np.cos(a), ty + r * np.sin(a)], axis=1)


def guard_distances(pts, front_x, rear_x, half_w, margin=0.03, far=9.9):
    """Khoang cach tu mep truoc / mep sau xe toi vat gan nhat trong hanh lang |y| <= half_w + margin.

    Diem nam trong hinh chu nhat than xe (x tu -rear_x den front_x, |y| <= half_w) bi bo qua.
    Tra (truoc, sau); `far` neu khong co vat.
    """
    if len(pts) == 0:
        return far, far
    x, y = pts[:, 0], pts[:, 1]
    lane = np.abs(y) <= half_w + margin
    inside = lane & (x <= front_x) & (x >= -rear_x) & (np.abs(y) <= half_w)
    fr = lane & ~inside & (x > front_x)
    re = lane & ~inside & (x < -rear_x)
    front = float(np.min(x[fr] - front_x)) if fr.any() else far
    rear = float(np.min(-x[re] - rear_x)) if re.any() else far
    return front, rear


class LidarGuard(Node):
    def __init__(self):
        super().__init__('lidar_guard')
        p = self.declare_parameter
        # Kich thuoc xe tinh tu tam xe (base_link), m. Do tren xe that roi sua.
        self.front_x = p('front_x', 0.15).value
        self.rear_x = p('rear_x', 0.15).value
        self.half_w = p('half_width', 0.12).value
        self.max_range = p('max_range', 6.0).value
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.mount = None              # (frame, tx, ty, yaw)
        self.pub_front = self.create_publisher(Float32, 'r3/lidar_front_dist', 5)
        self.pub_rear = self.create_publisher(Float32, 'r3/rear_dist', 5)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_yaw = self.create_publisher(Float32, 'r3/scan_yaw', latched)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(2.0, self.repeat_yaw)   # phat lai cho trang web mo sau

    def repeat_yaw(self):
        if self.mount is not None:
            self.pub_yaw.publish(Float32(data=float(self.mount[3])))

    def lookup_mount(self, frame):
        try:
            t = self.tf.lookup_transform('base_link', frame, rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.get_logger().info(f'Lidar {frame}: x={t.transform.translation.x:.3f} '
                               f'y={t.transform.translation.y:.3f} goc={math.degrees(yaw):.0f} do')
        self.pub_yaw.publish(Float32(data=float(yaw)))
        return frame, t.transform.translation.x, t.transform.translation.y, yaw

    def on_scan(self, msg):
        if self.mount is None or self.mount[0] != msg.header.frame_id:
            self.mount = self.lookup_mount(msg.header.frame_id)
            if self.mount is None:
                return
        _, tx, ty, yaw = self.mount
        pts = scan_to_base(msg.ranges, msg.angle_min, msg.angle_increment,
                           msg.range_min, min(msg.range_max, self.max_range), tx, ty, yaw)
        front, rear = guard_distances(pts, self.front_x, self.rear_x, self.half_w)
        self.pub_front.publish(Float32(data=front))
        self.pub_rear.publish(Float32(data=rear))


def main():
    rclpy.init()
    n = LidarGuard()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
