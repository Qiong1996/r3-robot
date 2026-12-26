"""obstacle: do khoang cach vat can phia truoc tu TOAN BO anh do sau D430 (khong chi 1 hang quet).

D430 gan thap (~5,5 cm): moi diem o nua tren anh la vat cao hon camera (chan nguoi, ghe,
tuong...), nua duoi la san nha. Node lay vung giua anh, tu hang tren cung den ngay duoi
duong chan troi, tinh khoang cach gan nhat (phan vi 3% de loc nhieu).

Xuat:
  /r3/front_dist (std_msgs/Float32): khoang cach vat can gan nhat phia truoc (m).
     0.0  = qua gan, camera khong do duoc (vat sat mui xe) -> coi nhu chan duong.
  /r3/front_sides (std_msgs/Float32MultiArray): [trai, giua, phai] de chon huong ne.
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Float32MultiArray


class Obstacle(Node):
    def __init__(self):
        super().__init__('obstacle')
        p = self.declare_parameter
        self.width_frac = p('width_frac', 0.7).value      # phan be ngang anh xet (giua)
        self.floor_margin = p('floor_margin', 0.06).value  # lay them duoi chan troi (ti le chieu cao)
        self.max_mm = p('max_range_mm', 3000).value
        self.min_valid = p('min_valid_frac', 0.08).value    # it diem hop le hon -> qua gan
        self.pct = p('percentile', 3.0).value
        self.pub = self.create_publisher(Float32, 'r3/front_dist', 5)
        self.pub3 = self.create_publisher(Float32MultiArray, 'r3/front_sides', 5)
        self.create_subscription(Image, 'depth', self.cb, qos_profile_sensor_data)

    def region_dist(self, roi):
        vals = roi[(roi > 0) & (roi < self.max_mm)]
        if roi.size == 0:
            return float(self.max_mm) / 1000.0
        # Nhieu diem = 0 (khong do duoc) trong vung tren -> vat qua sat camera
        zero_frac = np.count_nonzero(roi == 0) / roi.size
        if vals.size < self.min_valid * roi.size and zero_frac > 0.6:
            return 0.0
        if vals.size < 20:
            return float(self.max_mm) / 1000.0
        return float(np.percentile(vals, self.pct)) / 1000.0

    def cb(self, msg):
        if msg.encoding not in ('16UC1', 'mono16'):
            return
        d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
        h, w = d.shape
        bottom = int(h * (0.5 + self.floor_margin))
        x0 = int(w * (1 - self.width_frac) / 2)
        x1 = w - x0
        roi = d[: bottom, x0:x1]
        thirds = np.array_split(roi, 3, axis=1)
        # anh camera: trai anh = ben trai xe
        left, mid, right = (self.region_dist(t) for t in thirds)
        front = min(left, mid, right) if mid > 0 else 0.0
        self.pub.publish(Float32(data=front))
        self.pub3.publish(Float32MultiArray(data=[left, mid, right]))


def main():
    rclpy.init()
    n = Obstacle()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
