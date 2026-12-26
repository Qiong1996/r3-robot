"""depth_viz: to mau anh do sau D430 (16UC1, mm) thanh anh mau de xem tren web, ~5 Hz."""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def colormap(norm):
    """Bang mau don gian kieu 'jet': gan = do, xa = xanh. norm: 0..1, float32."""
    r = np.clip(1.5 - np.abs(4 * norm - 1), 0, 1)
    g = np.clip(1.5 - np.abs(4 * norm - 2), 0, 1)
    b = np.clip(1.5 - np.abs(4 * norm - 3), 0, 1)
    return (np.dstack([r, g, b]) * 255).astype(np.uint8)


class DepthViz(Node):
    def __init__(self):
        super().__init__('depth_viz')
        self.max_mm = self.declare_parameter('max_range_mm', 4000).value
        self.period = 1.0 / self.declare_parameter('rate', 5.0).value
        self.last = 0.0
        self.pub = self.create_publisher(Image, 'r3/depth_color', 2)
        self.create_subscription(Image, 'depth', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        t = self.get_clock().now().nanoseconds * 1e-9
        if t - self.last < self.period or msg.encoding not in ('16UC1', 'mono16'):
            return
        self.last = t
        d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
        norm = np.clip(d.astype(np.float32) / self.max_mm, 0, 1)
        rgb = colormap(norm)
        rgb[d == 0] = 0  # khong do duoc -> den
        out = Image()
        out.header = msg.header
        out.height, out.width = rgb.shape[:2]
        out.encoding = 'rgb8'
        out.step = out.width * 3
        out.data = rgb.tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    n = DepthViz()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
