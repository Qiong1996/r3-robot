"""fence: hang rao ao (geofence) de xe khong tu chay ra khoi nha / vao khu cam.

Hang rao la cac duong gap khuc ve tren web (toa do ban do, m), luu o ~/maps/fences.json.
- /r3/fences_set (String JSON) <- web gui danh sach hang rao moi
- /r3/fences     (String JSON, latched) -> web ve lai
- /r3/keepout_map (OccupancyGrid, latched): hang rao ve thanh vat can -> Nav2 khong lap
  duong di xuyen qua (lop keepout_layer trong global costmap).
- /r3/fence_dist (Float32): khoang cach tu xe toi hang rao theo huong mui xe (m)
  -> driver chan tien, che do lang thang quay dau khi toi gan.
"""
import json
import math
import os

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformListener

FILE = os.path.expanduser('~/maps/fences.json')
FAR = 99.0


def ray_seg(px, py, dx, dy, ax, ay, bx, by):
    """Khoang cach tu (px,py) theo huong (dx,dy) toi doan AB, hoac None."""
    ex, ey = bx - ax, by - ay
    den = dx * ey - dy * ex
    if abs(den) < 1e-9:
        return None
    t = ((ax - px) * ey - (ay - py) * ex) / den
    u = ((ax - px) * dy - (ay - py) * dx) / den
    if t >= 0 and 0 <= u <= 1:
        return t
    return None


def point_seg(px, py, ax, ay, bx, by):
    ex, ey = bx - ax, by - ay
    L = ex * ex + ey * ey
    t = 0 if L == 0 else max(0, min(1, ((px - ax) * ex + (py - ay) * ey) / L))
    return math.hypot(px - (ax + t * ex), py - (ay + t * ey))


class Fence(Node):
    def __init__(self):
        super().__init__('fence')
        self.half_width = self.declare_parameter('robot_half_width', 0.13).value
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.fences = self.load()
        self.map_info = None
        self.pub_f = self.create_publisher(String, 'r3/fences', latched)
        self.pub_k = self.create_publisher(OccupancyGrid, 'r3/keepout_map', latched)
        self.pub_d = self.create_publisher(Float32, 'r3/fence_dist', 5)
        self.create_subscription(String, 'r3/fences_set', self.on_set, 10)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_timer(0.1, self.check)
        self.publish_fences()

    # ---------- luu / nap ----------
    def load(self):
        try:
            data = json.load(open(FILE))
            return [[(float(x), float(y)) for x, y in line] for line in data if len(line) >= 2]
        except (OSError, ValueError):
            return []

    def on_set(self, msg):
        try:
            data = json.loads(msg.data)
            self.fences = [[(float(x), float(y)) for x, y in line] for line in data if len(line) >= 2]
        except (ValueError, TypeError):
            self.get_logger().warn('Du lieu hang rao khong hop le')
            return
        os.makedirs(os.path.dirname(FILE), exist_ok=True)
        json.dump(self.fences, open(FILE, 'w'))
        self.get_logger().info(f'Da luu {len(self.fences)} hang rao')
        self.publish_fences()

    def publish_fences(self):
        self.pub_f.publish(String(data=json.dumps(self.fences)))
        self.publish_keepout()

    # ---------- lop cam cho Nav2 ----------
    def on_map(self, m):
        info = m.info
        old = self.map_info
        self.map_info = info
        if (old is None or old.width != info.width or old.height != info.height
                or old.origin.position.x != info.origin.position.x
                or old.origin.position.y != info.origin.position.y):
            self.publish_keepout()

    def publish_keepout(self):
        info = self.map_info
        if info is None:
            return
        w, h, r = info.width, info.height, info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        g = np.zeros((h, w), dtype=np.int8)
        for line in self.fences:
            for (ax, ay), (bx, by) in zip(line, line[1:]):
                n = int(max(abs(bx - ax), abs(by - ay)) / (r * 0.5)) + 1
                for i in range(n + 1):
                    x = ax + (bx - ax) * i / n
                    y = ay + (by - ay) * i / n
                    cx, cy = int((x - ox) / r), int((y - oy) / r)
                    g[max(0, cy - 1):min(h, cy + 2), max(0, cx - 1):min(w, cx + 2)] = 100
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info = info
        msg.data = g.ravel().tolist()
        self.pub_k.publish(msg)

    # ---------- khoang cach toi hang rao theo huong mui xe ----------
    def check(self):
        if not self.fences:
            self.pub_d.publish(Float32(data=FAR))
            return
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except Exception:  # noqa: BLE001  chua co ban do / TF
            return
        px, py = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        best = FAR
        # 3 tia: giua va hai mep than xe
        for off in (0.0, self.half_width, -self.half_width):
            sx = px - math.sin(yaw) * off
            sy = py + math.cos(yaw) * off
            for line in self.fences:
                for (ax, ay), (bx, by) in zip(line, line[1:]):
                    d = ray_seg(sx, sy, math.cos(yaw), math.sin(yaw), ax, ay, bx, by)
                    if d is not None:
                        best = min(best, d)
        self.pub_d.publish(Float32(data=float(best)))


def main():
    rclpy.init()
    n = Fence()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
