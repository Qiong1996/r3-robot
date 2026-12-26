"""explorer: tu kham pha ca nha bang cach di toi "bien gioi" (frontier) giua vung da biet
va chua biet tren ban do, dung Nav2 de tim duong va ne vat can.

Bat/tat: /r3/explore (std_msgs/Bool). Trang thai: /r3/explore_state (std_msgs/String).
Neu Nav2 khong chay (che do slam), tu chuyen sang che do lang thang (/r3/wander).
"""
import math
import os
import time
from collections import deque

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener


def find_frontiers(grid, w, h, min_size):
    """Tra ve list cum frontier: moi cum la list (x, y) o luoi."""
    g = grid.reshape(h, w)
    free = (g >= 0) & (g < 25)
    unknown = g < 0
    nb = np.zeros_like(unknown)
    nb[1:, :] |= unknown[:-1, :]
    nb[:-1, :] |= unknown[1:, :]
    nb[:, 1:] |= unknown[:, :-1]
    nb[:, :-1] |= unknown[:, 1:]
    front = free & nb
    seen = np.zeros_like(front)
    clusters = []
    ys, xs = np.nonzero(front)
    for y0, x0 in zip(ys, xs):
        if seen[y0, x0]:
            continue
        q = deque([(y0, x0)])
        seen[y0, x0] = True
        cells = []
        while q:
            y, x = q.popleft()
            cells.append((x, y))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < h and 0 <= xx < w and front[yy, xx] and not seen[yy, xx]:
                        seen[yy, xx] = True
                        q.append((yy, xx))
        if len(cells) >= min_size:
            clusters.append(cells)
    return clusters


class Explorer(Node):
    def __init__(self):
        super().__init__('explorer')
        p = self.declare_parameter
        self.min_size = p('min_frontier_cells', 8).value
        self.goal_timeout = p('goal_timeout', 60.0).value
        self.blacklist_radius = p('blacklist_radius', 0.5).value
        self.min_goal_dist = p('min_goal_dist', 0.4).value
        self.enabled = False
        self.map = None
        self.pose = None
        self.goal_handle = None
        self.goal_xy = None
        self.goal_start = 0.0
        self.busy = False
        self.blacklist = []
        self.fallback = False
        # Tu bat kham pha khi bat nguon (R3_AUTO_EXPLORE=1): cho Nav2 + ban do san sang
        self.auto_start = p('auto_start', os.environ.get('R3_AUTO_EXPLORE', '0') == '1').value
        self.auto_delay = p('auto_start_delay', 20.0).value
        self.nav_wait = p('nav_wait', 90.0).value          # s cho Nav2 khoi dong truoc khi chuyen lang thang
        self.spin_speed = p('spin_speed', 0.6).value
        self.t0 = time.time()
        self.enable_time = 0.0
        self.spin_until = 0.0
        self.spun_at_end = False
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 5)
        self.pose_ok = False          # mapkeeper bao xe da biet minh o dau tren ban do
        self.create_subscription(Bool, 'r3/pose_ok', self.on_pose_ok, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

        qos_map = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, qos_map)
        self.create_subscription(Bool, 'r3/explore', self.on_enable, 10)
        self.create_subscription(Bool, 'r3/estop', self.on_estop, 10)
        self.state_pub = self.create_publisher(String, 'r3/explore_state', 5)
        self.wander_pub = self.create_publisher(Bool, 'r3/wander', 5)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_timer(1.0, self.safe_step)
        self.create_timer(0.1, self.spin_tick)
        if self.auto_start:
            self.get_logger().info(f'Tu kham pha sau {self.auto_delay:.0f} s khi bat nguon')
            self.create_timer(2.0, self.auto_tick)

    def say(self, t):
        self.state_pub.publish(String(data=t))
        self.get_logger().info(t)

    def on_map(self, m):
        self.map = m

    def update_pose(self):
        # Lay vi tri xe tu TF map->base_link (topic /pose cua slam_toolbox chi phat khi xe da di)
        try:
            t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
            self.pose = (t.transform.translation.x, t.transform.translation.y)
        except Exception:  # noqa: BLE001
            pass

    def on_pose_ok(self, m):
        self.pose_ok = bool(m.data)
        if not self.pose_ok and self.enabled:
            self.stop_all('Tạm dừng khám phá: xe chưa biết vị trí trên bản đồ')

    def auto_tick(self):
        if not self.auto_start or os.environ.get('R3_MAP_LOCK', '0') == '1':
            return
        if time.time() - self.t0 < self.auto_delay or self.map is None or not self.pose_ok:
            return
        self.update_pose()
        if self.pose is None:
            return
        self.auto_start = False          # chi tu bat 1 lan moi lan bat nguon
        self.say('Tự khám phá khi bật nguồn')
        self.on_enable(Bool(data=True))

    def start_spin(self, secs=None):
        # quay tai cho 1 vong de camera (goc hep) nhin het xung quanh
        secs = secs or (2 * math.pi / self.spin_speed + 1.0)
        self.spin_until = time.time() + secs

    def spin_tick(self):
        if self.spin_until == 0.0:
            return
        if not self.enabled or time.time() > self.spin_until:
            self.spin_until = 0.0
            self.cmd_pub.publish(Twist())
            return
        t = Twist()
        t.angular.z = self.spin_speed
        self.cmd_pub.publish(t)

    def on_estop(self, m):
        if m.data and self.enabled:
            self.stop_all('Đã dừng khẩn, tắt khám phá')

    def on_enable(self, m):
        if m.data and not self.enabled and os.environ.get('R3_MAP_LOCK', '0') == '1':
            self.say('🔒 Bản đồ đang khoá nên không khám phá. Muốn vẽ thêm: gõ "r3 khoamap off" trên Pi')
            self.state_pub.publish(String(data='Đã tắt khám phá'))
            return
        if m.data and not self.enabled and not self.pose_ok:
            self.say('Chưa khám phá được: xe chưa biết vị trí trên bản đồ cũ → bấm "Tự tìm vị trí" hoặc "Đặt vị trí xe"')
            self.state_pub.publish(String(data='Đã tắt khám phá'))
            return
        if m.data and not self.enabled:
            self.enabled = True
            self.blacklist = []
            self.fallback = False
            self.spun_at_end = False
            self.enable_time = time.time()
            self.say('Bắt đầu khám phá: quay 1 vòng nhìn xung quanh')
            self.start_spin()
        elif not m.data and self.enabled:
            self.stop_all('Đã tắt khám phá')

    def stop_all(self, why):
        self.enabled = False
        if self.spin_until:
            self.spin_until = 0.0
            self.cmd_pub.publish(Twist())
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal_handle = None
        self.busy = False
        if self.fallback:
            self.wander_pub.publish(Bool(data=False))
        self.say(why)

    def safe_step(self):
        try:
            self.step()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Loi kham pha: {e!r}')
            self.say(f'Lỗi: {e}')

    def step(self):
        if not self.enabled:
            return
        if self.fallback:
            return
        if self.spin_until:
            return
        if not self.nav.server_is_ready():
            if time.time() - self.t0 < self.nav_wait:
                self.say('Đang chờ Nav2 khởi động…')
                return
            if not self.nav.wait_for_server(timeout_sec=0.1):
                self.fallback = True
                self.wander_pub.publish(Bool(data=True))
                self.say('Nav2 chưa chạy (chế độ slam) → chuyển sang tự đi lang thang')
                return
        if self.busy:
            if self.goal_xy and time.time() - self.goal_start > self.goal_timeout:
                self.say('Đi quá lâu, bỏ điểm này')
                self.blacklist.append(self.goal_xy)
                if self.goal_handle is not None:
                    self.goal_handle.cancel_goal_async()
                self.busy = False
            return
        self.update_pose()
        if self.map is None or self.pose is None:
            self.say('Đang chờ bản đồ và vị trí xe…' if self.map is not None or time.time() - self.enable_time < 20 else
                     '⚠ Không có bản đồ: phần lập bản đồ (slam_toolbox) không chạy. Gõ "r3 kiemtra" trên Pi')
            return
        goal = self.pick_frontier()
        if goal is None:
            if not self.spun_at_end:          # quay 1 vong nua cho chac roi moi ket luan
                self.spun_at_end = True
                self.say('Không thấy vùng mới, quay 1 vòng kiểm tra lại')
                self.start_spin()
                return
            self.stop_all('🏁 Đã khám phá hết vùng đi được, đã lưu bản đồ')
            return
        self.spun_at_end = False
        self.send_goal(*goal)

    def pick_frontier(self):
        m = self.map
        w, h, r = m.info.width, m.info.height, m.info.resolution
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        clusters = find_frontiers(np.array(m.data, dtype=np.int16), w, h, self.min_size)
        rx, ry = self.pose
        best, best_score = None, float('inf')
        for cells in clusters:
            arr = np.array(cells, dtype=np.float32)
            cx, cy = arr.mean(axis=0)
            # chon o thuoc cum gan tam nhat (tam cum co the nam o vung chua biet)
            i = int(np.argmin(((arr - [cx, cy]) ** 2).sum(axis=1)))
            gx = ox + (arr[i, 0] + 0.5) * r
            gy = oy + (arr[i, 1] + 0.5) * r
            dist = math.hypot(gx - rx, gy - ry)
            if dist < self.min_goal_dist:
                continue
            if any(math.hypot(gx - bx, gy - by) < self.blacklist_radius for bx, by in self.blacklist):
                continue
            score = dist - 0.02 * len(cells)      # uu tien gan va lon
            if score < best_score:
                best, best_score = (gx, gy), score
        return best

    def send_goal(self, x, y):
        rx, ry = self.pose
        th = math.atan2(y - ry, x - rx)
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.get_clock().now().to_msg()
        g.pose.pose.position.x = x
        g.pose.pose.position.y = y
        g.pose.pose.orientation.z = math.sin(th / 2)
        g.pose.pose.orientation.w = math.cos(th / 2)
        self.busy = True
        self.goal_xy = (x, y)
        self.goal_start = time.time()
        self.say(f'Đi tới vùng chưa biết ({x:.1f}, {y:.1f}) m')
        fut = self.nav.send_goal_async(g)
        fut.add_done_callback(self.on_goal_resp)

    def on_goal_resp(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.blacklist.append(self.goal_xy)
            self.busy = False
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(self.on_result)

    def on_result(self, fut):
        status = fut.result().status
        if status != GoalStatus.STATUS_SUCCEEDED and self.goal_xy:
            self.blacklist.append(self.goal_xy)
        self.goal_handle = None
        self.busy = False


def main():
    rclpy.init()
    n = Explorer()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
