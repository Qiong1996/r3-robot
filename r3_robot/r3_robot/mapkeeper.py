"""mapkeeper: tu luu ban do + vi tri xe de bat nguon lan sau nap lai, khong mat du lieu.

- Moi khi xe dung yen sau khi di (5 s), moi 2 phut khi dang chay, khi kham pha xong,
  va khi nhan /r3/save_now: luu do thi ban do (slam_toolbox serialize) vao ~/maps/auto.*
  Ghi ra file tam roi doi ten -> mat dien giua chung khong hong ban cu; ban truoc giu o auto_prev.*
- Vi tri xe tren ban do (map -> base_link) ghi vao ~/maps/auto_pose.yaml moi ~1 s khi xe di.
  Lan bat nguon sau, slam.launch.py nap auto.posegraph va dat xe tai vi tri nay
  (vi xe tat may o dau thi bat lai o do) -> ban do, hang rao ao khop nhu cu.
- Trang thai: /r3/map_saved (std_msgs/String).

CHONG HONG BAN DO khi xe bi dem di cho khac luc tat may:
- Bat nguon co nap ban do cu -> so diem quet voi ban do da luu (auto_grid.npz).
  Chua khop -> KHONG tu luu, khong ghi vi tri, bao /r3/pose_ok = False.
- /r3/relocalize (Bool) hoac tu dong (R3_AUTO_EXPLORE=1): xe quay 1 vong, do tim vi tri tren
  toan ban do (relocal.py), chac chan thi nap lai ban do tai vi tri do (deserialize_map).
- /r3/set_pose (String JSON {"x","y","yaw"}): dat vi tri bang tay tu web.
- Trang thai vi tri: /r3/pose_status (String), /r3/pose_ok (Bool, latched).
"""
import json
import math
import os
import shutil
import threading
import time
import unicodedata

import numpy as np

import rclpy
from geometry_msgs.msg import Pose2D, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import DeserializePoseGraph, SerializePoseGraph
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from r3_robot.relocal import RefMap


def norm_name(n):
    n = unicodedata.normalize('NFD', str(n).strip().lower()).replace('đ', 'd')
    n = ''.join(c for c in n if unicodedata.category(c) != 'Mn')
    return '_'.join(n.split())


def tf_to_xyyaw(t):
    q = t.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return t.transform.translation.x, t.transform.translation.y, yaw


def apply(T, pts):
    x, y, th = T
    c, s = math.cos(th), math.sin(th)
    return np.stack([x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]], axis=1)


def fsync_dir(path):
    try:
        fd = os.open(path, os.O_RDONLY)
        os.fsync(fd)
        os.close(fd)
    except OSError:
        pass


def fsync_file(path):
    try:
        with open(path, 'rb') as f:
            os.fsync(f.fileno())
    except OSError:
        pass


class MapKeeper(Node):
    def __init__(self):
        super().__init__('mapkeeper')
        p = self.declare_parameter
        self.dir = os.path.expanduser(p('maps_dir', '~/maps').value)
        self.name = p('name', 'auto').value
        self.period = p('save_period', 120.0).value
        self.idle_save = p('idle_save_after', 5.0).value
        os.makedirs(self.dir, exist_ok=True)
        self.base = os.path.join(self.dir, self.name)

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.cli = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.des_cli = self.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map')
        self.state_pub = self.create_publisher(String, 'r3/map_saved', 5)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.ok_pub = self.create_publisher(Bool, 'r3/pose_ok', latched)
        self.pstat_pub = self.create_publisher(String, 'r3/pose_status', latched)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 5)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.create_subscription(LaserScan, 'scan', self.on_scan, 10)
        self.create_subscription(Bool, 'r3/relocalize', lambda m: m.data and self.start_reloc('bấm tự tìm'), 10)
        self.create_subscription(String, 'r3/set_pose', self.on_set_pose, 10)
        self.create_subscription(Bool, 'r3/estop', self.on_estop, 10)
        self.accept_score = p('reloc_min_score', 0.6).value
        self.accept_margin = p('reloc_min_margin', 0.1).value
        self.check_score = p('check_min_score', 0.55).value
        self.auto_reloc = os.environ.get('R3_AUTO_EXPLORE', '0') == '1'
        self.locked = os.environ.get('R3_MAP_LOCK', '0') == '1'
        self.map_msg = None
        self.pts = []                 # diem quet trong khung odom: list (N,2)
        self.collect = True
        self.spin_until = 0.0
        self.reloc_state = None       # None | 'spin' | 'search'
        self.check_fails = 0
        # Co nap ban do cu luc khoi dong khong?
        self.loaded = os.path.exists(self.base + '.posegraph')
        grid = self.base + '_grid.npz'
        self.ref = None
        if self.loaded and os.path.exists(grid):
            try:
                self.ref = RefMap.from_npz(grid)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'Khong doc duoc {grid}: {e}')
        self.pose_ok = not (self.loaded and self.ref is not None)
        self.set_status('Bản đồ mới, không cần kiểm tra vị trí' if not self.loaded else
                        ('Đã nạp bản đồ cũ (chưa có dữ liệu kiểm tra)' if self.ref is None else
                         'Đang kiểm tra xe có đúng chỗ cũ không… (chưa tự lưu)'), self.pose_ok)
        # Cac cho da dat ten (cho sac, phong khach...) - toa do tren ban do
        self.places_file = os.path.join(self.dir, 'places.json')
        try:
            self.places = json.load(open(self.places_file))
        except Exception:  # noqa: BLE001
            self.places = {}
        self.places_pub = self.create_publisher(String, 'r3/places', latched)
        self.place_state_pub = self.create_publisher(String, 'r3/place_state', latched)
        self.create_subscription(String, 'r3/place', self.on_place, 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.nav_goal = None
        self.pub_places()
        # Vi tri xe tren ban do 15 lan/s cho web ve muot (/pose cua slam chi phat khi xe di 15 cm)
        self.pose2d_pub = self.create_publisher(Pose2D, 'r3/robot_pose', 5)
        self.create_timer(1.0 / 15, self.pub_pose2d)
        self.create_timer(0.1, self.spin_tick)
        self.create_timer(2.0, self.check_tick)
        if self.locked:
            self.state_pub.publish(String(data='🔒 Bản đồ đang khoá: chỉ định vị, không vẽ thêm'))
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(String, 'r3/explore_state', self.on_explore, 10)
        self.create_subscription(Bool, 'r3/save_now', lambda m: m.data and self.save('bấm lưu'), 10)

        self.last_pose = None
        self.last_pose_write = 0.0
        self.moving = False
        self.last_move = 0.0
        self.dirty = False            # da di chuyen tu lan luu truoc
        self.last_save = time.time()
        self.saving = False
        self.start = time.time()
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f'mapkeeper: tu luu vao {self.base}.posegraph + {self.base}_pose.yaml')

    # ---------- theo doi chuyen dong ----------
    def on_odom(self, m):
        mv = abs(m.twist.twist.linear.x) > 0.01 or abs(m.twist.twist.angular.z) > 0.05
        if mv:
            self.moving = True
            self.dirty = True
            self.last_move = time.time()
        elif self.moving and time.time() - self.last_move > 0.5:
            self.moving = False

    def on_explore(self, m):
        if m.data.startswith('🏁'):
            self.save('khám phá xong')

    def pub_pose2d(self):
        pose = self.robot_pose()
        if pose is not None:
            m = Pose2D()
            m.x, m.y, m.theta = float(pose[0]), float(pose[1]), float(pose[2])
            self.pose2d_pub.publish(m)

    def robot_pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, yaw)

    def write_pose(self, pose):
        tmp = self.base + '_pose.yaml.tmp'
        with open(tmp, 'w') as f:
            f.write(f'x: {pose[0]:.4f}\ny: {pose[1]:.4f}\nyaw: {pose[2]:.4f}\n'
                    f'time: {time.strftime("%Y-%m-%d %H:%M:%S")}\n')
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, self.base + '_pose.yaml')
        fsync_dir(self.dir)

    def tick(self):
        now = time.time()
        pose = self.robot_pose()
        if pose is not None and now - self.start > 10 and self.pose_ok:
            lp = self.last_pose
            changed = lp is None or math.hypot(pose[0] - lp[0], pose[1] - lp[1]) > 0.03 \
                or abs(math.atan2(math.sin(pose[2] - lp[2]), math.cos(pose[2] - lp[2]))) > 0.05
            if changed and now - self.last_pose_write > 1.0:
                self.write_pose(pose)
                self.last_pose = pose
                self.last_pose_write = now
        if not self.dirty or self.saving or not self.pose_ok:
            return
        if not self.moving and now - self.last_move > self.idle_save:
            self.save('xe dừng')
        elif now - self.last_save > self.period:
            self.save('định kỳ')

    # ---------- kiem tra / tim vi tri ----------
    def set_status(self, text, ok=None):
        if ok is not None:
            self.pose_ok = ok
            self.ok_pub.publish(Bool(data=bool(ok)))
        self.pstat_pub.publish(String(data=text))
        self.get_logger().info(f'[vi tri] {text}')

    def on_map(self, m):
        self.map_msg = m

    def save_grid(self):
        m = self.map_msg
        if m is None:
            return
        tmp = self.base + '_grid.tmp.npz'
        np.savez_compressed(tmp, data=np.array(m.data, dtype=np.int8), width=m.info.width,
                            height=m.info.height, res=m.info.resolution,
                            ox=m.info.origin.position.x, oy=m.info.origin.position.y)
        fsync_file(tmp)
        os.replace(tmp, self.base + '_grid.npz')

    def on_scan(self, msg):
        if not self.collect or self.ref is None or self.pose_ok and self.reloc_state is None:
            return
        try:
            T = tf_to_xyyaw(self.tf.lookup_transform('odom', msg.header.frame_id, rclpy.time.Time()))
        except Exception:  # noqa: BLE001
            return
        r = np.asarray(msg.ranges, dtype=np.float64)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.25)) & (r < min(msg.range_max, 3.8))
        r, a = r[ok][::2], a[ok][::2]
        if len(r) == 0:
            return
        pts = apply(T, np.stack([r * np.cos(a), r * np.sin(a)], axis=1))
        self.pts.append(pts)
        if len(self.pts) > 400:
            self.pts = self.pts[-400:]

    def all_pts(self):
        return np.concatenate(self.pts) if self.pts else np.zeros((0, 2))

    def check_tick(self):
        # Kiem tra thu dong: diem quet (theo vi tri xe dang nghi) co khop ban do da luu khong
        if self.pose_ok or self.ref is None or self.reloc_state is not None:
            return
        P = self.all_pts()
        if len(P) < 60:
            if time.time() - self.start > 25 and self.check_fails == 0:
                self.check_fails = 1
                if self.auto_reloc:
                    self.start_reloc('phía trước trống, chưa so được')
                else:
                    self.set_status('Phía trước xe trống quá, chưa so được với bản đồ. Bấm "Tự tìm vị trí".', False)
            return
        try:
            T = tf_to_xyyaw(self.tf.lookup_transform('map', 'odom', rclpy.time.Time()))
        except Exception:  # noqa: BLE001
            return
        sc = self.ref.score_points(apply(T, P[-600:]))
        if sc >= self.check_score:
            self.set_status(f'✅ Xe đúng chỗ cũ (khớp {sc:.0%}) → tiếp tục bản đồ cũ, tự lưu bật lại', True)
            return
        self.check_fails += 1
        if self.check_fails >= 3:
            if self.auto_reloc:
                self.start_reloc(f'không khớp chỗ cũ ({sc:.0%})')
            elif self.check_fails == 3:
                self.set_status(f'⚠ Xe KHÔNG ở chỗ cũ (khớp {sc:.0%}). Đã ngừng tự lưu để giữ bản đồ. '
                                'Bấm "Tự tìm vị trí" hoặc "Đặt vị trí xe".', False)

    def on_estop(self, m):
        if m.data and self.reloc_state == 'spin':
            self.spin_until = 0.0
            self.reloc_state = None
            self.cmd_pub.publish(Twist())
            self.set_status('Đã dừng khẩn, huỷ tự tìm vị trí', False)

    def start_reloc(self, why):
        if self.reloc_state is not None:
            return
        if self.ref is None:
            grid = self.base + '_grid.npz'
            if not os.path.exists(grid):
                self.set_status('Chưa có bản đồ đã lưu để dò vị trí')
                return
            self.ref = RefMap.from_npz(grid)
        self.pts = []
        self.reloc_state = 'spin'
        self.spin_until = time.time() + 2 * math.pi / 0.6 + 1.5
        self.set_status(f'🔍 Tự tìm vị trí ({why}): quay 1 vòng nhìn xung quanh… (chưa tự lưu)', False)

    def spin_tick(self):
        if self.reloc_state != 'spin':
            return
        if time.time() < self.spin_until:
            t = Twist()
            t.angular.z = 0.6
            self.cmd_pub.publish(t)
            return
        self.cmd_pub.publish(Twist())
        self.reloc_state = 'search'
        threading.Thread(target=self.do_search, daemon=True).start()

    def do_search(self):
        time.sleep(0.8)        # cho xe dung han, lay them diem quet
        try:
            P = self.all_pts()
            R = tf_to_xyyaw(self.tf.lookup_transform('odom', 'base_link', rclpy.time.Time()))
            self.set_status(f'🔍 Đang dò {len(P)} điểm quét trên bản đồ đã lưu…')
            t0 = time.time()
            out = self.ref.search(P, R)
        except Exception as e:  # noqa: BLE001
            self.reloc_state = None
            self.set_status(f'Lỗi dò vị trí: {e}', False)
            return
        if out is None:
            self.reloc_state = None
            self.set_status('Không đủ điểm quét để dò (xe đang nhìn vào chỗ trống quá xa?). Đặt vị trí bằng tay.', False)
            return
        yaw = math.atan2(math.sin(out['th'] + R[2]), math.cos(out['th'] + R[2]))
        info = f"khớp {out['score']:.0%}, chỗ giống thứ hai {out['second']:.0%}, {time.time() - t0:.1f} s"
        if out['score'] >= self.accept_score and out['score'] - out['second'] >= self.accept_margin:
            self.reloc_state = None
            self.apply_pose(out['x'], out['y'], yaw, f'✅ Đã tìm thấy vị trí ({info})')
        else:
            self.reloc_state = None
            self.set_status(f'⚠ Chưa chắc chắn vị trí ({info}). Bấm "Đặt vị trí xe" rồi chỉ trên bản đồ, '
                            f'hoặc lái xe ra chỗ nhiều đồ vật rồi bấm "Tự tìm vị trí" lại.', False)

    def on_set_pose(self, m):
        try:
            d = json.loads(m.data)
            self.apply_pose(float(d['x']), float(d['y']), float(d['yaw']), '✅ Đã đặt vị trí bằng tay')
        except Exception as e:  # noqa: BLE001
            self.set_status(f'Lỗi đặt vị trí: {e}')

    def apply_pose(self, x, y, yaw, text):
        """Nap lai ban do da luu tren the nho, dat xe tai (x, y, yaw) - bo phan ve sai tu luc bat may."""
        if not self.des_cli.service_is_ready():
            self.set_status('slam_toolbox chưa sẵn sàng, thử lại sau', False)
            return
        req = DeserializePoseGraph.Request()
        req.filename = self.base
        req.match_type = (getattr(DeserializePoseGraph.Request, 'LOCALIZE_AT_POSE', 3) if self.locked
                          else getattr(DeserializePoseGraph.Request, 'START_AT_GIVEN_POSE', 2))
        req.initial_pose.x, req.initial_pose.y, req.initial_pose.theta = x, y, yaw

        def done(f):
            if f.exception() is not None:
                self.set_status(f'Lỗi nạp lại bản đồ: {f.exception()}', False)
                return
            self.pts = []
            self.check_fails = 0
            self.last_pose = None
            self.set_status(f'{text}: x={x:.2f} y={y:.2f} → tiếp tục bản đồ cũ, tự lưu bật lại', True)
        self.des_cli.call_async(req).add_done_callback(done)

    # ---------- cac cho da dat ten ----------
    def pub_places(self):
        self.places_pub.publish(String(data=json.dumps(
            {k: v.get('ten', k) for k, v in self.places.items()}, ensure_ascii=False)))

    def place_say(self, t):
        self.place_state_pub.publish(String(data=t))
        self.get_logger().info(f'[cho] {t}')

    def write_places(self):
        tmp = self.places_file + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(self.places, f, ensure_ascii=False, indent=1)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, self.places_file)
        self.pub_places()

    def find_place(self, name):
        k = norm_name(name)
        if k in self.places:
            return k
        hits = [p for p in self.places if k and (k in p or p in k)]
        return hits[0] if len(hits) == 1 else None

    def on_place(self, m):
        try:
            d = json.loads(m.data)
        except json.JSONDecodeError:
            return
        op, name = d.get('op'), d.get('name', '')
        if op == 'cancel':
            if self.nav_goal is not None:
                self.nav_goal.cancel_goal_async()
                self.nav_goal = None
                self.place_say('Đã huỷ đi tới chỗ đã lưu')
            return
        if op == 'delete':
            k = self.find_place(name)
            if k:
                self.places.pop(k)
                self.write_places()
                self.place_say(f'Đã xoá chỗ "{name}"')
            else:
                self.place_say(f'Không có chỗ "{name}"')
            return
        if not self.pose_ok:
            self.place_say('Chưa làm được: xe chưa biết mình đang ở đâu trên bản đồ (cần tự tìm vị trí hoặc đặt vị trí)')
            return
        if op == 'save':
            pose = self.robot_pose()
            if pose is None or not norm_name(name):
                self.place_say('Chưa lưu được chỗ này (chưa có vị trí xe hoặc thiếu tên)')
                return
            self.places[norm_name(name)] = {'ten': name, 'x': round(pose[0], 3), 'y': round(pose[1], 3),
                                            'yaw': round(pose[2], 3)}
            self.write_places()
            self.place_say(f'Đã lưu chỗ "{name}" tại x={pose[0]:.2f} y={pose[1]:.2f}')
        elif op == 'go':
            k = self.find_place(name)
            if not k:
                self.place_say(f'Không có chỗ "{name}". Các chỗ đã lưu: '
                               + (', '.join(v.get('ten', n) for n, v in self.places.items()) or 'chưa có'))
                return
            if not self.nav.server_is_ready():
                self.place_say('Nav2 chưa chạy, không tự đi tới được')
                return
            pl = self.places[k]
            g = NavigateToPose.Goal()
            g.pose = PoseStamped()
            g.pose.header.frame_id = 'map'
            g.pose.header.stamp = self.get_clock().now().to_msg()
            g.pose.pose.position.x, g.pose.pose.position.y = pl['x'], pl['y']
            g.pose.pose.orientation.z = math.sin(pl['yaw'] / 2)
            g.pose.pose.orientation.w = math.cos(pl['yaw'] / 2)
            self.place_say(f'Đang đi tới "{pl.get("ten", k)}"…')

            def on_resp(f):
                gh = f.result()
                if not gh.accepted:
                    self.place_say('Nav2 từ chối điểm đến')
                    return
                self.nav_goal = gh

                def on_res(r):
                    st = r.result().status
                    self.nav_goal = None
                    self.place_say(f'✅ Đã tới "{pl.get("ten", k)}"' if st == 4 else
                                   f'Không tới được "{pl.get("ten", k)}" (bị chặn hoặc bị huỷ)')
                gh.get_result_async().add_done_callback(on_res)
            self.nav.send_goal_async(g).add_done_callback(on_resp)

    # ---------- luu ban do ----------
    def save(self, why):
        if self.saving:
            return
        if not self.pose_ok:
            self.state_pub.publish(String(data='Chưa lưu: vị trí xe chưa khớp bản đồ cũ (bấm Tự tìm vị trí hoặc Đặt vị trí)'))
            return
        if self.locked:
            self.dirty = False
            self.state_pub.publish(String(data='🔒 Bản đồ đang khoá: không ghi đè (chỉ lưu vị trí xe)'))
            return
        if not self.cli.service_is_ready():
            self.state_pub.publish(String(data='Chưa lưu được: slam_toolbox chưa sẵn sàng'))
            return
        m = self.map_msg
        known = int((np.asarray(m.data) >= 0).sum()) if m is not None else 0
        if known < 400:          # < 1 m2 ban do -> chua co gi de luu (luu do thi rong lam slam sap khi nap)
            self.state_pub.publish(String(data='Chưa lưu: bản đồ còn trống'))
            self.dirty = True
            return
        self.saving = True
        self.dirty = False
        tmp = os.path.join(self.dir, '.' + self.name + '_tmp')
        for ext in ('.posegraph', '.data'):
            if os.path.exists(tmp + ext):
                os.remove(tmp + ext)
        req = SerializePoseGraph.Request()
        req.filename = tmp
        self.cli.call_async(req).add_done_callback(lambda f: self.on_saved(f, tmp, why))

    def on_saved(self, fut, tmp, why):
        self.saving = False
        self.last_save = time.time()
        ok = fut.exception() is None and all(os.path.exists(tmp + e) for e in ('.posegraph', '.data')) \
            and os.path.getsize(tmp + '.data') > 20000
        if not ok:
            self.dirty = True
            msg = f'Lỗi tự lưu bản đồ ({why})'
            self.get_logger().error(msg)
            self.state_pub.publish(String(data=msg))
            return
        for ext in ('.posegraph', '.data'):
            fsync_file(tmp + ext)
        if os.path.exists(self.base + '.posegraph'):
            for ext in ('.posegraph', '.data'):
                if os.path.exists(self.base + ext):
                    shutil.copy2(self.base + ext, os.path.join(self.dir, self.name + '_prev' + ext))
            if os.path.exists(self.base + '_pose.yaml'):
                shutil.copy2(self.base + '_pose.yaml', os.path.join(self.dir, self.name + '_prev_pose.yaml'))
        for ext in ('.posegraph', '.data'):
            os.replace(tmp + ext, self.base + ext)
        if os.path.exists(self.base + '_grid.npz'):
            shutil.copy2(self.base + '_grid.npz', os.path.join(self.dir, self.name + '_prev_grid.npz'))
        self.save_grid()
        pose = self.robot_pose()
        if pose is not None:
            self.write_pose(pose)
            self.last_pose = pose
        fsync_dir(self.dir)
        msg = f'Đã tự lưu bản đồ lúc {time.strftime("%H:%M:%S")} ({why})'
        self.get_logger().info(msg)
        self.state_pub.publish(String(data=msg))


def main():
    rclpy.init()
    n = MapKeeper()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
