"""r3_driver: cau noi ROS 2 <-> bo Waveshare General Driver (firmware ugv_base_general).

- /cmd_vel (geometry_msgs/Twist)  -> {"T":13,"X":vx,"Z":wz}
- Phan hoi {"T":1001,"L","R","v",...} -> /odom + TF odom->base_link, /battery_voltage
- UDP 127.0.0.1:9870: cau noi MCP (Xiaozhi) gui lenh JSON qua day, khong gianh cong UART.
- /r3/estop (std_msgs/Bool): True = dung ngay va bo qua cmd_vel cho den khi gui False.
"""
import json
import math
import socket
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String
from tf2_ros import TransformBroadcaster

try:
    import serial
except ImportError:  # chay thu khong co pyserial
    serial = None

MOTION_CMDS = {0, 1, 11, 13}


def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class R3Driver(Node):
    def __init__(self):
        super().__init__('r3_driver')
        p = self.declare_parameter
        self.port = p('port', '/dev/ttyAMA0').value
        self.baud = p('baud', 115200).value
        self.track_width = p('track_width', 0.17).value      # m, khoang cach 2 xich
        self.lin_scale = p('linear_scale', 1.0).value         # hieu chinh quang duong
        self.ang_scale = p('angular_scale', 1.0).value        # hieu chinh goc quay
        self.max_lin = p('max_linear', 0.3).value
        self.max_ang = p('max_angular', 1.2).value
        self.cmd_timeout = p('cmd_timeout', 0.5).value
        self.udp_port = p('udp_port', 9870).value
        self.feedback_ms = p('feedback_interval_ms', 50).value
        self.publish_tf = p('publish_tf', True).value
        self.dry_run = p('dry_run', False).value
        # Firmware ugv_base_general khong luu loai xe: moi lan bat nguon la mainType=1
        # (dieu khien ho, khong dung encoder, phan hoi L/R la PWM). Gui main_type=3 de bat
        # vong kin PID theo encoder -> lenh van toc chinh xac, quay tai cho duoc, odom dung don vi.
        self.main_type = p('main_type', 3).value
        self.invert_forward = p('invert_forward', False).value   # doi chieu tien/lui
        self.min_turn = p('min_turn_rate', 0.0).value             # rad/s toi thieu khi quay tai cho
        # Lop an toan cho MOI nguon lenh (web, phim, Xiaozhi, Nav2, lang thang, kham pha):
        # vat can phia truoc gan hon safety_dist -> khong cho tien (van cho quay va lui).
        self.safety_dist = p('safety_dist', 0.30).value
        self.fence_stop = p('fence_stop_dist', 0.25).value     # m, dung truoc hang rao ao
        # Khong co camera phia sau -> gioi han lui cho MOI nguon lenh: cham va ngan
        self.max_reverse = p('max_reverse_speed', 0.10).value     # m/s
        self.max_reverse_time = p('max_reverse_time', 3.0).value  # s lui lien tuc (~0.3 m), roi phai tien/dung
        # Co lidar 360 do (lidar_guard phat /r3/rear_dist): vat sau gan hon muc nay -> khong cho lui.
        # Khi co du lieu phia sau thi bo gioi han thoi gian lui (van giu toc do lui cham).
        self.rear_safety = p('rear_safety_dist', 0.20).value
        self.reverse_start = None
        self.last_reverse_cmd = 0.0
        self.reverse_warned = False
        self.front_dist = None
        self.front_time = 0.0
        self.lidar_front = None
        self.lidar_front_time = 0.0
        self.rear_dist = None
        self.rear_time = 0.0
        self.blocked_logged = False
        self.rear_logged = False

        self.lock = threading.Lock()
        self.ser = None
        if not self.dry_run:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.1)
            time.sleep(0.2)
        # Cau hinh ESP32 KHONG duoc luu: moi lan ESP32 khoi dong lai (bat nguon, sut ap khi pin yeu,
        # reset) no quay ve mainType=1 -> xe chay NGUOC chieu, khong quay duoc. Vi vay gui lai cau hinh:
        #  - vai lan dau sau khi khoi dong (ESP32 co the chua san sang),
        #  - khi thay ESP32 in dong khoi dong (rst:/ets),
        #  - khi mat phan hoi > 1 s roi co lai,
        #  - khi phan hoi L/R la so PWM lon (dau hieu dang o mainType=1).
        self.init_count = 0
        self.last_init = 0.0
        self.need_init = True
        self.fb_lost = False
        self.init_reason = 'khoi dong'
        self.send_init()

        self.x = self.y = self.th = 0.0
        self.vl = self.vr = 0.0
        self.last_fb = {}
        self.last_fb_time = None
        self.last_cmd_time = 0.0
        self.moving = False
        self.last_vx = self.last_wz = 0.0
        self.estop = False
        self.udp_override_until = 0.0

        self.odom_pub = self.create_publisher(Odometry, 'odom', 20)
        self.batt_pub = self.create_publisher(Float32, 'battery_voltage', 5)
        self.tfb = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(Bool, 'r3/estop', self.on_estop, 10)
        self.create_subscription(Float32, 'r3/front_dist', self.on_front, 10)
        self.create_subscription(Float32, 'r3/lidar_front_dist', self.on_lidar_front, 10)
        self.create_subscription(Float32, 'r3/rear_dist', self.on_rear, 10)
        self.fence_dist = 99.0
        self.fence_time = 0.0
        self.create_subscription(Float32, 'r3/fence_dist', self.on_fence, 10)
        self.blocked_pub = self.create_publisher(Bool, 'r3/blocked', 5)
        self.blocked = False
        # Cau noi lenh cap cao cho Xiaozhi (UDP {"T":"ros",...}) -> cac chuc nang ROS
        self.ros_pubs = {k: self.create_publisher(Bool, 'r3/' + k, 5)
                         for k in ('explore', 'wander', 'save_now', 'relocalize')}
        self.estop_pub = self.create_publisher(Bool, 'r3/estop', 5)
        self.place_pub = self.create_publisher(String, 'r3/place', 5)
        self.info = {}
        for topic, key in (('r3/explore_state', 'kham_pha'), ('r3/wander_state', 'lang_thang'),
                           ('r3/pose_status', 'vi_tri'), ('r3/map_saved', 'ban_do'),
                           ('r3/places', 'cac_cho_da_luu'), ('r3/place_state', 'di_toi_cho')):
            self.create_subscription(String, topic, lambda m, k=key: self.info.__setitem__(k, m.data), 10)
        self.create_timer(0.1, self.watchdog)
        self.start_time = time.time()
        self.low_batt_warned = 0.0
        self.create_timer(0.5, self.init_check)

        threading.Thread(target=self.serial_reader, daemon=True).start()
        threading.Thread(target=self.udp_server, daemon=True).start()
        self.get_logger().info(
            f'r3_driver san sang: {self.port} track={self.track_width} dry_run={self.dry_run}')

    # ---------- cau hinh ESP32 ----------
    def send_init(self):
        self._send({'T': 900, 'main': self.main_type, 'module': 0})  # loai xe: 3 = vong kin encoder
        time.sleep(0.05)
        self._send({'T': 143, 'cmd': 0})                      # tat echo
        self._send({'T': 142, 'cmd': self.feedback_ms})       # chu ky phan hoi
        self._send({'T': 131, 'cmd': 1})                      # bat phan hoi lien tuc
        self._send({'T': 1, 'L': 0, 'R': 0})
        self.moving = False
        self.init_count += 1
        self.last_init = time.time()
        self.need_init = False
        if self.init_count > 1:
            self.get_logger().warn(f'Gui lai cau hinh ESP32 (main={self.main_type}) - ly do: {self.init_reason}')

    def init_check(self):
        now = time.time()
        # 3 lan dau: gui lai sau 2 s va 6 s cho chac (ESP32 co the khoi dong cham hon Pi)
        if self.init_count < 3 and now - self.start_time > (2.0 if self.init_count == 1 else 6.0):
            self.init_reason = 'nhac lai luc khoi dong'
            self.send_init()
            return
        if self.ser is None:
            return
        if self.last_fb_time is None or now - self.last_fb_time > 1.0:
            if not self.fb_lost:
                self.get_logger().warn('Mat phan hoi tu ESP32 (>1 s) - kiem tra pin/day UART')
            self.fb_lost = True
            if now - self.last_init > 3.0:       # dang mat phan hoi: thu bat lai moi 3 s
                self.init_reason = 'khong co phan hoi'
                self.send_init()
            return
        if self.fb_lost:                          # phan hoi co lai sau khi mat -> co the ESP32 vua reset
            self.fb_lost = False
            self.need_init = True
            self.init_reason = 'phan hoi co lai sau khi mat (ESP32 reset?)'
        if self.need_init and now - self.last_init > 1.0:
            self.send_init()

    # ---------- gui lenh ----------
    def _send(self, obj):
        line = json.dumps(obj, separators=(',', ':')) + '\n'
        if self.ser is None:
            self.get_logger().debug('DRY ' + line.strip())
            return
        with self.lock:
            self.ser.write(line.encode())

    def front_now(self, max_age=0.5):
        """Vat can phia truoc gan nhat tu D430 va lidar (chi lay du lieu moi), None neu khong co."""
        now = time.time()
        vals = [d for d, t in ((self.front_dist, self.front_time), (self.lidar_front, self.lidar_front_time))
                if d is not None and now - t < max_age]
        return min(vals) if vals else None

    def rear_now(self, max_age=0.5):
        if self.rear_dist is not None and time.time() - self.rear_time < max_age:
            return self.rear_dist
        return None

    def drive(self, vx, wz):
        vx = max(-self.max_lin, min(self.max_lin, vx))
        wz = max(-self.max_ang, min(self.max_ang, wz))
        if self.min_turn > 0 and abs(vx) < 0.02 and 1e-3 < abs(wz) < self.min_turn:
            wz = math.copysign(self.min_turn, wz)
        now_t = time.time()
        if self.reverse_start is not None and (vx > 1e-3 or now_t - self.last_reverse_cmd > 1.0):
            self.reverse_start = None             # tien, hoac >1 s khong co lenh lui -> duoc lui lai
            self.reverse_warned = False
        if vx < -1e-3:
            self.last_reverse_cmd = now_t
            vx = max(vx, -self.max_reverse)
            if self.reverse_start is None:
                self.reverse_start = time.time()
            rear = self.rear_now()
            if rear is not None:                  # co lidar nhin phia sau
                if rear < self.rear_safety:
                    vx = 0.0
                    if not self.rear_logged:
                        self.get_logger().warn(f'Vat can phia sau {rear:.2f} m -> chan lui')
                        self.rear_logged = True
                else:
                    self.rear_logged = False
            elif time.time() - self.reverse_start > self.max_reverse_time:
                vx = 0.0
                if not self.reverse_warned:
                    self.get_logger().warn(f'Da lui {self.max_reverse_time:.0f} s (khong co camera sau) -> dung lui')
                    self.reverse_warned = True
        front = self.front_now()
        blocked = vx > 0 and front is not None and front < self.safety_dist
        fence = vx > 0 and time.time() - self.fence_time < 1.0 and self.fence_dist < self.fence_stop
        if fence and not blocked:
            if not self.blocked_logged:
                self.get_logger().warn(f'Hang rao ao phia truoc {self.fence_dist:.2f} m -> chan tien')
                self.blocked_logged = True
            vx = 0.0
        blocked = blocked or fence
        if blocked:
            vx = 0.0
            if not self.blocked_logged:
                self.get_logger().warn(f'Vat can phia truoc {front:.2f} m -> chan tien')
                self.blocked_logged = True
        else:
            self.blocked_logged = False
        self.blocked = bool(blocked)
        self.blocked_pub.publish(Bool(data=bool(blocked)))
        self.last_vx, self.last_wz = vx, wz          # luu theo huong cua xe (truoc khi dao)
        if self.invert_forward:
            vx = -vx
        self._send({'T': 13, 'X': round(vx, 3), 'Z': round(wz, 3)})
        self.moving = abs(vx) > 1e-3 or abs(wz) > 1e-3

    def stop(self):
        self._send({'T': 1, 'L': 0, 'R': 0})
        self.moving = False

    def on_cmd_vel(self, msg):
        if self.estop or time.time() < self.udp_override_until:
            return
        self.last_cmd_time = time.time()
        self.drive(msg.linear.x, msg.angular.z)

    def on_front(self, msg):
        self.front_dist = float(msg.data)
        self.front_time = time.time()
        # Dang tien ma vat can xuat hien bat ngo -> dung ngay, khong doi lenh ke tiep
        if self.moving and self.front_dist < self.safety_dist and self.last_vx > 0:
            self._send({'T': 13, 'X': 0, 'Z': round(self.last_wz, 3)})
            self.last_vx = 0.0

    def on_lidar_front(self, msg):
        self.lidar_front = float(msg.data)
        self.lidar_front_time = time.time()
        if self.moving and self.lidar_front < self.safety_dist and self.last_vx > 0:
            self._send({'T': 13, 'X': 0, 'Z': round(self.last_wz, 3)})
            self.last_vx = 0.0

    def on_rear(self, msg):
        self.rear_dist = float(msg.data)
        self.rear_time = time.time()
        # Dang lui ma vat can phia sau xuat hien -> dung ngay
        if self.moving and self.rear_dist < self.rear_safety and self.last_vx < 0:
            self._send({'T': 13, 'X': 0, 'Z': round(self.last_wz, 3)})
            self.last_vx = 0.0

    def on_fence(self, msg):
        self.fence_dist = float(msg.data)
        self.fence_time = time.time()
        if self.moving and self.fence_dist < self.fence_stop and self.last_vx > 0:
            self._send({'T': 13, 'X': 0, 'Z': round(self.last_wz, 3)})
            self.last_vx = 0.0

    def on_estop(self, msg):
        self.estop = bool(msg.data)
        if self.estop:
            self.stop()
            self.get_logger().warn('ESTOP: da dung xe')

    def watchdog(self):
        if self.moving and time.time() - self.last_cmd_time > self.cmd_timeout \
                and time.time() >= self.udp_override_until:
            self.stop()

    def handle_ros_cmd(self, d):
        cmd = d.get('cmd')
        if cmd in ('explore', 'wander'):
            on = bool(d.get('on', True))
            if on:
                self.estop_pub.publish(Bool(data=False))
                other = 'wander' if cmd == 'explore' else 'explore'
                self.ros_pubs[other].publish(Bool(data=False))
            self.ros_pubs[cmd].publish(Bool(data=on))
        elif cmd in ('save_now', 'relocalize'):
            self.ros_pubs[cmd].publish(Bool(data=True))
        elif cmd == 'estop':
            self.ros_pubs['explore'].publish(Bool(data=False))
            self.ros_pubs['wander'].publish(Bool(data=False))
            self.place_pub.publish(String(data=json.dumps({'op': 'cancel'})))
            self.estop = True
            self.stop()
            self.estop_pub.publish(Bool(data=True))
        elif cmd == 'resume':
            self.estop = False
            self.estop_pub.publish(Bool(data=False))
        elif cmd == 'place':
            self.estop_pub.publish(Bool(data=False))
            self.place_pub.publish(String(data=json.dumps(d.get('arg', {}), ensure_ascii=False)))

    # ---------- doc phan hoi ----------
    def serial_reader(self):
        buf = b''
        while rclpy.ok():
            if self.ser is None:
                time.sleep(0.05)
                self.integrate({'T': 1001, 'L': 0.0, 'R': 0.0, 'v': 12.0})
                continue
            try:
                chunk = self.ser.read(256)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'Loi serial: {e}')
                time.sleep(1.0)
                continue
            if not chunk:
                continue
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                s = line.decode(errors='ignore').strip()
                if not s.startswith('{'):
                    if 'rst:' in s or s.startswith('ets ') or 'boot:' in s:
                        self.need_init = True
                        self.init_reason = f'ESP32 vua khoi dong lai ({s[:40]})'
                    continue
                try:
                    d = json.loads(s)
                except json.JSONDecodeError:
                    continue
                if d.get('T') == 1001:
                    self.integrate(d)

    def integrate(self, d):
        now = self.get_clock().now()
        t = time.time()
        # mainType=3 tra ve van toc m/s (|L|,|R| < 1). So lon (PWM 0..255) = ESP32 dang o mainType=1
        try:
            if max(abs(float(d.get('L', 0))), abs(float(d.get('R', 0)))) > 3.0 and t - self.last_init > 1.0:
                self.need_init = True
                self.init_reason = f'phan hoi dang PWM (L={d.get("L")}, R={d.get("R")}) -> ESP32 dang o che do sai'
                d = dict(d, L=0.0, R=0.0)        # khong dung so PWM de tinh odom
        except (TypeError, ValueError):
            pass
        v_b = d.get('v')
        if isinstance(v_b, (int, float)) and 5.0 < v_b < 10.6 and t - self.low_batt_warned > 60:
            self.low_batt_warned = t
            self.get_logger().warn(f'PIN YEU {v_b:.2f} V - sut ap co the lam ESP32/Pi khoi dong lai. Hay sac pin!')
        vl = float(d.get('L', 0.0)) * self.lin_scale
        vr = float(d.get('R', 0.0)) * self.lin_scale
        if self.invert_forward:   # xe quay 180 do: tien thanh lui, toc do quay giu nguyen
            vl, vr = -vr, -vl
        if self.last_fb_time is not None:
            dt = min(t - self.last_fb_time, 0.5)
            v = (vl + vr) / 2.0
            w = (vr - vl) / self.track_width * self.ang_scale
            self.th += w * dt
            self.th = math.atan2(math.sin(self.th), math.cos(self.th))
            self.x += v * math.cos(self.th) * dt
            self.y += v * math.sin(self.th) * dt
        else:
            v = w = 0.0
        self.last_fb_time = t
        self.vl, self.vr = vl, vr
        self.last_fb = d

        q = yaw_to_quat(self.th)
        od = Odometry()
        od.header.stamp = now.to_msg()
        od.header.frame_id = 'odom'
        od.child_frame_id = 'base_link'
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation.z = q[2]
        od.pose.pose.orientation.w = q[3]
        od.twist.twist.linear.x = v
        od.twist.twist.angular.z = w
        od.pose.covariance[0] = od.pose.covariance[7] = 0.02
        od.pose.covariance[35] = 0.1
        self.odom_pub.publish(od)

        if self.publish_tf:
            tf = TransformStamped()
            tf.header.stamp = od.header.stamp
            tf.header.frame_id = 'odom'
            tf.child_frame_id = 'base_link'
            tf.transform.translation.x = self.x
            tf.transform.translation.y = self.y
            tf.transform.rotation.z = q[2]
            tf.transform.rotation.w = q[3]
            self.tfb.sendTransform(tf)

        if isinstance(d.get('v'), (int, float)):
            self.batt_pub.publish(Float32(data=float(d['v'])))

    # ---------- cau noi UDP cho MCP / Xiaozhi ----------
    def udp_server(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(('127.0.0.1', self.udp_port))
        while rclpy.ok():
            try:
                data, addr = sock.recvfrom(2048)
                d = json.loads(data.decode().strip())
            except Exception:  # noqa: BLE001
                continue
            T = d.get('T')
            if T == 130:
                r3 = dict(self.info)
                r3['bi_chan_phia_truoc'] = self.blocked
                front = self.front_now(1.0)
                if front is not None:
                    r3['vat_can_phia_truoc_m'] = round(front, 2)
                rear = self.rear_now(1.0)
                if rear is not None:
                    r3['vat_can_phia_sau_m'] = round(rear, 2)
                r3['dung_khan'] = self.estop
                sock.sendto((json.dumps(dict(self.last_fb, r3=r3), ensure_ascii=False) + '\n').encode(), addr)
            elif T == 'ros':
                self.handle_ros_cmd(d)
            elif T in MOTION_CMDS:
                if self.estop:
                    continue
                if T == 13:
                    self.udp_override_until = time.time() + 0.6
                    self.last_cmd_time = time.time()
                    self.drive(float(d.get('X', 0)), float(d.get('Z', 0)))
                else:
                    self.udp_override_until = 0.0
                    self.stop()


def main():
    rclpy.init()
    node = R3Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
