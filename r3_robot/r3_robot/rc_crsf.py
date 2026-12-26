"""rc_crsf: lai xe R3 bang tay khien RC (RadioMaster AX12 / ExpressLRS) nhu lai drone.

Con thu ELRS 2.4G gan tren xe, xuat CRSF 420000 baud vao UART cua Pi (mac dinh /dev/ttyAMA2 = UART2,
GPIO4/5 tren Pi 5). Kenh mac dinh ELRS (AETR):
  CH1 roll   CH2 pitch   CH3 GA (throttle)   CH4 YAW
  CH5 AUX1 = ARM (len = arm; chi arm duoc khi ga thap nhat)
  CH6 AUX2 = DAO CHIEU (len = lui, van bi driver gioi han cham + ngan)
  CH7 AUX3 = CHE DO 3 nac: thap = lai tay, giua = tu di lang thang, cao = tu kham pha
Ga (0..100%) -> toc do tien 0..max_linear; yaw -> quay trai/phai.
Mat song > 0.5 s hoac con thu bao failsafe -> dung xe + DISARM (phai ha ga va arm lai).
Gui nguoc dien ap pin xe len man hinh tay khien (CRSF battery telemetry).
Trang thai: /r3/rc (std_msgs/String JSON).
"""
import json
import os
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

try:
    import serial
except ImportError:
    serial = None

CRSF_SYNC = 0xC8
T_RC = 0x16
T_LINK = 0x14
T_BATT = 0x08


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def unpack_channels(payload):
    """22 byte -> 16 kenh 11 bit (172..1811, giua 992)."""
    bits = int.from_bytes(payload[:22], 'little')
    return [(bits >> (11 * i)) & 0x7FF for i in range(16)]


def norm(v):
    """172..1811 -> -1..1"""
    return max(-1.0, min(1.0, (v - 992) / 819.5))


class CrsfParser:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        """Tra ve list (type, payload) cac khung hop le."""
        self.buf += data
        out = []
        while len(self.buf) >= 4:
            if self.buf[0] not in (CRSF_SYNC, 0xEE, 0xEA):
                del self.buf[0]
                continue
            ln = self.buf[1]
            if ln < 2 or ln > 62:
                del self.buf[0]
                continue
            if len(self.buf) < ln + 2:
                break
            frame = bytes(self.buf[2:ln + 2])      # type + payload + crc
            if crc8(frame[:-1]) == frame[-1]:
                out.append((frame[0], frame[1:-1]))
                del self.buf[:ln + 2]
            else:
                del self.buf[0]
        return out


def battery_frame(volt, pct):
    payload = (int(volt * 10).to_bytes(2, 'big') + (0).to_bytes(2, 'big') + (0).to_bytes(3, 'big')
               + bytes([max(0, min(100, int(pct)))]))
    body = bytes([T_BATT]) + payload
    return bytes([CRSF_SYNC, len(body) + 1]) + body + bytes([crc8(body)])


class RcCrsf(Node):
    def __init__(self):
        super().__init__('rc_crsf')
        p = self.declare_parameter
        self.port = p('port', os.environ.get('R3_RC_PORT', '/dev/ttyAMA2')).value
        self.baud = p('baud', 420000).value
        self.max_lin = p('max_linear', 0.3).value
        self.max_ang = p('max_angular', 1.2).value
        self.deadband = p('deadband', 0.05).value
        self.expo = p('expo', 0.4).value
        self.ch_thr, self.ch_yaw = p('ch_throttle', 3).value - 1, p('ch_yaw', 4).value - 1
        self.ch_arm, self.ch_rev, self.ch_mode = (p('ch_arm', 5).value - 1, p('ch_reverse', 6).value - 1,
                                                  p('ch_mode', 7).value - 1)
        self.ch = None
        self.last_rc = 0.0
        self.failsafe = True
        self.armed = False
        self.arm_blocked = False
        self.mode = 'tay'
        self.lq = None
        self.batt = None
        self.ser = None

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 5)
        self.state_pub = self.create_publisher(String, 'r3/rc', 5)
        self.explore_pub = self.create_publisher(Bool, 'r3/explore', 5)
        self.wander_pub = self.create_publisher(Bool, 'r3/wander', 5)
        self.estop_pub = self.create_publisher(Bool, 'r3/estop', 5)
        self.place_pub = self.create_publisher(String, 'r3/place', 5)
        self.create_subscription(Float32, 'battery_voltage', lambda m: setattr(self, 'batt', float(m.data)), 5)
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.slow_tick)
        threading.Thread(target=self.reader, daemon=True).start()
        self.get_logger().info(f'rc_crsf: doc tay khien ELRS tai {self.port} @ {self.baud}')

    # ---------- doc UART ----------
    def reader(self):
        parser = CrsfParser()
        warned = False
        while rclpy.ok():
            if self.ser is None:
                if serial is None or not os.path.exists(self.port):
                    if not warned:
                        self.get_logger().info(f'Chua thay {self.port} (chua gan con thu ELRS?) - cho...')
                        warned = True
                    time.sleep(3.0)
                    continue
                try:
                    self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
                    self.get_logger().info(f'Da mo {self.port}')
                except Exception as e:  # noqa: BLE001
                    self.get_logger().warn(f'Khong mo duoc {self.port}: {e}')
                    time.sleep(3.0)
                    continue
            try:
                data = self.ser.read(128)
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'Loi doc UART: {e}')
                self.ser = None
                continue
            for t, pl in parser.feed(data):
                if t == T_RC and len(pl) >= 22:
                    self.ch = unpack_channels(pl)
                    self.last_rc = time.time()
                elif t == T_LINK and len(pl) >= 3:
                    self.lq = pl[2]           # uplink link quality %

    # ---------- dieu khien ----------
    def shape(self, x):
        if abs(x) < self.deadband:
            return 0.0
        x = (abs(x) - self.deadband) / (1 - self.deadband) * (1 if x > 0 else -1)
        return (1 - self.expo) * x + self.expo * x ** 3

    def disarm(self, why):
        if self.armed:
            self.armed = False
            self.cmd_pub.publish(Twist())
            self.get_logger().warn(f'DISARM: {why}')

    def tick(self):
        now = time.time()
        lost = self.ch is None or now - self.last_rc > 0.5 or (self.lq is not None and self.lq == 0)
        if lost:
            if not self.failsafe:
                self.get_logger().warn('Mat song tay khien -> dung xe')
            self.failsafe = True
            self.disarm('mat song')
            return
        self.failsafe = False
        ch = self.ch
        thr = (norm(ch[self.ch_thr]) + 1) / 2          # 0..1
        arm_sw = norm(ch[self.ch_arm]) > 0.3
        rev = norm(ch[self.ch_rev]) > 0.3
        m = norm(ch[self.ch_mode])
        mode = 'tay' if m < -0.3 else ('lang_thang' if m < 0.3 else 'kham_pha')

        # ARM nhu drone: gat AUX1 len khi ga thap nhat
        if arm_sw and not self.armed:
            if thr < 0.05 and not self.arm_blocked:
                self.armed = True
                self.estop_pub.publish(Bool(data=False))
                self.place_pub.publish(String(data=json.dumps({'op': 'cancel'})))
                self.get_logger().info('ARM')
            elif thr >= 0.05:
                self.arm_blocked = True               # ha ga ve 0 roi gat lai
        if not arm_sw:
            self.arm_blocked = False
            self.disarm('gat AUX1 xuong')

        if mode != self.mode:
            self.mode = mode
            self.explore_pub.publish(Bool(data=mode == 'kham_pha' and self.armed))
            self.wander_pub.publish(Bool(data=mode == 'lang_thang' and self.armed))
            if mode == 'tay':
                self.cmd_pub.publish(Twist())

        if not self.armed or mode != 'tay':
            return
        t = Twist()
        speed = self.shape(thr) * self.max_lin if thr > self.deadband else 0.0
        t.linear.x = -speed if rev else speed
        t.angular.z = -self.shape(norm(ch[self.ch_yaw])) * self.max_ang   # yaw phai = quay phai
        self.cmd_pub.publish(t)

    def slow_tick(self):
        st = {'ket_noi': not self.failsafe, 'arm': self.armed, 'che_do': self.mode, 'lq': self.lq,
              'cong': self.port, 'co_cong': os.path.exists(self.port)}
        self.state_pub.publish(String(data=json.dumps(st, ensure_ascii=False)))
        # Gui pin xe len tay khien (hien o man hinh telemetry cua AX12)
        if self.ser is not None and self.batt:
            pct = max(0, min(100, (self.batt - 9.6) / 3.0 * 100))
            try:
                self.ser.write(battery_frame(self.batt, pct))
            except Exception:  # noqa: BLE001
                pass


def main():
    rclpy.init()
    n = RcCrsf()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.cmd_pub.publish(Twist())
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
