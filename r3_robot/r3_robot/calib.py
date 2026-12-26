"""r3_calib: hieu chinh quang duong va goc quay cua xe R3.

Cach dung (ROS dang chay, xe dat tren san):
  ros2 run r3_robot r3_calib quay     # quay tai cho dung 1 vong that (360 do) bang phim A hoac D
  ros2 run r3_robot r3_calib thang    # di thang dung 1 m that (do bang thuoc) bang phim W

Chuong trinh cong don goc / quang duong xe TU TINH tu encoder. Khi xong, bam Enter,
nhap gia tri THAT (mac dinh 360 do hoac 1.0 m) -> tinh he so moi va ghi vao
~/r3_calib.yaml (r3 restart de ap dung).
"""
import math
import os
import re
import sys
import threading

import rclpy
from nav_msgs.msg import Odometry

# Luu rieng ngoai goi de cap nhat phan mem khong ghi de so lieu hieu chinh
CFG = os.path.expanduser('~/r3_calib.yaml')
TEMPLATE = 'r3_driver:\n  ros__parameters:\n    linear_scale: 1.0\n    angular_scale: 1.0\n'


def read_param(name, default):
    try:
        m = re.search(rf'^\s*{name}:\s*([-0-9.eE]+)', open(CFG).read(), re.M)
        return float(m.group(1)) if m else default
    except OSError:
        return default


def write_param(name, value):
    if not os.path.exists(CFG):
        open(CFG, 'w').write(TEMPLATE)
    s = open(CFG).read()
    s = re.sub(rf'^(\s*{name}:\s*)[-0-9.eE]+', rf'\g<1>{value:.4f}', s, count=1, flags=re.M)
    open(CFG, 'w').write(s)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else 'quay'
    if mode not in ('quay', 'thang'):
        print('Dung: r3_calib quay | thang')
        return
    rclpy.init()
    node = rclpy.create_node('r3_calib')
    st = {'last_yaw': None, 'yaw': 0.0, 'last_xy': None, 'dist': 0.0, 'show': True}

    def cb(m):
        q = m.pose.pose.orientation
        y = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if st['last_yaw'] is not None:
            d = (y - st['last_yaw'] + math.pi) % (2 * math.pi) - math.pi
            st['yaw'] += d
        st['last_yaw'] = y
        p = (m.pose.pose.position.x, m.pose.pose.position.y)
        if st['last_xy'] is not None:
            st['dist'] += math.hypot(p[0] - st['last_xy'][0], p[1] - st['last_xy'][1])
        st['last_xy'] = p
        if not st['show']:
            return
        if mode == 'quay':
            print(f"\r  Xe tu tinh da quay: {math.degrees(st['yaw']):8.1f} do   ", end='', flush=True)
        else:
            print(f"\r  Xe tu tinh da di:   {st['dist']:8.3f} m    ", end='', flush=True)

    node.create_subscription(Odometry, '/odom', cb, 20)
    def spin():
        try:
            rclpy.spin(node)
        except Exception:  # noqa: BLE001  tat chuong trinh
            pass
    threading.Thread(target=spin, daemon=True).start()

    if mode == 'quay':
        print('Danh dau huong mui xe. Giu phim A (hoac D) tren web cho xe quay CHAM dung 1 vong that.')
    else:
        print('Danh dau vi tri mui xe. Giu phim W cho xe di thang, dung lai sau khoang 1 m roi do bang thuoc.')
    try:
        input('Xong thi bam Enter...\n')
    except KeyboardInterrupt:
        print('\nHuy, khong ghi gi.')
        rclpy.try_shutdown()
        return
    st['show'] = False
    print()

    if mode == 'quay':
        meas = abs(math.degrees(st['yaw']))
        real = input('Goc quay THAT (do) [360]: ').strip() or '360'
        real = float(real)
        if meas < 10:
            print('Xe gan nhu khong quay, bo qua.')
            return
        old = read_param('angular_scale', 1.0)
        new = old * real / meas
        if not 0.3 <= real / meas <= 3.0:
            print(f'Ti le {real / meas:.2f} bat thuong (go nham?). Khong ghi, chay lai.')
            rclpy.try_shutdown()
            return
        print(f'Xe tu tinh {meas:.1f} do, that {real:.1f} do -> angular_scale {old:.3f} -> {new:.3f}')
        write_param('angular_scale', new)
    else:
        meas = st['dist']
        real = input('Quang duong THAT (m) [1.0]: ').strip() or '1.0'
        real = float(real)
        if meas < 0.05:
            print('Xe gan nhu khong di, bo qua.')
            return
        old = read_param('linear_scale', 1.0)
        new = old * real / meas
        if not 0.3 <= real / meas <= 3.0:
            print(f'Ti le {real / meas:.2f} bat thuong (go nham?). Khong ghi, chay lai.')
            rclpy.try_shutdown()
            return
        print(f'Xe tu tinh {meas:.3f} m, that {real:.3f} m -> linear_scale {old:.3f} -> {new:.3f}')
        write_param('linear_scale', new)
    print('Da ghi vao', CFG)
    print('Ap dung: r3 restart')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
