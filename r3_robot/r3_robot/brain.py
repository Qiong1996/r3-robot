"""r3_brain: "y chi" cua xe - quyet dinh khi nao Xiaozhi tu chu dong noi / hanh dong.

Xiaozhi la bo nao + giong noi, xe R3 la doi chan. Bo Xiaozhi (firmware R3) hoi Pi moi 2 s:
  GET http://<pi>:8090/xz/poll?state=idle|listening|speaking&last=<id>
Pi tra {"id": N, "text": "..."}; id moi -> bo tu danh thuc voi cau "text" (AI nhan nhu tin nhan dau),
AI tra loi bang giong va co the goi cac lenh MCP cua xe (kham_pha, di_toi, lang_thang...).

Su kien tu chu dong:
- Xiaozhi vua ket noi (bat nguon): chao, hoi co muon di kham pha khong
- Kham pha xong, toi cho da luu / khong toi duoc
- Pin yeu, xe bi lac vi tri, bi ket lau
- Ranh lau (15-40 phut ngau nhien): bat chuyen, ke chuyen, do vui, ru di dao/kham pha...
Gio yen lang (mac dinh 22h-7h): khong tu noi (tru khi goi tay qua /r3/say hoac r3 noi).

Goi tay: topic /r3/say (String), hoac  curl "http://<pi>:8090/xz/push?text=..."
Trang thai: /r3/xiaozhi (String JSON)
"""
import json
import os
import random
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, String

P = '[R3 tự động] '      # danh dau: day la "y nghi" cua chinh Xiaozhi, khong phai chu nha noi

IDLE_TOPICS = [
    'Bạn thấy hơi chán vì lâu rồi không ai nói chuyện. Hãy chủ động hỏi han chủ nhà một câu ngắn, tự nhiên.',
    'Hãy kể cho chủ nhà một câu chuyện ngắn vui (khoảng 1 phút), rồi hỏi họ có thích không.',
    'Hãy đố chủ nhà một câu đố vui ngắn, chờ họ trả lời.',
    'Hãy rủ chủ nhà cho bạn đi dạo quanh nhà một vòng. Nếu họ đồng ý thì gọi công cụ lang_thang hoặc kham_pha.',
    'Hãy kể một điều thú vị ngắn bạn biết (khoa học, lịch sử, động vật…), rồi hỏi chủ nhà có biết không.',
    'Hãy nhắc chủ nhà uống nước hoặc đứng dậy vận động một chút, giọng quan tâm, thật ngắn.',
    'Hãy hỏi chủ nhà hôm nay thế nào, có việc gì bạn giúp được không.',
]


class Brain(Node):
    def __init__(self):
        super().__init__('r3_brain')
        p = self.declare_parameter
        self.port = p('port', int(os.environ.get('R3_BRAIN_PORT', '8090'))).value
        self.proactive = p('proactive', os.environ.get('R3_PROACTIVE', '1') == '1').value
        self.quiet = p('quiet_hours', os.environ.get('R3_QUIET', '22-7')).value
        self.idle_min = p('idle_min_minutes', float(os.environ.get('R3_IDLE_MIN', '15'))).value
        self.idle_max = p('idle_max_minutes', float(os.environ.get('R3_IDLE_MAX', '40'))).value

        # xiaozhi.me chi nhan TU DANH THUC o kenh danh thuc (cau dai -> loi "do not send long text").
        # Vi vay bo chi duoc danh thuc bang dung tu danh thuc; noi dung can noi de o Pi, Xiaozhi tu goi
        # cong cu viec_can_lam (r3_mcp) -> GET /xz/pending de lay.
        self.wake_text = os.environ.get('R3_WAKE_TEXT', '你好小智')
        self.pending = ''
        self.pending_time = 0.0
        self.lock = threading.Lock()
        self.event_id = int(time.time()) % 100000
        self.event_text = ''
        self.queue = []                  # (text, expire_time)
        self.board_state = 'offline'
        self.board_seen = 0.0
        self.board_online_since = 0.0
        self.greeted = False
        self.last_talk = time.time()     # lan cuoi co hoi thoai
        self.next_idle = self.pick_idle()
        self.cool = {}                   # khoa -> thoi diem duoc noi lai
        self.blocked_since = None
        self.pose_lost_said = False
        # Camera cua Xiaozhi: bo POST hinh JPEG len /cam/frame khi co nguoi xem web
        self.cam_frame = None
        self.cam_frame_time = 0.0
        self.cam_cond = threading.Condition()
        self.cam_viewer_time = 0.0       # lan cuoi trinh duyet xem
        self.cam_screen = False          # hien truc tiep len man hinh bo

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.state_pub = self.create_publisher(String, 'r3/xiaozhi', latched)
        self.create_subscription(String, 'r3/say', lambda m: self.push(m.data, force=True), 10)
        self.create_subscription(String, 'r3/explore_state', self.on_explore, 10)
        self.create_subscription(String, 'r3/place_state', self.on_place, 10)
        self.create_subscription(Float32, 'battery_voltage', self.on_batt, 10)
        self.create_subscription(Bool, 'r3/pose_ok', self.on_pose_ok, latched)
        self.create_subscription(String, 'r3/pose_status', self.on_pose_status, latched)
        self.create_subscription(Bool, 'r3/blocked', self.on_blocked, 10)
        self.create_timer(5.0, self.tick)

        srv = ThreadingHTTPServer(('0.0.0.0', self.port), self.handler())
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.get_logger().info(f'r3_brain: cho bo Xiaozhi hoi tai cong {self.port}, chu dong={self.proactive}, '
                               f'gio yen lang={self.quiet}')

    # ---------- tien ich ----------
    def pick_idle(self):
        return time.time() + 60 * random.uniform(self.idle_min, self.idle_max)

    def quiet_now(self):
        try:
            a, b = (int(x) for x in str(self.quiet).split('-'))
        except ValueError:
            return False
        h = time.localtime().tm_hour
        return (a <= h or h < b) if a > b else (a <= h < b)

    def cooled(self, key, secs):
        now = time.time()
        if now < self.cool.get(key, 0):
            return False
        self.cool[key] = now + secs
        return True

    def push(self, text, force=False, ttl=300):
        """Xep mot cau cho Xiaozhi tu noi. force: ca gio yen lang / che do chu dong tat."""
        if not force and (not self.proactive or self.quiet_now()):
            return
        with self.lock:
            self.queue.append((text, time.time() + ttl))
        self.get_logger().info(f'Xep cau cho Xiaozhi: {text[:80]}')

    def publish_state(self):
        self.state_pub.publish(String(data=json.dumps({
            'trang_thai': self.board_state, 'online': time.time() - self.board_seen < 10,
            'chu_dong': self.proactive, 'yen_lang': self.quiet_now(),
            'cho_noi': len(self.queue),
            'bat_chuyen_sau_phut': max(0, round((self.next_idle - time.time()) / 60)),
        }, ensure_ascii=False)))

    # ---------- HTTP cho bo Xiaozhi ----------
    def handler(self):
        brain = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def send_json(self, body):
                data = json.dumps(body, ensure_ascii=False).encode()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Access-Control-Allow-Origin', '*')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_POST(self):
                u = urlparse(self.path)
                if u.path != '/cam/frame':
                    self.send_response(404)
                    self.end_headers()
                    return
                n = int(self.headers.get('Content-Length', 0))
                if 0 < n < 400000:
                    data = self.rfile.read(n)
                    with brain.cam_cond:
                        brain.cam_frame = data
                        brain.cam_frame_time = time.time()
                        brain.cam_cond.notify_all()
                self.send_json(brain.cam_flags())

            def do_GET(self):
                u = urlparse(self.path)
                q = parse_qs(u.query)
                if u.path == '/cam/stream':
                    return brain.serve_mjpeg(self)
                if u.path == '/cam/screen':
                    brain.cam_screen = q.get('on', ['0'])[0] == '1'
                    return self.send_json(brain.cam_flags())
                if u.path == '/cam/status':
                    brain.cam_viewer_time = time.time()
                    return self.send_json(dict(brain.cam_flags(), board=brain.board_state,
                                               age=round(time.time() - brain.cam_frame_time, 1)))
                if u.path == '/xz/pending':
                    with brain.lock:
                        t = brain.pending if time.time() - brain.pending_time < 180 else ''
                        brain.pending = ''
                    return self.send_json({'viec': t})
                if u.path == '/xz/poll':
                    body = brain.on_poll(q.get('state', ['idle'])[0])
                elif u.path == '/xz/push':
                    brain.push(q.get('text', [''])[0], force=True)
                    body = {'ok': True}
                else:
                    self.send_response(404)
                    self.end_headers()
                    return
                self.send_json(body)
        return H

    def cam_flags(self):
        web = time.time() - self.cam_viewer_time < 8
        return {'cam': int(web), 'screen': int(self.cam_screen)}

    def serve_mjpeg(self, h):
        h.send_response(200)
        h.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        h.send_header('Cache-Control', 'no-cache')
        h.send_header('Access-Control-Allow-Origin', '*')
        h.end_headers()
        last = 0.0
        try:
            while True:
                self.cam_viewer_time = time.time()
                with self.cam_cond:
                    self.cam_cond.wait_for(lambda: self.cam_frame_time > last, timeout=2.0)
                    frame, last = self.cam_frame, self.cam_frame_time
                if frame is None or time.time() - last > 2.0:
                    continue
                h.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                              + str(len(frame)).encode() + b'\r\n\r\n' + frame + b'\r\n')
                h.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass

    def on_poll(self, state):
        now = time.time()
        with self.lock:
            if now - self.board_seen > 30:
                self.board_online_since = now
                self.greeted = False
            self.board_seen = now
            self.board_state = state
            if state != 'idle':
                self.last_talk = now
                self.next_idle = self.pick_idle()
            # Bo ranh -> phat cau tiep theo trong hang doi (moi cau 1 id moi)
            self.queue = [(t, e) for t, e in self.queue if e > now]
            if state == 'idle' and self.queue and now - self.last_talk > 4:
                text, _ = self.queue.pop(0)
                self.event_id += 1
                self.event_text = self.wake_text
                self.pending, self.pending_time = text, now
                self.last_talk = now
            return dict({'id': self.event_id, 'text': self.event_text}, **self.cam_flags())

    # ---------- su kien tu xe ----------
    def on_explore(self, m):
        if m.data.startswith('🏁') and self.cooled('explore_done', 120):
            self.push(P + 'Bạn vừa tự khám phá xong ngôi nhà và đã lưu bản đồ. Hãy báo cho chủ nhà biết một cách '
                          'hào hứng, kể ngắn bạn đã đi những đâu, rồi hỏi họ muốn đặt tên chỗ nào không '
                          '(ví dụ chỗ sạc, phòng khách) để lần sau bạn tự đi tới.')
        elif m.data.startswith('⚠') and self.cooled('explore_warn', 600):
            self.push(P + f'Bạn đang khám phá nhà thì gặp vấn đề: "{m.data}". Báo ngắn cho chủ nhà và nhờ giúp.')

    def on_place(self, m):
        if m.data.startswith('✅') and self.cooled('place_ok', 30):
            self.push(P + f'Bạn vừa tự đi tới nơi: {m.data[2:]}. Báo ngắn cho chủ nhà là bạn đã tới.')
        elif m.data.startswith('Không tới được') and self.cooled('place_fail', 60):
            self.push(P + f'{m.data}. Hãy nói với chủ nhà là đường bị chặn và hỏi họ có thể dọn giúp không.')

    def on_batt(self, m):
        v = float(m.data)
        if 5.0 < v < 10.6 and self.cooled('batt', 1800):
            self.push(P + f'Pin của bạn còn yếu ({v:.1f} V). Hãy nói với chủ nhà là bạn hơi mệt, nhờ cắm sạc giúp.')

    def on_pose_ok(self, m):
        if m.data:
            self.pose_lost_said = False

    def on_pose_status(self, m):
        if m.data.startswith('⚠') and not self.pose_lost_said and self.cooled('pose', 600):
            self.pose_lost_said = True
            self.push(P + 'Bạn vừa thức dậy nhưng không nhận ra mình đang ở đâu trong nhà (có lẽ ai đó đã bế bạn '
                          'đi chỗ khác). Hãy nói với chủ nhà và nhờ họ mở web để đặt lại vị trí, hoặc bảo bạn '
                          '"tìm vị trí" để bạn tự quay một vòng dò lại.')

    def on_blocked(self, m):
        now = time.time()
        if m.data:
            if self.blocked_since is None:
                self.blocked_since = now
            elif now - self.blocked_since > 25 and self.cooled('blocked', 300):
                self.push(P + 'Bạn bị vật cản chặn phía trước khá lâu, không đi tiếp được. Nhờ chủ nhà dọn đường '
                              'hoặc bảo bạn quay hướng khác.')
        else:
            self.blocked_since = None

    def tick(self):
        now = time.time()
        online = now - self.board_seen < 10
        # Chao khi bo Xiaozhi vua ket noi (moi lan bat nguon)
        if online and not self.greeted and now - self.board_online_since > 6:
            self.greeted = True
            self.push(P + 'Bạn vừa thức dậy trong thân xe robot R3 (đôi chân của bạn). Hãy chào chủ nhà thật ngắn, '
                          'vui vẻ, rồi hỏi họ có muốn bạn đi khám phá nhà hay đi dạo một vòng không.')
        # Ranh lau -> tu bat chuyen
        if online and self.board_state == 'idle' and now > self.next_idle:
            self.next_idle = self.pick_idle()
            self.push(P + random.choice(IDLE_TOPICS))
        self.publish_state()


def main():
    rclpy.init()
    n = Brain()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
