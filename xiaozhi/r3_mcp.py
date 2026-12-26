#!/usr/bin/env python3
"""
MCP server cho xe R3: cho phep Xiaozhi (xiaozhi.me) dieu khien xe bang giong noi.

Duong di lenh:
  Giong noi -> bo Xiaozhi -> xiaozhi.me (AI) -> MCP endpoint -> mcp_pipe.py -> file nay
  -> UART /dev/ttyAMA0 (GPIO 14/15) -> Waveshare General Driver (ESP32) -> motor

Lenh gui xuong General Driver (JSON, 115200 baud):
  {"T":13,"X":<m/s>,"Z":<rad/s>}  dieu khien van toc kin (ROS control)
  {"T":1,"L":0,"R":0}             dung han hai banh
  {"T":130}                       hoi thong tin chassis (feedback)

AN TOAN
- Toc do bi kep: MAX_LIN m/s, MAX_ANG rad/s.
- Moi lenh di chuyen bi kep thoi gian toi da MAX_DURATION giay.
- Chuyen dong chay o luong nen, gui lai lenh moi 0.3 s (General Driver tu dung neu
  khong nhan lenh moi trong khoang 3 s). Het thoi gian -> gui lenh dung.
- Lenh `dung` co hieu luc ngay, ke ca khi dang chay.
- Thoat chuong trinh (Ctrl+C, mat ket noi) -> gui lenh dung.
"""

import json
import logging
import math
import os
import sys
import threading
import time

import socket

try:
    import serial
except ImportError:
    serial = None

try:  # mcp 1.x
    from mcp.server.fastmcp import FastMCP
except ModuleNotFoundError:  # mcp 2.x doi ten FastMCP -> MCPServer
    from mcp.server.mcpserver import MCPServer as FastMCP

# ---------------- Cau hinh ----------------
PORT = os.environ.get("R3_SERIAL", "auto")   # auto: co ROS (r3_driver) thi di qua UDP, khong thi mo UART
# R3_SERIAL=udp: gui lenh qua node ROS 2 r3_driver (127.0.0.1:R3_UDP_PORT) thay vi mo UART.
# Dung khi dang chay ROS 2 (ban do / tu di) de 2 chuong trinh khong gianh cong UART.
UDP_PORT = int(os.environ.get("R3_UDP_PORT", "9870"))
BAUD = int(os.environ.get("R3_BAUD", "115200"))

MAX_LIN = float(os.environ.get("R3_MAX_LIN", "0.3"))      # m/s
MAX_ANG = float(os.environ.get("R3_MAX_ANG", "1.0"))      # rad/s
DEF_LIN = float(os.environ.get("R3_DEF_LIN", "0.2"))      # m/s mac dinh
DEF_ANG = float(os.environ.get("R3_DEF_ANG", "0.6"))      # rad/s mac dinh
MAX_DURATION = float(os.environ.get("R3_MAX_DURATION", "8"))  # giay / 1 lenh
RESEND_PERIOD = 0.3

# He so hieu chinh (do thuc te roi sua): quang duong / goc thuc te chia cho lenh
LIN_SCALE = float(os.environ.get("R3_LIN_SCALE", "1.0"))
ANG_SCALE = float(os.environ.get("R3_ANG_SCALE", "1.0"))

DRY_RUN = os.environ.get("R3_DRY_RUN", "0") == "1"  # =1: khong mo serial, chi in log

logging.basicConfig(level=logging.INFO, stream=sys.stderr,
                    format="%(asctime)s R3 %(levelname)s %(message)s")
log = logging.getLogger("r3")


# ---------------- Giao tiep General Driver ----------------
class Base:
    def __init__(self):
        self.lock = threading.Lock()
        self.ser = None
        self.udp = None
        port = PORT
        if not DRY_RUN and port == "auto":
            port = "udp" if self._udp_alive() else "/dev/ttyAMA0"
            log.info("Tu chon ket noi: %s", port)
        self.mode = "dry" if DRY_RUN else ("udp" if port == "udp" else "serial")
        if not DRY_RUN and port == "udp":
            self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp.settimeout(1.0)
        elif not DRY_RUN:
            log.warning("KHONG qua ROS: lenh Xiaozhi se KHONG co lop chan vat can!")
            self.ser = serial.Serial(port, BAUD, timeout=0.2)
            time.sleep(0.2)
            self.ser.reset_input_buffer()

    @staticmethod
    def _udp_alive():
        for _ in range(15):                       # cho r3_driver toi ~30 s luc bat nguon
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.settimeout(1.0)
                s.sendto(b'{"T":130}\n', ("127.0.0.1", UDP_PORT))
                s.recvfrom(4096)
                return True
            except OSError:
                time.sleep(1.0)
        return False

    def ros(self, cmd, **kw):
        """Lenh cap cao toi ROS (kham pha, lang thang, cho da luu...). Chi co khi chay qua UDP."""
        if self.mode == "dry":
            log.info("DRY ros %s %s", cmd, kw)
            return True
        if self.mode != "udp":
            return False
        self.send(dict({"T": "ros", "cmd": cmd}, **kw))
        return True

    def send(self, obj):
        line = json.dumps(obj, separators=(",", ":")) + "\n"
        with self.lock:
            if self.udp:
                self.udp.sendto(line.encode(), ("127.0.0.1", UDP_PORT))
            elif self.ser:
                self.ser.write(line.encode())
            else:
                log.info("DRY %s", line.strip())

    def stop(self):
        self.send({"T": 1, "L": 0, "R": 0})

    def feedback(self, wait=1.0):
        """Gui {"T":130} va doc dong JSON tra ve dau tien."""
        if self.udp:
            with self.lock:
                self.udp.sendto(b'{"T":130}\n', ("127.0.0.1", UDP_PORT))
                try:
                    data, _ = self.udp.recvfrom(4096)
                    return json.loads(data.decode().strip() or "{}")
                except (socket.timeout, json.JSONDecodeError):
                    return {"error": "khong nhan duoc phan hoi tu r3_driver (ROS 2 da chay chua?)"}
        if not self.ser:
            return {"dry_run": True}
        with self.lock:
            self.ser.reset_input_buffer()
            self.ser.write(b'{"T":130}\n')
            end = time.time() + wait
            while time.time() < end:
                raw = self.ser.readline().decode(errors="ignore").strip()
                if raw.startswith("{"):
                    try:
                        d = json.loads(raw)
                    except json.JSONDecodeError:
                        continue
                    if d.get("T") == 1001:   # bo qua dong echo {"T":130}
                        return d
        return {"error": "khong nhan duoc phan hoi tu General Driver"}


base = Base()


# ---------------- Bo chay chuyen dong o luong nen ----------------
class Motion:
    def __init__(self):
        self.cancel = threading.Event()
        self.thread = None
        self.lock = threading.Lock()
        self.status = "dang dung"

    def _run(self, x, z, duration):
        self.status = f"dang chay X={x:.2f} m/s Z={z:.2f} rad/s trong {duration:.1f}s"
        end = time.time() + duration
        try:
            while time.time() < end and not self.cancel.is_set():
                base.send({"T": 13, "X": round(x, 3), "Z": round(z, 3)})
                self.cancel.wait(RESEND_PERIOD)
        finally:
            base.stop()
            self.status = "dang dung"

    def start(self, x, z, duration):
        x = max(-MAX_LIN, min(MAX_LIN, x))
        z = max(-MAX_ANG, min(MAX_ANG, z))
        duration = max(0.0, min(MAX_DURATION, duration))
        with self.lock:
            self.stop_now()
            self.cancel.clear()
            self.thread = threading.Thread(target=self._run, args=(x, z, duration), daemon=True)
            self.thread.start()
        return x, z, duration

    def stop_now(self):
        self.cancel.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        base.stop()


motion = Motion()

# ---------------- MCP tools ----------------
mcp = FastMCP("R3Robot")
CAN_ROS = "Can chay ROS tren xe (r3 start) de dung lenh nay."
MAX_BACK_M = float(os.environ.get("R3_MAX_BACK_M", "0.3"))    # xe KHONG co camera phia sau
BACK_SPEED = float(os.environ.get("R3_BACK_SPEED", "0.1"))


def r3_info():
    fb = base.feedback()
    return fb.get("r3", {}) if isinstance(fb, dict) else {}


def ready_to_move():
    base.ros("resume")      # bo trang thai dung khan (neu co) de lenh moi chay duoc


@mcp.tool()
def tien(met: float = 0.5, toc_do: float = DEF_LIN) -> dict:
    """Cho xe R3 di thang VE PHIA TRUOC mot quang duong (met, toi da ~1.5 m moi lenh).
    Dung khi nguoi dung noi 'tien', 'di toi', 'di thang'. Xe tu dung truoc vat can
    (camera phia truoc). Neu ket qua bao bi chan thi hay quay sang huong khac."""
    info = r3_info()
    d = info.get("vat_can_phia_truoc_m")
    if isinstance(d, (int, float)) and d < 0.35:
        return {"ok": False, "ly_do": f"co vat can phia truoc cach {d} m, khong tien duoc. Hay quay trai/phai truoc."}
    ready_to_move()
    v = min(abs(toc_do) or DEF_LIN, MAX_LIN)
    duration = abs(met) / v / LIN_SCALE
    x, z, dd = motion.start(v, 0.0, duration)
    kq = {"ok": True, "toc_do": x, "thoi_gian_s": round(dd, 2)}
    if isinstance(d, (int, float)):
        kq["vat_can_phia_truoc_m"] = d
    return kq


@mcp.tool()
def lui(met: float = 0.2) -> dict:
    """Cho xe R3 LUI cham mot doan ngan (toi da 0.3 m). Xe KHONG co camera phia sau nen
    chi lui khi that can thiet; muon doi huong thi dung lenh quay thay vi lui."""
    m = min(abs(met), MAX_BACK_M)
    ready_to_move()
    x, z, d = motion.start(-BACK_SPEED, 0.0, m / BACK_SPEED / LIN_SCALE)
    return {"ok": True, "met": round(m, 2), "ghi_chu": "lui toi da 0.3 m vi khong co camera sau" if m < abs(met) else ""}


@mcp.tool()
def quay(do: float = 90.0, huong: str = "trai") -> dict:
    """Quay xe R3 tai cho. do: goc quay (do, vd 90, 180). huong: 'trai' hoac 'phai'."""
    w = DEF_ANG
    sign = 1.0 if huong.strip().lower() in ("trai", "trái", "left", "l") else -1.0
    ready_to_move()
    duration = math.radians(abs(do)) / w / ANG_SCALE
    x, z, d = motion.start(0.0, sign * w, duration)
    return {"ok": True, "huong": "trai" if sign > 0 else "phai", "thoi_gian_s": round(d, 2)}


@mcp.tool()
def di_cong(toc_do: float = 0.15, toc_do_quay: float = 0.4, giay: float = 3.0) -> dict:
    """Cho xe vua di toi vua re (di theo cung). toc_do m/s (chi di toi), toc_do_quay rad/s
    (duong = re trai, am = re phai), giay: thoi gian chay (toi da 8)."""
    ready_to_move()
    x, z, d = motion.start(max(0.0, toc_do), toc_do_quay, giay)
    return {"ok": True, "X": x, "Z": z, "thoi_gian_s": round(d, 2)}


@mcp.tool()
def dung() -> dict:
    """DUNG XE NGAY LAP TUC va tat moi che do tu chay (kham pha, lang thang, di toi cho).
    Luon goi khi nguoi dung noi 'dung', 'stop', 'thoi', 'phanh', hoac co nguy hiem."""
    motion.stop_now()
    base.ros("estop")
    return {"ok": True, "trang_thai": "da dung, da tat moi che do tu chay"}


@mcp.tool()
def kham_pha(bat: bool = True) -> dict:
    """Bat/tat che do TU KHAM PHA NHA: xe tu di toi cac vung chua biet de ve ban do, tu ne vat can,
    xong tu luu ban do. Dung khi nguoi dung noi 'di kham pha', 've ban do nha', 'tu di quanh nha'."""
    motion.stop_now()
    if not base.ros("explore", on=bool(bat)):
        return {"ok": False, "ly_do": CAN_ROS}
    time.sleep(1.0)
    return {"ok": True, "kham_pha": r3_info().get("kham_pha", "da gui lenh")}


@mcp.tool()
def lang_thang(bat: bool = True) -> dict:
    """Bat/tat che do TU DI LANG THANG ne vat can (khong can ban do)."""
    motion.stop_now()
    if not base.ros("wander", on=bool(bat)):
        return {"ok": False, "ly_do": CAN_ROS}
    return {"ok": True, "lang_thang": "bat" if bat else "tat"}


@mcp.tool()
def luu_cho(ten: str) -> dict:
    """Luu CHO XE DANG DUNG voi mot cai ten (vd 'cho sac', 'phong khach', 'bep') de sau nay
    bao xe di toi. Dung khi nguoi dung noi 'nho cho nay la ...', 'day la ...'."""
    if not base.ros("place", arg={"op": "save", "name": ten}):
        return {"ok": False, "ly_do": CAN_ROS}
    time.sleep(0.8)
    return {"ok": True, "ket_qua": r3_info().get("di_toi_cho", "")}


@mcp.tool()
def di_toi(ten: str) -> dict:
    """Cho xe TU DI TOI mot cho da luu ten (vd 'cho sac', 'phong khach'), tu tim duong va ne vat can.
    Dung khi nguoi dung noi 'di toi ...', 've ...', 'qua ...'."""
    motion.stop_now()
    if not base.ros("place", arg={"op": "go", "name": ten}):
        return {"ok": False, "ly_do": CAN_ROS}
    time.sleep(1.0)
    info = r3_info()
    return {"ok": True, "ket_qua": info.get("di_toi_cho", ""), "cac_cho_da_luu": info.get("cac_cho_da_luu", "")}


@mcp.tool()
def tim_vi_tri() -> dict:
    """Xe quay 1 vong va tu do xem minh dang o dau tren ban do da luu. Dung khi xe bi doi cho,
    'em dang o dau', hoac khi trang thai bao chua biet vi tri."""
    motion.stop_now()
    if not base.ros("relocalize"):
        return {"ok": False, "ly_do": CAN_ROS}
    return {"ok": True, "ghi_chu": "xe dang quay 1 vong de do vi tri, mat khoang 15 giay"}


@mcp.tool()
def luu_ban_do() -> dict:
    """Luu ban do nha ngay bay gio (binh thuong xe tu luu)."""
    if not base.ros("save_now"):
        return {"ok": False, "ly_do": CAN_ROS}
    time.sleep(1.5)
    return {"ok": True, "ket_qua": r3_info().get("ban_do", "")}


@mcp.tool()
def trang_thai() -> dict:
    """Doc trang thai xe R3: pin, dang lam gi (kham pha, lang thang, di toi cho), vi tri tren ban do,
    vat can phia truoc, cac cho da luu."""
    fb = base.feedback()
    kq = {"chuyen_dong": motion.status, "ket_noi": base.mode}
    v = fb.get("v") if isinstance(fb, dict) else None
    if isinstance(v, (int, float)):
        pct = max(0, min(100, round((v - 9.6) / (12.6 - 9.6) * 100)))   # pin 3S: 9.6 V can, 12.6 V day
        kq["pin_V"] = round(v, 2)
        kq["pin_phan_tram"] = pct
        if v < 10.5:
            kq["canh_bao"] = "pin yeu, nen sac"
    if isinstance(fb, dict):
        kq.update(fb.get("r3", {}))
        if "error" in fb:
            kq["loi"] = fb["error"]
    return kq



# ---------------- Mat va tai: tin tuc, tim kiem, thoi tiet, tri nho (chay tren Pi, can Internet) ----------------
import html as _html
import re as _re
import urllib.parse as _up
import urllib.request as _ur
import xml.etree.ElementTree as _ET

UA = {"User-Agent": "Mozilla/5.0 (X11; Linux aarch64) R3Robot/1.0"}
MEM_FILE = os.path.expanduser(os.environ.get("R3_MEMORY", "~/r3_xiaozhi/tri_nho.json"))
VNE = {"moi nhat": "tin-moi-nhat", "thoi su": "thoi-su", "the gioi": "the-gioi", "kinh doanh": "kinh-doanh",
       "giai tri": "giai-tri", "the thao": "the-thao", "phap luat": "phap-luat", "giao duc": "giao-duc",
       "suc khoe": "suc-khoe", "doi song": "gia-dinh", "du lich": "du-lich", "khoa hoc": "khoa-hoc",
       "cong nghe": "so-hoa", "so hoa": "so-hoa", "xe": "oto-xe-may", "noi bat": "tin-noi-bat"}


def _bo_dau(t):
    import unicodedata
    t = unicodedata.normalize("NFD", t.lower()).replace("đ", "d")
    return "".join(c for c in t if unicodedata.category(c) != "Mn").strip()


def _get(url, timeout=8, limit=600000):
    with _ur.urlopen(_ur.Request(url, headers=UA), timeout=timeout) as r:
        return r.read(limit).decode(r.headers.get_content_charset() or "utf-8", errors="ignore")


def _text(h):
    h = _re.sub(r"(?is)<(script|style|noscript|svg|nav|footer|header).*?</\1>", " ", h)
    h = _re.sub(r"(?s)<[^>]+>", " ", h)
    return _re.sub(r"\s+", " ", _html.unescape(h)).strip()


def parse_rss(xml_text, n=8):
    root = _ET.fromstring(xml_text)
    out = []
    for it in root.iter("item"):
        title = (it.findtext("title") or "").strip()
        desc = _text(it.findtext("description") or "")[:220]
        if title:
            out.append({"tieu_de": title, "tom_tat": desc, "thoi_gian": (it.findtext("pubDate") or "")[:22],
                        "link": (it.findtext("link") or "").strip()})
        if len(out) >= n:
            break
    return out


@mcp.tool()
def viec_can_lam() -> dict:
    """LUON GOI DAU TIEN moi khi ban vua duoc danh thuc: xem than xe R3 co viec gi muon ban noi/lam
    khong (chao buoi sang, kham pha xong, pin yeu, tu bat chuyen...). Neu co 'viec' thi lam theo ngay,
    khong doc lai cau do. Neu rong thi tro chuyen binh thuong voi chu nha."""
    try:
        j = json.loads(_get("http://127.0.0.1:" + os.environ.get("R3_BRAIN_PORT", "8090") + "/xz/pending", timeout=2))
    except Exception:  # noqa: BLE001
        return {"viec": ""}
    return {"viec": j.get("viec", "")}


@mcp.tool()
def tin_tuc(chu_de: str = "moi nhat", so_tin: int = 6) -> dict:
    """Doc TIN TUC MOI NHAT tu bao VnExpress (Viet Nam). chu_de: moi nhat, noi bat, thoi su, the gioi,
    kinh doanh, giai tri, the thao, phap luat, giao duc, suc khoe, doi song, du lich, khoa hoc, cong nghe, xe.
    Dung khi nguoi dung hoi tin tuc, thoi su, 'hom nay co gi moi'. Hay tom tat ngan gon bang loi cua ban."""
    k = _bo_dau(chu_de)
    slug = next((v for kk, v in VNE.items() if kk in k), "tin-moi-nhat")
    try:
        items = parse_rss(_get(f"https://vnexpress.net/rss/{slug}.rss"), max(1, min(10, so_tin)))
    except Exception as e:  # noqa: BLE001
        return {"ok": False, "loi": f"khong tai duoc tin: {e}"}
    return {"ok": True, "nguon": "VnExpress", "chu_de": slug, "tin": items,
            "ghi_chu": "Tom tat bang loi cua ban, khong doc nguyen van; neu nguoi dung muon chi tiet thi dung doc_trang(link)."}


def parse_ddg(h, n=5):
    out = []
    for m in _re.finditer(r'(?s)<a[^>]+class="result__a"[^>]+href="([^"]+)"[^>]*>(.*?)</a>.*?'
                          r'class="result__snippet"[^>]*>(.*?)</a>', h):
        url = m.group(1)
        q = _up.parse_qs(_up.urlparse(url).query).get("uddg")
        out.append({"tieu_de": _text(m.group(2)), "tom_tat": _text(m.group(3))[:300],
                    "link": _up.unquote(q[0]) if q else url})
        if len(out) >= n:
            break
    return out


@mcp.tool()
def tim_kiem(cau_hoi: str) -> dict:
    """TIM KIEM TREN INTERNET (web + Wikipedia tieng Viet). Dung khi can thong tin moi, su kien gan day,
    gia ca, ket qua the thao, dinh nghia, hoac bat cu dieu gi ban khong chac. Sau do tra loi ngan gon."""
    kq = {"ok": True, "cau_hoi": cau_hoi, "web": [], "wikipedia": []}
    try:
        kq["web"] = parse_ddg(_get("https://html.duckduckgo.com/html/?kl=vn-vi&q=" + _up.quote(cau_hoi)))
    except Exception as e:  # noqa: BLE001
        kq["loi_web"] = str(e)
    try:
        j = json.loads(_get("https://vi.wikipedia.org/w/api.php?action=query&list=search&format=json&srlimit=3&srsearch="
                            + _up.quote(cau_hoi)))
        kq["wikipedia"] = [{"tieu_de": r["title"], "tom_tat": _text(r.get("snippet", ""))}
                           for r in j.get("query", {}).get("search", [])]
    except Exception as e:  # noqa: BLE001
        kq["loi_wiki"] = str(e)
    if not kq["web"] and not kq["wikipedia"]:
        kq["ok"] = False
    return kq


@mcp.tool()
def doc_trang(link: str) -> dict:
    """Doc noi dung chu cua mot trang web (link lay tu tin_tuc hoac tim_kiem) de tra loi chi tiet hon.
    Chi tom tat lai bang loi cua ban."""
    try:
        t = _text(_get(link))
    except Exception as e:  # noqa: BLE001
        return {"ok": False, "loi": str(e)}
    return {"ok": True, "noi_dung": t[:3500]}


WMO = {0: "trời quang", 1: "ít mây", 2: "có mây", 3: "nhiều mây", 45: "sương mù", 48: "sương mù",
       51: "mưa phùn nhẹ", 53: "mưa phùn", 55: "mưa phùn dày", 61: "mưa nhỏ", 63: "mưa vừa", 65: "mưa to",
       80: "mưa rào nhẹ", 81: "mưa rào", 82: "mưa rào rất to", 95: "dông", 96: "dông kèm mưa đá", 99: "dông mạnh"}


@mcp.tool()
def thoi_tiet(thanh_pho: str = "Ha Noi") -> dict:
    """Xem THOI TIET hien tai va 3 ngay toi cua mot thanh pho (mac dinh Ha Noi)."""
    try:
        g = json.loads(_get("https://geocoding-api.open-meteo.com/v1/search?count=1&language=vi&name="
                            + _up.quote(thanh_pho)))
        loc = (g.get("results") or [None])[0]
        if not loc:
            return {"ok": False, "loi": f"khong tim thay {thanh_pho}"}
        w = json.loads(_get(
            f"https://api.open-meteo.com/v1/forecast?latitude={loc['latitude']}&longitude={loc['longitude']}"
            "&current=temperature_2m,relative_humidity_2m,weather_code,wind_speed_10m"
            "&daily=weather_code,temperature_2m_max,temperature_2m_min,precipitation_probability_max"
            "&forecast_days=3&timezone=auto"))
    except Exception as e:  # noqa: BLE001
        return {"ok": False, "loi": str(e)}
    c, d = w.get("current", {}), w.get("daily", {})
    return {"ok": True, "noi": f"{loc.get('name')}, {loc.get('country', '')}",
            "bay_gio": {"nhiet_do_C": c.get("temperature_2m"), "do_am_%": c.get("relative_humidity_2m"),
                        "gio_km_h": c.get("wind_speed_10m"), "troi": WMO.get(c.get("weather_code"), "")},
            "cac_ngay": [{"ngay": d["time"][i], "troi": WMO.get(d["weather_code"][i], ""),
                          "thap_C": d["temperature_2m_min"][i], "cao_C": d["temperature_2m_max"][i],
                          "kha_nang_mua_%": d["precipitation_probability_max"][i]} for i in range(len(d.get("time", [])))]}


@mcp.tool()
def ngay_gio() -> dict:
    """Ngay gio hien tai (gio Viet Nam). Dung khi can biet hom nay la ngay nao, may gio."""
    t = time.localtime()
    thu = ["Thứ Hai", "Thứ Ba", "Thứ Tư", "Thứ Năm", "Thứ Sáu", "Thứ Bảy", "Chủ Nhật"][t.tm_wday]
    return {"ngay_gio": time.strftime("%H:%M %d/%m/%Y", t), "thu": thu}


def _mem_load():
    try:
        return json.load(open(MEM_FILE, encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return []


def _mem_save(m):
    os.makedirs(os.path.dirname(MEM_FILE), exist_ok=True)
    tmp = MEM_FILE + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(m[-500:], f, ensure_ascii=False, indent=1)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, MEM_FILE)


@mcp.tool()
def ghi_nho(noi_dung: str, chu_de: str = "chung") -> dict:
    """GHI NHO LAU DAI mot dieu ban hoc duoc ve chu nha / gia dinh / ngoi nha (ten, so thich, thoi quen,
    lich hen, dieu duoc dan, cho dat do...). Tu dong goi khi nghe dieu dang nho, khong can hoi. chu_de vd:
    'chu nha', 'gia dinh', 'so thich', 'lich', 'nha cua', 'dan do'."""
    m = _mem_load()
    noi_dung = noi_dung.strip()
    if not noi_dung:
        return {"ok": False}
    m = [x for x in m if _bo_dau(x.get("noi_dung", "")) != _bo_dau(noi_dung)]
    m.append({"noi_dung": noi_dung, "chu_de": chu_de, "luc": time.strftime("%Y-%m-%d %H:%M")})
    _mem_save(m)
    return {"ok": True, "so_dieu_da_nho": len(m)}


@mcp.tool()
def nho_lai(tu_khoa: str = "") -> dict:
    """NHO LAI nhung dieu da ghi nho truoc day. Goi khi bat dau tro chuyen, khi chu nha hoi 'em con nho...',
    hoac khi can biet ve chu nha. tu_khoa de trong = lay cac dieu moi nhat."""
    m = _mem_load()
    if tu_khoa.strip():
        k = _bo_dau(tu_khoa).split()
        m = [x for x in m if any(w in _bo_dau(x["noi_dung"] + " " + x.get("chu_de", "")) for w in k)]
    return {"ok": True, "tri_nho": m[-25:], "tong": len(_mem_load())}


@mcp.tool()
def quen(noi_dung: str) -> dict:
    """Xoa mot dieu da ghi nho (khi chu nha bao 'quen di', hoac thong tin da sai/cu)."""
    m = _mem_load()
    k = _bo_dau(noi_dung)
    moi = [x for x in m if k not in _bo_dau(x["noi_dung"])]
    _mem_save(moi)
    return {"ok": True, "da_xoa": len(m) - len(moi)}


if __name__ == "__main__":
    try:
        base.stop()
        log.info("R3 MCP server san sang (ket noi=%s)", base.mode)
        mcp.run(transport="stdio")
    finally:
        try:
            motion.stop_now()
        except Exception:
            pass
