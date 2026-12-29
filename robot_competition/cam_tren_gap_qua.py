"""
CAM TRÊN (CAM #1, gắn trên tay kẹp): AI nhận đúng quả, đo khoảng cách, đưa tay chậm tới đúng chỗ rồi gắp.

Cách chạy (đặt file này trong d:\\Thi robot 1\\robot_competition):
    py cam_tren_gap_qua.py
PHẢI TẮT dashboard trước: mỗi camera chỉ gửi hình cho một chương trình, và dashboard cũng tranh lệnh với tay.
Không cần nạp lại ESP32: file này dùng đúng firmware s3_master_drive.ino và cam_wifi_node.ino đang có.

PHÍM (bấm vào cửa sổ hình trước):
  SPACE  dừng khẩn cấp: ngắt 2 bánh và 6 servo (tay sẽ RƠI xuống vì hết lực)
  P      dừng mềm: tay đứng yên tại chỗ, vẫn giữ lực
  G      tự tìm và gắp 1 quả            H  về HOME            B  mang quả về rổ và thả
  0 1 2 3  chọn quả: tất cả / xoài / bí ngô / hồng
  W A S D  lái xe chậm (giữ phím)       X  dừng bánh
  K      dạy lại khoảng cách bằng quả thật     M  đo tiêu cự bằng mã T1-T6 (xem HƯỚNG DẪN trong khung bên phải)
  F      đèn flash    V  lưu ảnh    Q  thoát
"""
import argparse
import collections
import json
import math
import re
import socket
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import requests
from PIL import Image, ImageDraw, ImageFont

THU_MUC = Path(__file__).resolve().parent

# ============================== CHỈNH Ở ĐÂY ==============================
# --- Tốc độ lúc mở chương trình (kéo thanh trượt trong cửa sổ để đổi khi đang chạy) ---
TOC_DO_TAY = 10       # độ/giây, 2..25 (firmware chạy tối đa 25)
TOC_DO_AP_SAT = 6     # mm/giây, đoạn cuối tiến thẳng vào quả
TOC_DO_BANH = 90      # 60..200

# --- Vị trí camera so với TÂM KẸP, cm (đo bằng thước; hình đã lật 180°) ---
CAM_PHAI = -2.5       # âm = ống kính nằm bên TRÁI tâm kẹp
CAM_CAO = 3.5         # ống kính cao hơn tâm kẹp
CAM_LUI = 2.5         # ống kính lùi sau tâm kẹp
LAT_180 = True        # camera gắn úp ngược

# --- Camera và quả (phím K và M sẽ đo lại, lưu vào hieu_chuan.json) ---
TIEU_CU = 0.866       # tiêu cự chia cho bề rộng ảnh
DUONG_KINH = {"xoai": 5.5, "bi_ngo": 5.8, "hong": 4.2}   # cm

# --- Nhận đúng quả ---
CONF = 0.55           # độ tin cậy tối thiểu của mỗi ảnh
SO_ANH = 6            # số ảnh dùng để chốt loại quả và khoảng cách
TY_LE_DUNG = 0.75     # ít nhất chừng này số ảnh phải cùng nói một loại quả

# --- Gắp ---
DO_XA_TOT = 16.0      # đo khi ống kính cách quả chừng này và nhìn thẳng vào giữa quả
CHUAN_BI = 6.0        # dừng trước quả chừng này rồi mới tiến thẳng chậm
SAU_THEM = 0.0        # tay dừng hụt trước quả: tăng (vd 0.8). Tay đẩy quả: giảm (vd -0.8)
CAO_THEM = 0.0        # tay kẹp thấp hơn quả: tăng. Cao hơn quả: giảm
SO_LAN_THU = 2        # gắp trượt thì thử lại, tổng số lần
KEP_MO, KEP_DONG = 105, 170

# --- Cánh tay ---
L1, L2, L3 = 10.5, 15.0, 16.0
THANG = (90, 97, 90, 95, 5)                 # góc khi tay dựng thẳng (HOME)
GIOI_HAN = [(25, 155), (35, 150), (20, 170), (15, 170), (0, 180), (105, 170)]
THAP_NHAT = -10.0                            # tâm kẹp không xuống thấp hơn vai quá mức này, cm
TAI_TOI_DA = 85.0                            # % sức servo
# Tư thế quét (CH1, CH2, CH3): tay thu lại để camera lùi xa cây, nhìn được cả vùng tay với tới
QUET_TAY = [(120, 140, 20), (120, 160, 20), (120, 125, 20), (110, 165, 20)]
QUET_CH0 = [90, 70, 50, 110, 130]
# =========================================================================

TEN = {"all": "Tất cả", "xoai": "Xoài", "bi_ngo": "Bí ngô", "hong": "Hồng"}
MAU = {"xoai": (21, 204, 250), "bi_ngo": (60, 146, 251), "hong": (94, 63, 244)}
F_HC, F_IP, F_MA = THU_MUC / "hieu_chuan.json", THU_MUC / "dia_chi_ip.json", THU_MUC / "ma_hien_tai.json"
CONG_LENH, CONG_BAO = 8888, 8889


class Dung(Exception):
    pass


class KhongDuoc(Exception):
    pass


def doc_json(p):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def ghi_json(p, moi):
    d = doc_json(p)
    d.update(moi)
    t = p.with_name(p.stem + "_tam1.json")
    try:
        t.write_text(json.dumps(d, ensure_ascii=False, indent=1), encoding="utf-8")
        t.replace(p)
    except OSError:
        pass


HC = {"tieu_cu_cam1": TIEU_CU, "duong_kinh": dict(DUONG_KINH)}


def nap_hieu_chuan():
    d = doc_json(F_HC)
    HC["tieu_cu_cam1"] = float(d.get("tieu_cu_cam1", TIEU_CU))
    HC["duong_kinh"].update(d.get("duong_kinh", {}))


# -------------------- HÌNH HỌC --------------------
# Trong mặt phẳng của tay: x = ra trước tính từ trục đế, y = cao so với trục vai. phi = góc của tay kẹp, 0 = thẳng lên, 90 = nằm ngang.
# Hệ của xe: (trước, phải, cao), không đổi khi đế xoay.
def goc_khau(p):
    a = math.radians(THANG[1] - p[1])
    b = a + math.radians(p[2] - THANG[2])
    return a, b, b + math.radians(THANG[3] - p[3])


def cac_diem(p):
    a, b, c = goc_khau(p)
    k = (L1 * math.sin(a), L1 * math.cos(a))
    w = (k[0] + L2 * math.sin(b), k[1] + L2 * math.cos(b))
    return k, w, (w[0] + L3 * math.sin(c), w[1] + L3 * math.cos(c))


def vi_tri_cam(p):
    """Ống kính ở đâu trong mặt phẳng tay: (x, y, phi)."""
    t, c = cac_diem(p)[2], goc_khau(p)[2]
    return (t[0] - CAM_LUI * math.sin(c) - CAM_CAO * math.cos(c), t[1] - CAM_LUI * math.cos(c) + CAM_CAO * math.sin(c), c)


def ra_xe(ch0, x, phai, y):
    q = math.radians(ch0)
    return np.array([x * math.sin(q) - phai * math.cos(q), x * math.cos(q) + phai * math.sin(q), y])


def vao_tay(ch0, P):
    q = math.radians(ch0)
    return P[0] * math.sin(q) + P[1] * math.cos(q), -P[0] * math.cos(q) + P[1] * math.sin(q), P[2]


def khoang_cach(ten, hop, w, h):
    """Khoảng cách ống kính tới tâm quả (cm) và cho biết quả có bị mép ảnh cắt không."""
    x1, y1, x2, y2 = hop
    ngang, doc = x1 < 3 or x2 > w - 4, y1 < 3 or y2 > h - 4
    rong, cao = max(1, x2 - x1), max(1, y2 - y1)
    px = max(rong, cao) if ngang and doc else cao if ngang else rong if doc else math.sqrt(rong * cao)
    d = HC["duong_kinh"].get(ten, 5.0)
    return math.hypot(HC["tieu_cu_cam1"] * w * d / px, d / 2), ngang or doc


def qua_o_dau(p, ten, hop, w, h):
    """Tâm quả trong hệ của xe (cm), khoảng cách, có bị cắt không."""
    z, cat = khoang_cach(ten, hop, w, h)
    f = HC["tieu_cu_cam1"] * w
    phai, len_ = ((hop[0] + hop[2]) / 2 - w / 2) / f * z, -((hop[1] + hop[3]) / 2 - h / 2) / f * z
    x, y, c = vi_tri_cam(p)
    return ra_xe(p[0], x + z * math.sin(c) - len_ * math.cos(c), CAM_PHAI + phai, y + z * math.cos(c) + len_ * math.sin(c)), z, cat


def tai_servo(p):
    """% sức của servo vai và khuỷu khi giữ tay ở tư thế này, có cầm quả."""
    a, b, c = goc_khau(p)
    k, w, _ = cac_diem(p)
    m2, m3 = 0.13, 0.25
    vai = abs(0.11 * k[0] / 2 + m2 * (k[0] + L2 / 2 * math.sin(b)) + m3 * (w[0] + L3 / 2 * math.sin(c)))
    khuyu = abs(m2 * L2 / 2 * math.sin(b) + m3 * (L2 * math.sin(b) + L3 / 2 * math.sin(c)))
    return vai / 20 * 100, khuyu / 10 * 100


def goc_tay(ch0, x, y, phi, kep):
    """Góc 6 servo để tâm kẹp tới (x, y) với tay kẹp nghiêng phi độ. None nếu không tới được."""
    c = math.radians(phi)
    xw, yw = x - L3 * math.sin(c), y - L3 * math.cos(c)
    k = (xw * xw + yw * yw - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(k) > 1:
        return None
    gap = math.acos(k)
    a = math.atan2(xw, yw) - math.atan2(L2 * math.sin(gap), L1 + L2 * math.cos(gap))
    p = [round(ch0), round(THANG[1] - math.degrees(a)), round(THANG[2] + math.degrees(gap)),
         round(THANG[3] - math.degrees(c - a - gap)), THANG[4], kep]
    if any(not lo <= v <= hi for v, (lo, hi) in zip(p, GIOI_HAN)) or cac_diem(p)[2][1] < THAP_NHAT or max(tai_servo(p)) >= TAI_TOI_DA:
        return None
    return p


def huong(P):
    return math.degrees(math.atan2(P[0], P[1])), math.hypot(P[0], P[1])


def ke_hoach_gap(P):
    """Chọn góc nghiêng của tay kẹp sao cho cả chỗ chuẩn bị lẫn chỗ gắp đều tới được, servo nhẹ nhất."""
    ch0, r = huong(P)
    tot = None
    for phi in range(50, 146, 5):
        c = math.radians(phi)
        dich = (r + SAU_THEM * math.sin(c), P[2] + CAO_THEM + SAU_THEM * math.cos(c))
        truoc = (dich[0] - CHUAN_BI * math.sin(c), dich[1] - CHUAN_BI * math.cos(c))
        pa, pb = goc_tay(ch0, *truoc, phi, KEP_MO), goc_tay(ch0, *dich, phi, KEP_MO)
        if pa and pb:
            gia = max(tai_servo(pb)) + 0.3 * abs(phi - 90)
            if tot is None or gia < tot[0]:
                tot = (gia, phi, truoc, dich, pa, pb, ch0)
    if tot is None:
        raise KhongDuoc(f"Quả ngoài tầm với (cách trục đế {r:.0f} cm, cao {P[2]:+.0f} cm so với vai)"
                        + (f": đưa xe lại gần thêm khoảng {r - 33:.0f} cm" if r > 35 else ""))
    return tot[1:]


def ke_hoach_nhin(P, hien_tai):
    """Tư thế để ống kính cách quả ~DO_XA_TOT và nhìn thẳng vào giữa quả."""
    az, r = huong(P)
    if r <= abs(CAM_PHAI) + 1:
        return None
    ch0 = az - math.degrees(math.asin(-CAM_PHAI / r))
    x = math.sqrt(r * r - CAM_PHAI ** 2)
    tot = None
    for z in (DO_XA_TOT, DO_XA_TOT + 3, DO_XA_TOT - 2, DO_XA_TOT - 4, DO_XA_TOT - 5):
        for phi in range(40, 146, 5):
            c = math.radians(phi)
            p = goc_tay(ch0, x - (z - CAM_LUI) * math.sin(c) + CAM_CAO * math.cos(c), P[2] - (z - CAM_LUI) * math.cos(c) - CAM_CAO * math.sin(c), phi, KEP_MO)
            if p:
                gia = sum(abs(p[i] - hien_tai[i]) for i in range(4)) + 5 * abs(z - DO_XA_TOT)
                if tot is None or gia < tot[0]:
                    tot = (gia, p)
    return tot and tot[1]


# -------------------- KẾT NỐI ROBOT --------------------
class Robot:
    """Nói chuyện với ESP32-S3 (UDP 8888). Khi tay đang quay, firmware coi chữ STOP là DỪNG KHẨN CẤP, nên ở đây không bao giờ gửi STOP."""

    def __init__(self, ip="", nhat_ky=print):
        self.ip, self.cong, self.nhat_ky = ip, CONG_LENH, nhat_ky
        self.tin = threading.Condition()
        self.goc, self.so_goc, self.xong, self.ngat, self.thay = list(THANG) + [KEP_MO], 0, set(), False, 0.0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))
        self.sock.settimeout(0.3)
        self.song = True
        threading.Thread(target=self._nghe, daemon=True).start()

    def gui(self, lenh):
        if self.ip:
            try:
                self.sock.sendto(lenh.encode(), (self.ip, self.cong))
            except OSError:
                pass

    def _nghe(self):
        while self.song:
            try:
                s = self.sock.recvfrom(512)[0].decode("utf-8", "ignore").strip()
            except OSError:
                continue
            with self.tin:
                self.thay = time.time()
                if s.startswith("SLAVE:"):
                    s = s[6:]
                    m = re.match(r"POSE:(\d+),(\d+),(\d+),(\d+),(\d+),(\d+)", s)
                    if m:
                        self.goc = [int(v) for v in m.groups()]
                        self.so_goc += 1
                    elif s.startswith("DONE:"):
                        self.xong.add(s[5:])
                        if s in ("DONE:HOME", "DONE:DROP"):
                            self.goc = list(THANG) + [KEP_MO]
                    elif s == "ESTOP_OK" or s.startswith("SLAVE_READY"):
                        self.ngat = True
                    if "PCA=ERR" in s:
                        self.nhat_ky("Mạch servo PCA9685 không trả lời: kiểm tra dây SDA IO8, SCL IO9")
                self.tin.notify_all()

    def dung_khan(self):
        def ban():
            for _ in range(3):
                self.gui("ESTOP")
                time.sleep(0.03)
            if self.ip:
                try:
                    requests.get(f"http://{self.ip}/cmd", params={"c": "ESTOP"}, timeout=0.7)
                except requests.RequestException:
                    pass
        threading.Thread(target=ban, daemon=True).start()

    def lai(self, trai, phai):
        self.gui(f"DRIVE:{trai},{phai}")


# -------------------- AI --------------------
class MatAI:
    """Lấy hình CAM #1 và chạy YOLO ở luồng riêng. Mỗi kết quả kèm giờ nhận ảnh."""

    def __init__(self, ip, model, imgsz, nhat_ky):
        self.ip, self.model, self.imgsz, self.nhat_ky = ip, model, imgsz, nhat_ky
        self.khoa = threading.Condition()
        self.anh, self.t_anh, self.so = None, 0.0, 0
        self.kq = collections.deque(maxlen=40)          # (giờ ảnh, [(tên, conf, hộp)], rộng, cao)
        self.fps, self.conf, self.song = 0.0, CONF, True

    def chay(self):
        threading.Thread(target=self._lay_anh, daemon=True).start()
        threading.Thread(target=self._nhan_dien, daemon=True).start()

    def _lay_anh(self):
        s = requests.Session()
        while self.song:
            if not self.ip:
                time.sleep(0.2)
                continue
            try:
                with s.get(f"http://{self.ip}:81/stream", stream=True, timeout=(1.5, 3)) as r:
                    b = b""
                    for khuc in r.iter_content(8192):
                        if not self.song:
                            return
                        b += khuc
                        while True:
                            i = b.find(b"\xff\xd8")
                            j = b.find(b"\xff\xd9", i + 2) if i >= 0 else -1
                            if j < 0:
                                break
                            self.nhan(cv2.imdecode(np.frombuffer(b[i:j + 2], np.uint8), 1))
                            b = b[j + 2:]
                        if len(b) > 300000:
                            b = b""
            except requests.RequestException:
                time.sleep(0.4)

    def nhan(self, a):
        if a is None:
            return
        if LAT_180:
            a = cv2.rotate(a, cv2.ROTATE_180)
        t = time.time()
        with self.khoa:
            if self.t_anh:
                self.fps += 0.1 * (1 / max(0.01, t - self.t_anh) - self.fps)
            self.anh, self.t_anh, self.so = a, t, self.so + 1
            self.khoa.notify_all()

    def _nhan_dien(self):
        cu = 0
        while self.song:
            with self.khoa:
                self.khoa.wait_for(lambda: self.so != cu or not self.song, 0.5)
                if self.so == cu:
                    continue
                a, t, cu = self.anh, self.t_anh, self.so
            if self.model is None:
                continue
            h, w = a.shape[:2]
            r = self.model.predict(a, imgsz=self.imgsz, conf=0.25, verbose=False)[0]
            ds = [(r.names[int(k)], float(c), tuple(map(float, b))) for k, c, b in zip(r.boxes.cls.tolist(), r.boxes.conf.tolist(), r.boxes.xyxy.tolist())]
            with self.khoa:
                self.kq.append((t, ds, w, h))
                self.khoa.notify_all()

    def moi_nhat(self):
        with self.khoa:
            k = self.kq[-1] if self.kq else None
        return k if k and time.time() - k[0] < 1.5 else None


# -------------------- TỰ TÌM VÀ GẮP --------------------
class GapQua:
    def __init__(self, robot, mat, nhat_ky):
        self.rb, self.mat, self.log = robot, mat, nhat_ky
        self.v_tay, self.v_sat = TOC_DO_TAY, TOC_DO_AP_SAT
        self.chon, self.buoc, self.P, self.ten = "all", "", None, ""
        self.bo = []                                                     # quả đã thử mà không gắp được
        self.ngung, self.luong = threading.Event(), None
        self.dem = {"xoai": 0, "bi_ngo": 0, "hong": 0}

    def ban(self):
        return self.luong is not None and self.luong.is_alive()

    def bat_dau(self, viec, *a):
        if self.ban():
            return self.log("Tay đang bận, bấm P để dừng trước")
        if not self.rb.ip:
            return self.log("Chưa thấy ESP32-S3: kiểm tra WiFi")
        self.ngung.clear()
        self.rb.ngat = False
        self.luong = threading.Thread(target=self._boc, args=(viec, a), daemon=True)
        self.luong.start()

    def _boc(self, viec, a):
        try:
            self.rb.lai(0, 0)
            viec(*a)
        except Dung as e:
            self.log(str(e) or "Đã dừng, tay giữ nguyên chỗ. Bấm H để về HOME")
        except KhongDuoc as e:
            self.log(str(e))
        except Exception as e:                                         # lỗi lạ: tay đứng yên, chương trình không tắt
            self.log(f"Lỗi: {type(e).__name__}: {e}")
        finally:
            self.buoc = ""

    def _xem(self):
        if self.rb.ngat:
            raise Dung("Servo đã bị ngắt. Đỡ tay, kiểm tra rồi bấm H")
        if self.ngung.is_set():
            raise Dung()

    def ngu(self, s):
        t = time.time() + s
        while time.time() < t:
            self._xem()
            time.sleep(0.03)

    def _cho(self, dk, han):
        t = time.time() + han
        with self.rb.tin:
            while not dk():
                if self.rb.ngat or self.ngung.is_set():
                    break
                if time.time() > t:
                    return False
                self.rb.tin.wait(0.05)
        self._xem()
        return True

    def khop(self, ch, goc):
        """Quay một khớp, chờ mạch báo đã tới. Mất gói tin thì gửi lại."""
        goc = int(round(goc))
        for lan in range(4):
            self._xem()
            so, cu = self.rb.so_goc, self.rb.goc[ch]
            self.rb.gui(f"ARM:J{ch} {goc}")
            han = abs(goc - cu) / (90 if ch == 5 else 25) + (2.0 if lan else 1.4) + (8 if not self.rb.so_goc else 0)
            if self._cho(lambda: self.rb.so_goc > so and abs(self.rb.goc[ch] - goc) <= 1, han):
                return
        raise Dung(f"Mạch không xác nhận khớp CH{ch}: kiểm tra WiFi và nguồn servo")

    def lenh(self, ten, han):
        """HOME hoặc DROP. Tin WiFi có thể mất, nên cứ 2,5 giây hỏi góc một lần: mạch chỉ trả lời khi tay đã rảnh."""
        ve_nha, het = list(THANG) + [KEP_MO], time.time() + han
        self.rb.xong.discard(ten)
        self.rb.gui(f"ARM:{ten}")
        while time.time() < het:
            so = self.rb.so_goc
            if self._cho(lambda: ten in self.rb.xong or self.rb.so_goc > so, 2.5):
                if ten in self.rb.xong or all(abs(x - y) <= 1 for x, y in zip(self.rb.goc, ve_nha)):
                    return
                self.rb.gui(f"ARM:{ten}")                                # tay rảnh mà chưa về: lệnh trước bị mất
                self.ngu(0.3)
            else:
                self.rb.gui("ARM:?")
        raise Dung(f"Không thấy mạch báo xong {ten}: kiểm tra WiFi, xem tay có bị kẹt không")

    def di(self, dich, nhanh=None):
        """Các khớp cùng nhích từng chút tới tư thế đích, tốc độ theo thanh trượt."""
        dau = list(self.rb.goc)
        lech = max(abs(dich[i] - dau[i]) for i in range(5))
        ti = 0.0
        while ti < 1 and lech:
            # Mỗi lệnh của firmware mất ít nhất 0,5 giây, nên góc mỗi lần nhích quyết định tốc độ
            ti = min(1.0, ti + max(1.0, 0.55 * (nhanh or self.v_tay)) / lech)
            for i in range(5):
                g = round(dau[i] + (dich[i] - dau[i]) * ti)
                if g != self.rb.goc[i]:
                    self.khop(i, g)

    def tien_thang(self, ch0, tu, den, phi, kep, v=None):
        """Đưa tâm kẹp đi theo đường thẳng, tay kẹp giữ nguyên độ nghiêng."""
        dai, s = math.dist(tu, den), 0.0
        while s < dai:
            s = min(dai, s + max(0.4, min(3.0, (v or self.v_sat) * 0.16)))
            k = s / dai
            p = goc_tay(ch0, tu[0] + (den[0] - tu[0]) * k, tu[1] + (den[1] - tu[1]) * k, phi, kep)
            if p is None:
                raise KhongDuoc("Đường tiến vào quả bị vướng giới hạn khớp")
            for i in range(4):
                if p[i] != self.rb.goc[i]:
                    self.khop(i, p[i])

    def _hop_le(self, d):
        return d[1] >= self.mat.conf and (self.chon == "all" or d[0] == self.chon)

    def do(self, n=SO_ANH, han=5.0, gan=None, ban_kinh=9.0):
        """Chỉ dùng ảnh chụp SAU khi tay đứng yên. Chốt loại quả bằng bỏ phiếu, vị trí bằng trung vị.
        gan: chỉ nhận quả nằm gần điểm này. Trả về (tên, vị trí, khoảng cách, có bị cắt, tâm ảnh) hoặc None."""
        t0 = time.time() + 0.45                                      # ảnh qua WiFi đến trễ
        p, xem, ds, xong = list(self.rb.goc), 0, [], t0
        while xem < n and time.time() < t0 + han:
            self._xem()
            with self.mat.khoa:
                self.mat.khoa.wait(0.1)
                moi = [k for k in self.mat.kq if k[0] > xong]
            for t, dets, w, h in moi[:n - xem]:
                xong, xem = t, xem + 1
                ung = []
                for d in dets:
                    if d[1] < self.mat.conf:
                        continue
                    Q, z, cat = qua_o_dau(p, d[0], d[2], w, h)
                    if gan is not None:
                        if np.linalg.norm(Q - gan) < ban_kinh:
                            ung.append((np.linalg.norm(Q - gan), d, Q, z, cat, w, h))
                    elif self._hop_le(d) and all(np.linalg.norm(Q - b) > 7 for b in self.bo):
                        # ưu tiên quả thấy trọn, gần ống kính
                        ung.append((z + (15 if cat else 0), d, Q, z, cat, w, h))
                if ung:
                    _, d, Q, z, cat, w, h = min(ung, key=lambda u: u[0])
                    if gan is None:
                        gan = Q                                          # khóa vào một quả, không nhảy sang quả khác
                    ds.append((d[0], Q, z, cat, ((d[2][0] + d[2][2]) / 2 / w - 0.5, ((d[2][1] + d[2][3]) / 2 - h / 2) / w)))
        if not xem:
            raise Dung("Không nhận được ảnh từ CAM #1 (hoặc AI chưa chạy)")
        if len(ds) < max(2, 0.6 * xem):
            return None
        ten, phieu = collections.Counter(d[0] for d in ds).most_common(1)[0]
        dung = [d for d in ds if d[0] == ten]
        if phieu < TY_LE_DUNG * len(ds):
            self.log(f"Chưa chắc loại quả ({phieu}/{len(ds)} ảnh nói {TEN.get(ten, ten)}), bỏ qua")
            return None
        if self.chon != "all" and ten != self.chon:
            return None
        return (ten, np.median([d[1] for d in dung], axis=0), float(np.median([d[2] for d in dung])),
                sum(d[3] for d in dung) * 2 > len(dung), np.median([d[4] for d in dung], axis=0))

    def tim(self):
        for hang, tay in enumerate(QUET_TAY):
            for c0 in QUET_CH0 if hang % 2 == 0 else QUET_CH0[::-1]:
                self.buoc = f"Tìm quả: tầng {hang + 1}/{len(QUET_TAY)}, đế {c0}°"
                self.di([c0, *tay, THANG[4]], nhanh=2 * self.v_tay)
                k = self.do(n=2, han=4)
                if k:
                    return k
        raise KhongDuoc("Quét hết các hướng mà không thấy quả cần hái. Quả gần trục đế dưới 25 cm thì camera không thấy: lùi xe ra một chút")

    def dua_vao_giua(self, k):
        """Xoay đế và cổ tay cho quả vào giữa hình, để đo không bị cắt mép."""
        for _ in range(4):
            u, v = k[4]
            if abs(u) < 0.12 and abs(v) < 0.10 and not k[3]:
                break
            self.buoc, p = "Đưa quả vào giữa hình", list(self.rb.goc)
            f = HC["tieu_cu_cam1"]
            p[0] = min(155, max(25, p[0] - 0.7 * math.degrees(math.atan(u / f))))
            p[3] = min(120, max(20, p[3] - 0.8 * math.degrees(math.atan(v / f))))
            truoc, p = k, [round(g) for g in p]
            if p == self.rb.goc:                                         # hết tầm xoay
                break
            self.di(p)
            k = self.do(n=3, gan=k[1], ban_kinh=14) or self.do(n=3)
            if k is None:
                raise KhongDuoc(f"Mất dấu quả {TEN.get(truoc[0], '')} khi đang ngắm")
        return k

    def gap_mot_qua(self):
        self.buoc = "Về HOME"
        self.log("Tay về HOME rồi quét tìm quả")
        self.lenh("HOME", 25)
        self.bo = []
        while True:
            try:
                k = self.tim()
            except KhongDuoc as e:
                raise KhongDuoc(str(e) + (f" (đã bỏ qua {len(self.bo)} quả ngoài tầm)" if self.bo else ""))
            try:
                return self.gap(self.dua_vao_giua(k))
            except KhongDuoc as e:                                       # quả này không được thì tìm quả khác
                self.log(str(e))
                self.bo += [k[1]] + ([self.P] if self.P is not None else [])
                self.P = None
                if len(self.bo) > 8:
                    raise KhongDuoc("Đã thử nhiều quả mà không gắp được: chỉnh lại vị trí xe")

    def gap(self, k):
        for lan in range(SO_LAN_THU):
            for _ in range(2):                                           # nhìn lại từ chỗ đo tốt nhất
                self.buoc, p = "Tới chỗ đo khoảng cách", ke_hoach_nhin(k[1], self.rb.goc)
                if p is None:
                    break
                self.di(p)
                k2 = self.do(gan=k[1], ban_kinh=12)
                if k2 is None:
                    raise KhongDuoc("Tới chỗ đo thì không còn thấy quả")
                lech = np.linalg.norm(k2[1] - k[1])
                k = k2
                if lech < 1.5 and not k[3]:
                    break
            if k[3]:
                raise KhongDuoc("Không có tư thế nào thấy trọn quả để đo: đưa xe lùi hoặc tiến vài cm")
            ten, P, z = k[:3]
            self.P, self.ten = P, ten
            phi, truoc, dich, pa, _, ch0 = ke_hoach_gap(P)
            self.log(f"{TEN.get(ten, ten)}: cách camera {z:.1f} cm; trước {P[0]:.1f}, phải {P[1]:+.1f}, cao {P[2]:+.1f} cm so với vai")
            self.buoc = "Tới trước quả"
            self.di(pa)
            self.khop(5, KEP_MO)
            self.buoc = "Tiến chậm vào quả"
            self.tien_thang(ch0, truoc, dich, phi, KEP_MO)
            self.ngu(0.2)
            self.buoc = "Kẹp"
            self.khop(5, KEP_DONG)
            self.buoc = "Kéo quả ra"
            self.tien_thang(ch0, dich, truoc, phi, KEP_DONG, v=14)
            # Kiểm tra: chỗ cũ còn quả không?
            nhin = ke_hoach_nhin(P, self.rb.goc)
            con = None
            if nhin:
                self.buoc = "Kiểm tra đã gắp được chưa"
                self.di(nhin, nhanh=2 * self.v_tay)
                con = self.do(n=4, gan=P, ban_kinh=5)
            if con is None:
                self.buoc = "Thả vào rổ"
                self.lenh("DROP", 40)
                self.dem[ten] = self.dem.get(ten, 0) + 1
                self.log(f"Xong: đã thả {TEN.get(ten, ten)} vào rổ")
                return
            d = con[1] - P
            self.log(f"Gắp trượt lần {lan + 1}: quả vẫn còn (lệch {np.linalg.norm(d):.1f} cm so với lần đo trước)")
            self.khop(5, KEP_MO)
            k = con
        raise KhongDuoc(f"Đã thử {SO_LAN_THU} lần chưa được. Xem tay dừng hụt hay đẩy quả rồi chỉnh SAU_THEM, CAO_THEM; hoặc bấm K để dạy lại khoảng cách")

    def ve_home(self):
        self.buoc = "Về HOME"
        self.lenh("HOME", 25)
        self.log("Tay đã ở HOME")

    def tha(self):
        self.buoc = "Thả vào rổ"
        self.lenh("DROP", 40)
        self.log("Đã thả vào rổ")

    # ---- dạy lại khoảng cách ----
    def day_qua(self, that):
        self.buoc, t0, ds, xong = f"Dạy khoảng cách {that} cm", time.time(), [], time.time()
        while len(ds) < 12 and time.time() < t0 + 10:
            self._xem()
            time.sleep(0.05)
            with self.mat.khoa:
                moi = [k for k in self.mat.kq if k[0] > xong]
            for t, dets, w, h in moi:
                xong = t
                dets = [d for d in dets if d[1] >= self.mat.conf and (self.chon == "all" or d[0] == self.chon)]
                if dets:
                    d = max(dets, key=lambda d: d[1])
                    z, cat = khoang_cach(d[0], d[2], w, h)
                    if not cat:
                        ds.append((d[0], z))
        if len(ds) < 6:
            raise KhongDuoc("Chưa thấy rõ quả: đặt trọn quả giữa hình rồi bấm K lại")
        ten = collections.Counter(d[0] for d in ds).most_common(1)[0][0]
        z = float(np.median([d[1] for d in ds if d[0] == ten]))
        mau = doc_json(F_HC).get("mau", {})
        mau.setdefault(ten, []).append([that, round(HC["duong_kinh"][ten] * that / z, 3)])
        mau[ten] = mau[ten][-6:]
        moi = float(np.median([m[1] for m in mau[ten]]))
        if not 1.5 < moi < 15:
            raise KhongDuoc(f"Kết quả vô lý ({moi:.1f} cm): kiểm tra lại khoảng cách trên thanh trượt")
        HC["duong_kinh"][ten] = round(moi, 3)
        ghi_json(F_HC, {"duong_kinh": HC["duong_kinh"], "mau": mau})
        self.log(f"Đã dạy {TEN[ten]}: máy đo {z:.1f}, thật {that} cm. Cỡ quả dùng để tính = {moi:.2f} cm ({len(mau[ten])} mẫu)")

    def do_tieu_cu(self, that):
        self.buoc, ds, t0 = f"Đo tiêu cự ở {that} cm", [], time.time()
        det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100))
        so = 0
        while len(ds) < 12 and time.time() < t0 + 8:
            self._xem()
            time.sleep(0.04)
            with self.mat.khoa:
                a, moi = self.mat.anh, self.mat.so
            if a is None or moi == so:
                continue
            so = moi
            goc, ids, _ = det.detectMarkers(cv2.cvtColor(a, cv2.COLOR_BGR2GRAY))
            for g, i in zip(goc, [] if ids is None else np.asarray(ids).reshape(-1)):
                if 1 <= i <= 6:
                    g = np.asarray(g).reshape(4, 2)
                    ds.append(np.mean([np.linalg.norm(g[j] - g[j - 1]) for j in range(4)]) * that / 7.5 / a.shape[1])
        if len(ds) < 5:
            raise KhongDuoc("Không thấy mã T1-T6 trong hình CAM #1")
        f = float(np.median(ds))
        if not 0.5 < f < 1.6:
            raise KhongDuoc(f"Tiêu cự {f:.2f} vô lý: kiểm tra khoảng cách trên thanh trượt")
        HC["tieu_cu_cam1"] = round(f, 4)
        ghi_json(F_HC, {"tieu_cu_cam1": HC["tieu_cu_cam1"]})
        self.log(f"Tiêu cự CAM #1 = {f:.3f} (đã lưu). Giờ dạy lại từng loại quả bằng phím K")


# -------------------- MÀN HÌNH --------------------
def _phong(c):
    for f in ("C:/Windows/Fonts/segoeui.ttf", "C:/Windows/Fonts/arial.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(f, c)
        except OSError:
            pass
    return ImageFont.load_default()


PHONG = {c: _phong(c) for c in (14, 16, 20)}


def viet(img, ds):
    """ds: [(chữ, x, y, cỡ, màu BGR)]"""
    a = Image.fromarray(img[:, :, ::-1])
    d = ImageDraw.Draw(a)
    for s, x, y, c, m in ds:
        d.text((x, y), s, font=PHONG[c], fill=m[::-1])
    img[:] = np.asarray(a)[:, :, ::-1]


TRANG, XAM, XANH, DO, CAM_ = (240, 240, 240), (165, 160, 150), (120, 230, 90), (80, 80, 245), (40, 160, 255)


def ve_tay(img, x0, y0, w, h, p, P):
    """Tay nhìn từ bên cạnh: thấy camera ở đâu, nhìn về đâu, quả ở đâu."""
    img = img[y0:y0 + h, x0:x0 + w]                                      # vẽ trong khung, không tràn ra ngoài
    img[:] = (45, 38, 32)
    s, ox, oy = h / 60.0, int(w * 0.3), int(h * 0.76)
    q = lambda x, y: (int(ox + x * s), int(oy - y * s))
    cv2.ellipse(img, q(0, 0), (int((L1 + L2 + L3) * s),) * 2, 0, -90, 20, (80, 72, 62), 1)
    k, c, t = cac_diem(p)
    for a, b in (((0, -6), (0, 0)), ((0, 0), k), (k, c), (c, t)):
        cv2.line(img, q(*a), q(*b), (200, 190, 180), 5, cv2.LINE_AA)
    for a in ((0, 0), k, c):
        cv2.circle(img, q(*a), 5, (90, 90, 230), -1, cv2.LINE_AA)
    cx, cy, f = vi_tri_cam(p)
    for g in (-23, 23):
        cv2.line(img, q(cx, cy), q(cx + 20 * math.sin(f + math.radians(g)), cy + 20 * math.cos(f + math.radians(g))), CAM_, 1, cv2.LINE_AA)
    cv2.circle(img, q(cx, cy), 6, CAM_, -1, cv2.LINE_AA)
    cv2.circle(img, q(*t), 5, XANH, 2, cv2.LINE_AA)
    if P is not None:
        x, _, y = vao_tay(p[0], P)
        cv2.circle(img, q(x, y), int(2.6 * s), (60, 60, 235), 2, cv2.LINE_AA)


def ve(g, mat, robot, nhat_ky, that, xe):
    H, W = 480, 640
    man = np.full((H + 40, W + 430, 3), (30, 25, 20), np.uint8)
    chu, p, k = [], list(robot.goc), mat.moi_nhat()
    con_hinh = mat.anh is not None and time.time() - mat.t_anh < 2
    if con_hinh:
        a = mat.anh
        h, w = a.shape[:2]
        v = cv2.resize(a, (W, H))
        if k:
            for ten, c, (x1, y1, x2, y2) in k[1]:
                if c < mat.conf:
                    continue
                Q, z, cat = qua_o_dau(p, ten, (x1, y1, x2, y2), w, h)
                chon = g.chon in ("all", ten)
                a1, b1 = (int(x1 * W / w), int(y1 * H / h)), (int(x2 * W / w), int(y2 * H / h))
                cv2.rectangle(v, a1, b1, MAU.get(ten, TRANG) if chon else (120, 120, 120), 3 if chon else 1)
                chu.append((f"{TEN.get(ten, ten)} {c * 100:.0f}%  {z:.0f} cm" + (" (bị cắt)" if cat else ""), a1[0] + 3, max(2, a1[1] - 24), 16, TRANG))
        # Dấu + xanh: chỗ tâm kẹp sẽ tới nếu quả cách ống kính 16 cm
        f = HC["tieu_cu_cam1"] * W
        gx, gy = int(W / 2 - CAM_PHAI * f / DO_XA_TOT), int(H / 2 + CAM_CAO * f / DO_XA_TOT)
        cv2.drawMarker(v, (gx, gy), XANH, cv2.MARKER_CROSS, 26, 2)
        man[:H, :W] = v
    else:
        chu.append(("Đang chờ hình CAM #1...", 180, 220, 20, XAM))
    ve_tay(man, W + 10, 10, 410, 215, p, g.P)
    x, y, f = vi_tri_cam(p)
    C = ra_xe(p[0], x, CAM_PHAI, y)
    T = ra_xe(p[0], cac_diem(p)[2][0], 0, cac_diem(p)[2][1])
    ngang = 90 - math.degrees(f)
    vai, khuyu = tai_servo(p)
    X = W + 14
    chu += [
        ("● camera", X + 6, 14, 14, CAM_), ("○ tâm kẹp", X + 90, 14, 14, XANH), ("○ quả", X + 190, 14, 14, (90, 90, 250)),
        (f"Camera: trước {C[0]:.1f}  phải {C[1]:+.1f}  cao {C[2]:+.1f} cm", X, 232, 16, CAM_),
        (f"nhìn {'lên' if ngang >= 0 else 'xuống'} {abs(ngang):.0f}°, đế CH0 {p[0]}°", X, 252, 16, CAM_),
        (f"Tâm kẹp: trước {T[0]:.1f}  phải {T[1]:+.1f}  cao {T[2]:+.1f} cm", X, 274, 16, XANH),
        (f"Góc {p}  tải vai {vai:.0f}%  khuỷu {khuyu:.0f}%", X, 296, 14, XAM),
        (f"Tốc độ tay {g.v_tay}°/s · áp sát {g.v_sat} mm/s · bánh {xe}", X, 316, 16, TRANG),
        (f"Quả cần hái: {TEN[g.chon]}   Đã hái: " + " ".join(f"{TEN[t]} {n}" for t, n in g.dem.items()), X, 338, 14, TRANG),
        (f"S3 {robot.ip or 'chưa thấy'} · CAM1 {mat.ip or 'chưa thấy'} {mat.fps if con_hinh else 0:.0f} hình/s", X, 358, 14, XAM),
        (g.buoc or "Đang chờ. G = tự gắp, SPACE = dừng khẩn cấp", 10, H + 7, 20, XANH if g.buoc else TRANG)]
    m = doc_json(F_MA)
    if time.time() - m.get("gio", 0) < 3:
        chu.append((f"Mã cam dưới: {m.get('ten', '')}", W + 260, H + 9, 16, XANH))
    for i, s in enumerate(list(nhat_ky)[-5:]):
        chu.append((s if len(s) < 62 else s[:60] + "…", X, 384 + 19 * i, 14, TRANG if i == min(5, len(nhat_ky)) - 1 else XAM))
    viet(man, chu)
    return man


def nghe_ip(robot, mat, nhat_ky, song):
    """Các mạch tự báo địa chỉ mỗi 2 giây. Ghi ra file để chương trình cam dưới dùng chung."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.settimeout(0.5)
    try:
        s.bind(("", CONG_BAO))
    except OSError:
        nhat_ky("Cổng 8889 đang bận: dashboard còn mở? Hãy tắt dashboard")
        s = None
    luu = {}
    while song.is_set():
        try:
            if s is None:
                raise socket.timeout
            b = s.recvfrom(256)[0].decode("utf-8", "ignore").strip().split(":")
            if b[0] in ("MASTER", "CAM1", "CAM2") and len(b) > 1 and luu.get(b[0]) != b[1]:
                luu[b[0]] = b[1]
                ghi_json(F_IP, {b[0]: b[1]})
                nhat_ky(f"Thấy {b[0]}: {b[1]}")
        except (socket.timeout, OSError):
            time.sleep(0.2 if s is None else 0)
        chung = {**doc_json(F_IP), **luu}
        if not robot.co_dinh:
            robot.ip = chung.get("MASTER", robot.ip)
        if not mat.co_dinh:
            mat.ip = chung.get("CAM1", mat.ip)


CUA_SO = "CAM TREN - gap qua"


def main():
    mac_dinh = THU_MUC.parent / "vision_ai" / "runs" / "detect" / "fruit_3class" / "weights" / "best.pt"
    ap = argparse.ArgumentParser()
    ap.add_argument("--master", default="", help="IP ESP32-S3 (bình thường tự tìm)")
    ap.add_argument("--cam1", default="", help="IP CAM #1 (bình thường tự tìm)")
    ap.add_argument("--model", default=str(mac_dinh))
    ap.add_argument("--imgsz", type=int, default=512, help="512 đúng cỡ lúc train; máy yếu thì 416 hoặc 320")
    a = ap.parse_args()
    nap_hieu_chuan()
    ds_log = collections.deque(maxlen=200)

    def log(s):
        ds_log.append(time.strftime("%H:%M:%S ") + s)
        print(ds_log[-1])

    model = None
    if Path(a.model).exists():
        from ultralytics import YOLO
        model = YOLO(a.model)
        thieu = set(DUONG_KINH) - set(model.names.values())
        log(f"Đã nạp AI: {Path(a.model).name}" + (f". CẢNH BÁO: model không có lớp {thieu}" if thieu else ""))
    else:
        log(f"KHÔNG THẤY file AI: {a.model}. Thêm --model đường_dẫn\\best.pt")
    robot, mat = Robot(a.master, log), MatAI(a.cam1, model, a.imgsz, log)
    robot.co_dinh, mat.co_dinh = bool(a.master), bool(a.cam1)
    g = GapQua(robot, mat, log)
    song = threading.Event()
    song.set()
    threading.Thread(target=nghe_ip, args=(robot, mat, log, song), daemon=True).start()
    mat.chay()

    cv2.namedWindow(CUA_SO, cv2.WINDOW_AUTOSIZE)
    for ten, dau, tran in (("Tay do/s", TOC_DO_TAY, 25), ("Ap sat mm/s", TOC_DO_AP_SAT, 20), ("Banh xe", TOC_DO_BANH, 200),
                           ("Tin cay %", int(CONF * 100), 95), ("K,M: cach cm", 20, 60)):
        cv2.createTrackbar(ten, CUA_SO, dau, tran, lambda v: None)
    lai, t_phim, t_gui, flash = (0, 0), 0.0, 0.0, False
    huong_lai = {"w": (1, 1), "s": (-1, -1), "a": (-1, 1), "d": (1, -1)}
    try:
        while True:
            gt = lambda n: cv2.getTrackbarPos(n, CUA_SO)
            g.v_tay, g.v_sat, xe = max(2, gt("Tay do/s")), max(2, gt("Ap sat mm/s")), max(60, gt("Banh xe"))
            mat.conf, that = max(0.3, gt("Tin cay %") / 100), max(8, gt("K,M: cach cm"))
            cv2.imshow(CUA_SO, ve(g, mat, robot, ds_log, that, xe))
            m = cv2.waitKey(30) & 0xFF
            c = chr(m).lower() if m != 255 else ""
            now = time.time()
            if c == " ":
                robot.dung_khan()
                g.ngung.set()
                lai = (0, 0)
                log("DỪNG KHẨN CẤP: đã ngắt bánh và servo. Kiểm tra rồi bấm H")
            elif c == "p":
                g.ngung.set()
            elif c == "g":
                if model is None:
                    log("Chưa có file AI nên không tự gắp được")
                else:
                    g.P = None
                    g.bat_dau(g.gap_mot_qua)
            elif c == "h":
                g.bat_dau(g.ve_home)
            elif c == "b":
                g.bat_dau(g.tha)
            elif c and c in "0123":
                g.chon = ["all", "xoai", "bi_ngo", "hong"][int(c)]
                log(f"Quả cần hái: {TEN[g.chon]}")
            elif c == "k":
                g.bat_dau(g.day_qua, that)
            elif c == "m":
                g.bat_dau(g.do_tieu_cu, that)
            elif c in huong_lai and c:
                if g.ban():
                    log("Tay đang chạy nên xe không được chạy")
                else:
                    lai, t_phim = huong_lai[c], now
            elif c == "x":
                lai = (0, 0)
                robot.lai(0, 0)
            elif c == "f" and mat.ip:
                flash = not flash
                threading.Thread(target=lambda s=flash: _flash(mat.ip, s), daemon=True).start()
            elif c == "v" and mat.anh is not None:
                (THU_MUC / "anh_moi").mkdir(exist_ok=True)
                cv2.imencode(".jpg", mat.anh)[1].tofile(str(THU_MUC / "anh_moi" / f"{int(now * 1000)}.jpg"))
                log("Đã lưu ảnh vào thư mục anh_moi")
            elif c == "q":
                break
            if lai != (0, 0):
                if g.ban() or now - t_phim > 0.6:            # thả phím là dừng
                    lai = (0, 0)
                    robot.lai(0, 0)
                elif now - t_gui > 0.12:
                    t_gui = now
                    robot.lai(lai[0] * xe, lai[1] * xe)
            if cv2.getWindowProperty(CUA_SO, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        g.ngung.set()
        robot.lai(0, 0)
        song.clear()
        mat.song = robot.song = False
        time.sleep(0.2)
        cv2.destroyAllWindows()


def _flash(ip, bat):
    try:
        requests.get(f"http://{ip}/flash", params={"state": int(bat)}, timeout=1)
    except requests.RequestException:
        pass


if __name__ == "__main__":
    main()
