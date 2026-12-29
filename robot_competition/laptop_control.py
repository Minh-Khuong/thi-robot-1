"""
Điều khiển tổng Robot Thu Hoạch Thông Minh (Chạy trên Laptop — KHÔNG cắm dây USB!)

Kiến trúc:
  - Laptop bật Mobile Hotspot (2.4 GHz), tên/mật khẩu khớp 3 file .ino
  - Tự động phát hiện IP qua UDP beacon (port 8889):
      MASTER:<ip>:<port>   -> ESP32-S3 #1 (2 bánh BTS7960 + cầu nối UART sang S3 #2)
      CAM1:<ip>            -> ESP32-CAM #1 (Soi trái cây YOLOv8)
      CAM2:<ip>            -> ESP32-CAM #2 (Đọc mã ArUco DICT_4X4_100: T1-T6)
  - Có thể truyền IP tay nếu muốn:
      py laptop_control.py --master 192.168.137.10 --cam1 192.168.137.11 --cam2 192.168.137.12

Phím tắt điều khiển (click vào cửa sổ OpenCV để bấm):
  W / S / A / D  : Lái 2 bánh tiến / lùi / rẽ trái / rẽ phải
  X              : Dừng bánh xe
  SPACE          : E-STOP KHẨN CẤP (dừng bánh + ngắt sạch 6 servo!)
  U              : ARM:START (khóa chậm về Home)
  H              : ARM:HOME
  P              : ARM:AUTO  (chạy 1 chu trình gắp -> xoay 180 -> nhả -> về Home)
  K              : ARM:PICK  (chỉ vươn ra đóng kẹp)
  O              : ARM:DROP  (chỉ mang về rổ sau & nhả)
  G              : Bật/tắt chế độ SEMI-AUTO (thấy quả đúng loại + đang ở cây T1..T6 -> tự dừng xe & gắp!)
  0 / 1 / 2 / 3  : Lọc trái cây (all / xoai / bi_ngo / hong)
  F              : Bật/tắt đèn Flash CAM #1
  Q              : Thoát an toàn (tự gửi STOP dừng bánh)
"""
import argparse
import socket
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import requests
from ultralytics import YOLO


CLASS_COLORS = {
    "xoai": (21, 204, 250),
    "bi_ngo": (60, 146, 251),
    "hong": (94, 63, 244),
}

TARGET_KEYS = {
    ord("0"): "all",
    ord("1"): "xoai",
    ord("2"): "bi_ngo",
    ord("3"): "hong",
}

BEACON_PORT = 8889
DEFAULT_CMD_PORT = 8888


class SharedState:
    def __init__(self, master_ip="", cam1_ip="", cam2_ip=""):
        self.lock = threading.Lock()
        self.master_ip = master_ip
        self.master_port = DEFAULT_CMD_PORT
        self.cam1_ip = cam1_ip
        self.cam2_ip = cam2_ip
        self.last_master_seen = time.time() if master_ip else 0.0
        self.last_cam1_seen = time.time() if cam1_ip else 0.0
        self.last_cam2_seen = time.time() if cam2_ip else 0.0
        self.last_slave_msg = "NONE"
        self.running = True
        self.cam1_frame = None
        self.cam2_frame = None


def create_aruco_detector():
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_100)
    if hasattr(aruco, "DetectorParameters"):
        params = aruco.DetectorParameters()
    else:
        params = aruco.DetectorParameters_create()
    if hasattr(aruco, "ArucoDetector"):
        detector = aruco.ArucoDetector(dictionary, params)
        return lambda gray: detector.detectMarkers(gray)
    return lambda gray: aruco.detectMarkers(gray, dictionary, parameters=params)


def beacon_listener(state: SharedState):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(("", BEACON_PORT))
    except OSError as exc:
        print(f"[WARN] Khong mo duoc UDP beacon port {BEACON_PORT}: {exc}")
        return
    sock.settimeout(0.5)

    while state.running:
        try:
            data, _ = sock.recvfrom(256)
        except socket.timeout:
            continue
        except OSError:
            break

        text = data.decode("utf-8", errors="ignore").strip()
        parts = text.split(":")
        now = time.time()
        with state.lock:
            if parts[0] == "MASTER" and len(parts) >= 2:
                if state.master_ip != parts[1]:
                    print(f"[FOUND] S3 #1 MASTER -> {parts[1]}")
                state.master_ip = parts[1]
                if len(parts) >= 3 and parts[2].isdigit():
                    state.master_port = int(parts[2])
                state.last_master_seen = now
            elif parts[0] == "CAM1" and len(parts) >= 2:
                if state.cam1_ip != parts[1]:
                    print(f"[FOUND] CAM #1 (Fruit) -> {parts[1]}")
                state.cam1_ip = parts[1]
                state.last_cam1_seen = now
            elif parts[0] == "CAM2" and len(parts) >= 2:
                if state.cam2_ip != parts[1]:
                    print(f"[FOUND] CAM #2 (ArUco) -> {parts[1]}")
                state.cam2_ip = parts[1]
                state.last_cam2_seen = now
    sock.close()


def cam_worker(state: SharedState, role: str):
    session = requests.Session()
    while state.running:
        with state.lock:
            ip = state.cam1_ip if role == "CAM1" else state.cam2_ip
        if not ip:
            time.sleep(0.25)
            continue

        url = f"http://{ip}/capture?t={int(time.time() * 1000)}"
        try:
            resp = session.get(url, timeout=1.2)
            if resp.status_code == 200:
                arr = np.frombuffer(resp.content, dtype=np.uint8)
                frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                if frame is not None:
                    with state.lock:
                        if role == "CAM1":
                            state.cam1_frame = frame
                        else:
                            state.cam2_frame = frame
        except requests.RequestException:
            time.sleep(0.15)


def udp_reply_listener(sock: socket.socket, state: SharedState):
    sock.settimeout(0.3)
    while state.running:
        try:
            data, _ = sock.recvfrom(256)
        except socket.timeout:
            continue
        except OSError:
            break
        text = data.decode("utf-8", errors="ignore").strip()
        if text.startswith("SLAVE:"):
            msg = text[6:]
            with state.lock:
                state.last_slave_msg = msg
            print(f"[SLAVE] {msg}")


def send_cmd(sock: socket.socket, state: SharedState, cmd: str):
    with state.lock:
        ip = state.master_ip
        port = state.master_port
    if not ip:
        return
    try:
        sock.sendto(cmd.encode("utf-8"), (ip, port))
    except OSError:
        pass


def make_placeholder(w: int, h: int, title: str, subtitle: str):
    img = np.zeros((h, w, 3), dtype=np.uint8)
    img[:] = (22, 26, 34)
    cv2.putText(img, title, (18, h // 2 - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (120, 200, 255), 2, cv2.LINE_AA)
    cv2.putText(img, subtitle, (18, h // 2 + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (185, 195, 205), 1, cv2.LINE_AA)
    return img


def main():
    default_model = Path(__file__).resolve().parent.parent / "vision_ai" / "runs" / "detect" / "fruit_3class" / "weights" / "best.pt"

    parser = argparse.ArgumentParser(description="Điều khiển tổng Robot Thu Hoạch (Wi-Fi + YOLO + ArUco)")
    parser.add_argument("--master", default="", help="IP tĩnh S3 #1 nếu không dùng auto-discovery")
    parser.add_argument("--cam1", default="", help="IP tĩnh CAM #1 (Fruit)")
    parser.add_argument("--cam2", default="", help="IP tĩnh CAM #2 (ArUco)")
    parser.add_argument("--model", default=str(default_model), help="Đường dẫn weights YOLOv8 best.pt")
    parser.add_argument("--conf", type=float, default=0.45, help="Ngưỡng confidence YOLO")
    parser.add_argument("--imgsz", type=int, default=512, help="Kích thước ảnh suy luận YOLO (khớp V3/V4 = 512)")
    parser.add_argument("--speed", type=int, default=140, help="Tốc độ bánh lái tay (0..255)")
    parser.add_argument("--no-yolo", action="store_true", help="Tắt YOLO để test nhanh camera & lái xe")
    args = parser.parse_args()

    model = None
    if not args.no_yolo:
        model_path = Path(args.model)
        if model_path.exists():
            print(f"[INFO] Nap YOLO model: {model_path}")
            model = YOLO(str(model_path))
        else:
            print(f"[WARN] Khong tim thay {model_path} -> chay khong co YOLO!")

    detect_aruco = create_aruco_detector()
    state = SharedState(args.master, args.cam1, args.cam2)
    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock.bind(("", 0))

    threads = [
        threading.Thread(target=beacon_listener, args=(state,), daemon=True),
        threading.Thread(target=cam_worker, args=(state, "CAM1"), daemon=True),
        threading.Thread(target=cam_worker, args=(state, "CAM2"), daemon=True),
        threading.Thread(target=udp_reply_listener, args=(cmd_sock, state), daemon=True),
    ]
    for t in threads:
        t.start()

    target_filter = "all"
    semi_auto = False
    flash_on = False
    stable_hits = 0
    arm_busy = False
    arm_busy_since = 0.0
    arm_expected_done = ""
    last_drive_cmd = (0, 0)
    last_drive_sent = 0.0
    last_tree_id = None
    last_tree_seen = 0.0
    last_pick_time = 0.0
    http_session = requests.Session()

    print("[READY] Cho ket noi tu MASTER / CAM1 / CAM2 tren cung Wi-Fi Hotspot...")
    print("[KEYS] WASD=Lai | X=Dung | SPACE=ESTOP | U=START | H=HOME | P=AUTO | K=PICK | O=DROP | G=SEMI-AUTO | 0-3=Loc qua | F=Flash | Q=Thoat")

    PANEL_W, PANEL_H = 480, 360

    try:
        while True:
            with state.lock:
                f1 = state.cam1_frame.copy() if state.cam1_frame is not None else None
                f2 = state.cam2_frame.copy() if state.cam2_frame is not None else None
                m_ip, c1_ip, c2_ip = state.master_ip, state.cam1_ip, state.cam2_ip
                slave_msg = state.last_slave_msg

            now_loop = time.time()
            if arm_busy:
                if slave_msg in ("ESTOP_OK", "OFF_OK"):
                    if not (arm_expected_done == "DONE:AUTO" and slave_msg == "OFF_OK"):
                        arm_busy = False
                        arm_expected_done = ""
                elif arm_expected_done and slave_msg == arm_expected_done:
                    arm_busy = False
                    arm_expected_done = ""
                elif (now_loop - arm_busy_since) > 45.0:
                    # Timeout an toàn phòng trường hợp mất gói UDP phản hồi DONE
                    arm_busy = False
                    arm_expected_done = ""

            # --- XỬ LÝ CAM #1: YOLOv8 TRÁI CÂY ---
            best_det = None
            if f1 is not None:
                p1 = cv2.resize(f1, (PANEL_W, PANEL_H))
                if model is not None:
                    results = model.predict(f1, imgsz=args.imgsz, conf=args.conf, verbose=False)
                    h1, w1 = f1.shape[:2]
                    sx, sy = PANEL_W / float(w1), PANEL_H / float(h1)
                    dets = []
                    for r in results:
                        for box in r.boxes:
                            cls_name = r.names.get(int(box.cls[0]), str(int(box.cls[0])))
                            conf = float(box.conf[0])
                            x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                            area = (x2 - x1) * (y2 - y1)
                            dets.append((cls_name, conf, x1, y1, x2, y2, area))
                    cands = [d for d in dets if target_filter == "all" or d[0] == target_filter]
                    if cands:
                        best_det = max(cands, key=lambda d: d[6])
                    for d in dets:
                        cls_name, conf, x1, y1, x2, y2, _ = d
                        col = CLASS_COLORS.get(cls_name, (0, 230, 118))
                        is_best = (d is best_det)
                        cv2.rectangle(p1, (int(x1 * sx), int(y1 * sy)), (int(x2 * sx), int(y2 * sy)), col, 3 if is_best else 2)
                        lbl = f"{cls_name} {conf:.2f}" + (" [LOCK]" if is_best else "")
                        cv2.putText(p1, lbl, (int(x1 * sx), max(16, int(y1 * sy) - 6)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2, cv2.LINE_AA)
            else:
                p1 = make_placeholder(PANEL_W, PANEL_H, "CAM #1 (FRUIT / YOLO)", f"Waiting... ({c1_ip or 'no IP'})")

            # --- XỬ LÝ CAM #2: ArUco T1..T6 ---
            tree_ids = []
            if f2 is not None:
                p2 = cv2.resize(f2, (PANEL_W, PANEL_H))
                gray = cv2.cvtColor(p2, cv2.COLOR_BGR2GRAY)
                corners, ids, _ = detect_aruco(gray)
                if ids is not None and len(ids) > 0:
                    flat_ids = np.asarray(ids).reshape(-1)
                    try:
                        cv2.aruco.drawDetectedMarkers(p2, corners, ids)
                    except cv2.error:
                        pass
                    for idx, mid_val in enumerate(flat_ids):
                        mid = int(mid_val)
                        pts = np.asarray(corners[idx]).reshape(-1, 2).astype(int)
                        cv2.polylines(p2, [pts], True, (0, 255, 120), 2)
                        cx, cy = int(pts[:, 0].mean()), int(pts[:, 1].mean())
                        if 1 <= mid <= 6:
                            tree_ids.append(mid)
                            last_tree_id = mid
                            last_tree_seen = time.time()
                            cv2.putText(p2, f"T{mid}", (cx - 18, cy - 10),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 120), 2, cv2.LINE_AA)
                        else:
                            cv2.putText(p2, f"ID:{mid}", (cx - 18, cy - 10),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 220, 80), 2, cv2.LINE_AA)
            else:
                p2 = make_placeholder(PANEL_W, PANEL_H, "CAM #2 (ARUCO T1-T6)", f"Waiting... ({c2_ip or 'no IP'})")

            # --- CHẾ ĐỘ SEMI-AUTO: THẤY MÃ CÂY (còn tươi <=3s) + TRÁI ỔN ĐỊNH -> DỪNG & GẮP ---
            now = time.time()
            tree_fresh = (last_tree_id in (1, 2, 3, 4, 5, 6)) and ((now - last_tree_seen) <= 3.0)
            if semi_auto and not arm_busy and best_det is not None and tree_fresh:
                if now - last_pick_time > 2.5:
                    stable_hits += 1
                    if stable_hits >= 3:
                        print(f"[SEMI-AUTO] Thay T{last_tree_id} + {best_det[0]} -> STOP + ARM:AUTO")
                        send_cmd(cmd_sock, state, "STOP")
                        send_cmd(cmd_sock, state, "ARM:AUTO")
                        last_drive_cmd = (0, 0)
                        arm_busy = True
                        arm_busy_since = now
                        arm_expected_done = "DONE:AUTO"
                        stable_hits = 0
                        last_pick_time = now
            else:
                stable_hits = 0

            # --- GHÉP HUD & THANH TRẠNG THÁI ---
            canvas = np.hstack([p1, p2])
            bar = np.zeros((58, PANEL_W * 2, 3), dtype=np.uint8)
            bar[:] = (15, 18, 24)
            mode_txt = "SEMI-AUTO" if semi_auto else "MANUAL"
            tree_txt = f"T{last_tree_id}" if last_tree_id else "--"
            line1 = (f"MODE:{mode_txt} | TARGET:{target_filter.upper()} | TREE:{tree_txt} | "
                     f"MASTER:{m_ip or 'WAIT'} | SLAVE:{slave_msg}")
            line2 = "WASD:Lai  X:Dung  SPACE:ESTOP  U:START  H:HOME  P:AUTO  K:PICK  O:DROP  G:SEMI-AUTO  0-3:Qua  F:Flash  Q:Thoat"
            cv2.putText(bar, line1, (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52,
                        (90, 235, 120) if semi_auto else (230, 235, 240), 1, cv2.LINE_AA)
            cv2.putText(bar, line2, (10, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (165, 180, 195), 1, cv2.LINE_AA)

            cv2.imshow("Smart Harvesting Robot - Competition Control", np.vstack([bar, canvas]))

            # --- XỬ LÝ PHÍM ---
            key = cv2.waitKey(25) & 0xFF
            if key == ord("q"):
                send_cmd(cmd_sock, state, "STOP")
                break
            elif key == ord(" "):
                semi_auto = False
                arm_busy = False
                arm_expected_done = ""
                last_drive_cmd = (0, 0)
                send_cmd(cmd_sock, state, "ESTOP")
                print("[ESTOP] DA DUNG KHAN CAP!")
            elif key == ord("w"):
                last_drive_cmd = (args.speed, args.speed)
                last_drive_sent = 0.0
            elif key == ord("s"):
                last_drive_cmd = (-args.speed, -args.speed)
                last_drive_sent = 0.0
            elif key == ord("a"):
                last_drive_cmd = (-args.speed, args.speed)
                last_drive_sent = 0.0
            elif key == ord("d"):
                last_drive_cmd = (args.speed, -args.speed)
                last_drive_sent = 0.0
            elif key == ord("x"):
                last_drive_cmd = (0, 0)
                send_cmd(cmd_sock, state, "STOP")
            elif key == ord("u"):
                send_cmd(cmd_sock, state, "ARM:START")
            elif key == ord("h"):
                send_cmd(cmd_sock, state, "ARM:HOME")
            elif key == ord("p"):
                last_drive_cmd = (0, 0)
                send_cmd(cmd_sock, state, "STOP")
                send_cmd(cmd_sock, state, "ARM:AUTO")
                arm_busy = True
                arm_busy_since = time.time()
                arm_expected_done = "DONE:AUTO"
            elif key == ord("k"):
                send_cmd(cmd_sock, state, "ARM:PICK")
                arm_busy = True
                arm_busy_since = time.time()
                arm_expected_done = "DONE:PICK"
            elif key == ord("o"):
                send_cmd(cmd_sock, state, "ARM:DROP")
                arm_busy = True
                arm_busy_since = time.time()
                arm_expected_done = "DONE:DROP"
            elif key == ord("g"):
                semi_auto = not semi_auto
                stable_hits = 0
                print(f"[SEMI-AUTO] {'BAT' if semi_auto else 'TAT'}")
            elif key in TARGET_KEYS:
                target_filter = TARGET_KEYS[key]
                print(f"[TARGET] -> {target_filter}")
            elif key == ord("f") and c1_ip:
                flash_on = not flash_on
                try:
                    http_session.get(f"http://{c1_ip}/flash?state={1 if flash_on else 0}", timeout=0.4)
                except requests.RequestException:
                    pass

            # Gửi lặp lệnh lái mỗi 150ms khi đang di chuyển (giữ watchdog 600ms của Master)
            if (last_drive_cmd != (0, 0)) and (time.time() - last_drive_sent >= 0.15):
                last_drive_sent = time.time()
                send_cmd(cmd_sock, state, f"DRIVE:{last_drive_cmd[0]},{last_drive_cmd[1]}")
    finally:
        state.running = False
        send_cmd(cmd_sock, state, "STOP")
        cmd_sock.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
