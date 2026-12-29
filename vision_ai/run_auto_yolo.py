"""
Suy luận YOLOv8 thời gian thực từ ESP32-CAM và gửi lệnh tự động qua /target.

Phím tắt khi cửa sổ OpenCV đang mở:
  a     : Bật/Tắt chế độ AUTO (/auto?state=1|0)
  1     : Chỉ chọn mục tiêu xoai
  2     : Chỉ chọn mục tiêu bi_ngo
  3     : Chỉ chọn mục tiêu hong
  0     : Chọn tất cả 3 loại (all)
  s     : Lưu ảnh snapshot hiện tại vào snapshots/ để train thêm
  space : Dừng khẩn cấp E-STOP (/estop)
  q     : Thoát chương trình
"""
import argparse
import time
from pathlib import Path

import cv2
import numpy as np
import requests
from ultralytics import YOLO


CLASS_COLORS = {
    "xoai": (21, 204, 250),    # BGR cho #facc15 (vàng)
    "bi_ngo": (60, 146, 251),  # BGR cho #fb923c (cam)
    "hong": (94, 63, 244),     # BGR cho #f43f5e (đỏ-hồng)
}

TARGET_KEYS = {
    ord("0"): "all",
    ord("1"): "xoai",
    ord("2"): "bi_ngo",
    ord("3"): "hong",
}


def safe_get(session: requests.Session, url: str, timeout: float = 0.8):
    try:
        return session.get(url, timeout=timeout)
    except requests.RequestException:
        return None


def fetch_frame(session: requests.Session, capture_url: str):
    sep = "&" if "?" in capture_url else "?"
    try:
        resp = session.get(f"{capture_url}{sep}t={int(time.time() * 1000)}", timeout=1.5)
        if resp.status_code != 200:
            return None
        arr = np.frombuffer(resp.content, dtype=np.uint8)
        return cv2.imdecode(arr, cv2.IMREAD_COLOR)
    except requests.RequestException:
        return None


def draw_hud(frame, detections, target_filter, auto_mode, estop, fps, best_det):
    h, w = frame.shape[:2]

    # Khung ngắm trung tâm
    cx0, cy0 = w // 2, h // 2
    cv2.line(frame, (cx0 - 12, cy0), (cx0 + 12, cy0), (220, 220, 220), 1)
    cv2.line(frame, (cx0, cy0 - 12), (cx0, cy0 + 12), (220, 220, 220), 1)

    for det in detections:
        cls_name = det["cls"]
        x1, y1, x2, y2 = det["box"]
        conf = det["conf"]
        color = CLASS_COLORS.get(cls_name, (0, 230, 118))
        is_best = best_det is det
        thickness = 3 if is_best else 2

        cv2.rectangle(frame, (x1, y1), (x2, y2), color, thickness)
        label = f"{cls_name} {conf:.2f}" + (" [LOCK]" if is_best else "")
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.48, 1)
        ly = max(th + 4, y1)
        cv2.rectangle(frame, (x1, ly - th - 6), (x1 + tw + 6, ly), color, -1)
        cv2.putText(frame, label, (x1 + 3, ly - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (15, 15, 15), 1, cv2.LINE_AA)

        if is_best:
            cv2.circle(frame, (det["cx_px"], det["cy_px"]), 4, (255, 255, 255), -1)

    # Thanh trạng thái trên cùng
    overlay = frame.copy()
    cv2.rectangle(overlay, (0, 0), (w, 28), (14, 18, 24), -1)
    cv2.addWeighted(overlay, 0.78, frame, 0.22, 0, frame)

    state_str = "AUTO" if auto_mode else ("E-STOP" if estop else "STANDBY")
    state_color = (80, 220, 100) if auto_mode else ((70, 70, 240) if estop else (180, 190, 200))
    info = f"FPS:{fps:4.1f} | TARGET:{target_filter.upper()} | DET:{len(detections)}"
    cv2.putText(frame, state_str, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.52, state_color, 2, cv2.LINE_AA)
    cv2.putText(frame, info, (86, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 235, 240), 1, cv2.LINE_AA)


def main():
    default_model = Path(__file__).resolve().parent / "runs" / "detect" / "fruit_3class" / "weights" / "best.pt"

    parser = argparse.ArgumentParser(description="Chạy YOLOv8 tự động nhận diện 3 trái từ ESP32-CAM")
    parser.add_argument("--url", default="http://192.168.4.1/capture", help="URL lấy ảnh từ ESP32-CAM")
    parser.add_argument("--model", default=str(default_model), help="Đường dẫn file weights .pt")
    parser.add_argument("--conf", type=float, default=0.45, help="Ngưỡng confidence tối thiểu")
    parser.add_argument("--imgsz", type=int, default=512, help="Kích thước suy luận YOLO")
    parser.add_argument("--pick-mode", choices=["area", "center"], default="area", help="Ưu tiên quả lớn nhất hoặc gần tâm nhất")
    args = parser.parse_args()

    model_path = Path(args.model)
    if not model_path.exists():
        raise FileNotFoundError(
            f"Chưa tìm thấy model: {model_path}\n"
            "Hãy train trước bằng `py train_yolo.py` hoặc truyền `--model path/to/best.pt`."
        )

    base_url = args.url.split("/capture")[0].rstrip("/")
    snap_dir = Path(__file__).resolve().parent / "snapshots"
    snap_dir.mkdir(parents=True, exist_ok=True)

    print(f"[INFO] Đang nạp model: {model_path}")
    model = YOLO(str(model_path))
    session = requests.Session()

    auto_mode = False
    estop = False
    target_filter = "all"
    last_send = 0.0
    frame_count = 0
    t_fps = time.perf_counter()
    fps = 0.0

    print("[INFO] Đang kết nối tới:", args.url)
    print("[KEYS] a=AUTO | 0=ALL 1=xoai 2=bi_ngo 3=hong | s=Snapshot | space=E-STOP | q=Quit")

    while True:
        frame = fetch_frame(session, args.url)
        if frame is None:
            print("[WARN] Mất khung hình từ ESP32-CAM, đang thử lại...")
            time.sleep(0.2)
            if (cv2.waitKey(1) & 0xFF) == ord("q"):
                break
            continue

        h, w = frame.shape[:2]
        results = model.predict(frame, imgsz=args.imgsz, conf=args.conf, verbose=False)

        detections = []
        for r in results:
            names = r.names
            for box in r.boxes:
                cls_id = int(box.cls[0])
                cls_name = names.get(cls_id, str(cls_id))
                conf = float(box.conf[0])
                x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                cx_px = (x1 + x2) // 2
                cy_px = (y1 + y2) // 2
                # Chuẩn hóa về hệ tọa độ 160x120 đồng bộ với firmware ESP32-CAM
                cx_160 = int(round(cx_px * 160.0 / w))
                cy_120 = int(round(cy_px * 120.0 / h))
                area_160 = int(round(((x2 - x1) * (y2 - y1)) * (160.0 / w) * (120.0 / h)))
                dist2 = (cx_px - w / 2) ** 2 + (cy_px - h / 2) ** 2
                detections.append({
                    "cls": cls_name,
                    "conf": conf,
                    "box": (x1, y1, x2, y2),
                    "cx_px": cx_px,
                    "cy_px": cy_px,
                    "cx_160": cx_160,
                    "cy_120": cy_120,
                    "area": area_160,
                    "dist2": dist2,
                })

        candidates = [d for d in detections if target_filter == "all" or d["cls"] == target_filter]
        best_det = None
        if candidates:
            if args.pick_mode == "center":
                best_det = min(candidates, key=lambda d: d["dist2"])
            else:
                best_det = max(candidates, key=lambda d: d["area"])

        # Gửi lệnh điều khiển tự động (giới hạn mỗi 200 ms)
        now = time.perf_counter()
        if auto_mode and best_det is not None and (now - last_send) >= 0.20:
            last_send = now
            url = (
                f"{base_url}/target?cls={best_det['cls']}"
                f"&x={best_det['cx_160']}&y={best_det['cy_120']}"
                f"&area={best_det['area']}&conf={best_det['conf']:.2f}"
            )
            safe_get(session, url, timeout=0.4)

        frame_count += 1
        if now - t_fps >= 1.0:
            fps = frame_count / (now - t_fps)
            frame_count = 0
            t_fps = now

        draw_hud(frame, detections, target_filter, auto_mode, estop, fps, best_det)
        cv2.imshow("Smart Harvesting - YOLOv8 Auto", frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        elif key == ord("a"):
            auto_mode = not auto_mode
            if auto_mode:
                estop = False
            safe_get(session, f"{base_url}/auto?state={1 if auto_mode else 0}")
            print(f"[AUTO] {'BAT' if auto_mode else 'TAT'}")
        elif key == ord(" "):
            auto_mode = False
            estop = True
            safe_get(session, f"{base_url}/estop")
            print("[E-STOP] Da kich hoat dung khan cap!")
        elif key in TARGET_KEYS:
            target_filter = TARGET_KEYS[key]
            safe_get(session, f"{base_url}/config?target={target_filter}")
            print(f"[TARGET] Filter -> {target_filter}")
        elif key == ord("s"):
            snap_path = snap_dir / f"snap_{int(time.time() * 1000)}.jpg"
            cv2.imwrite(str(snap_path), frame)
            print(f"[SNAP] Da luu {snap_path}")

    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
