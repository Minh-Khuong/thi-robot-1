---
trigger: glob
globs: "vision_ai/**"
---

# Quy ước Vision AI & ArUco
- **3 class chuẩn:** `0: xoai`, `1: bi_ngo`, `2: hong`. Model chính: `runs/detect/fruit_3class/weights/best.pt` (`yolov8s`, `imgsz=512`, `hsv_h=0.008`).
- **Chạy live từ ESP32-CAM:** Đóng tab trình duyệt `192.168.4.1` trước khi chạy `run_auto_yolo.py` để tránh tranh luồng `/capture`.
- **Phân biệt ArUco:** Bộ mã là `cv2.aruco.DICT_4X4_100` (`T1–T6` = ID `1–6` cỡ `75×75 mm` để dừng xe đúng cây; ID `10–99` cỡ `15×15 mm` trên quả). Không nhầm với QR hay AprilTag.
- **Không đọc** `dataset/`, `dataset_v2/`, `phan_loai_theo_loai/`, `_archive/`, `runs/` trừ khi user yêu cầu đích danh.
