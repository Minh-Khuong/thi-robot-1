# AGENTS.md — Dự án Robot Thu Hoạch Thông Minh (Thi Robot 1)

File này giúp mọi phiên AI mới (Antigravity / Claude) nắm toàn bộ dự án trong ~1 lần đọc, không phải quét lại thư mục.

## Cấu trúc chính
- `esp32_cam_auto/` — Firmware AI-Thinker ESP32-CAM (`esp32_cam_auto.ino`, UI tách riêng tại `web_ui.h`, AP `ESP32-CAM-6DOF` / `12345678`, `192.168.4.1`).
- `espnow_4board_test/` — Test không dây ESP-NOW 4 bo:
  - `s3_hub_receiver/s3_hub_receiver.ino` → nạp `ESP32-S3 #2` (Hub/Robot Master)
  - `esp_node_sender/esp_node_sender.ino` → đổi `NODE_ID` = `1` (`S3 #1` Bridge), `2` (`CAM #1` Fruit), `3` (`CAM #2` ArUco)
- `arm_6dof_pca9685_test/arm_6dof_pca9685_test.ino` — Code test/chạy cánh tay 6-DOF qua PCA9685 (`0x40`), tương thích Vietduino & ESP32-S3.
- `servo_ch1_90deg/servo_ch1_90deg.ino` — Test nhanh riêng kênh 1 về `90°`.
- `vision_ai/` — Dataset & YOLOv8:
  - `runs/detect/fruit_3class/weights/best.pt` — Trọng số V2 (`yolov8s.pt`, `22.5 MB`, `mAP50=0.9023` trên 33 ảnh val gốc: `xoai=1.00`, `hong=0.93`, `bi_ngo=0.78`).
  - `run_auto_yolo.py` — Chạy live YOLO từ `http://192.168.4.1/capture`, gửi `/target`.
  - `build_dataset.py` / `build_dataset_v2.py` / `Train_YOLOv8_Colab_V2.ipynb` — Pipeline dữ liệu & train Colab.
- `aruco_markers/` — `Ma_ArUco_Cay_va_Trai_Cay.pdf` (**`cv2.aruco.DICT_4X4_100`**, KHÔNG phải QR/AprilTag): Trang 1 `T1–T6` (`75×75 mm`, ID `1–6`), Trang 2 trái cây (`15×15 mm`, ID `10–99`).
- `arm_6dof_sim/` — Mô phỏng 3D (`sim_3d_interactive.html`, video, ảnh thật).

## Phần cứng & Quy ước giao tiếp
- **Mạch:** `2× ESP32-S3 DevKit` + `2× ESP32-CAM AI-Thinker` + `1× Vietduino` (dự phòng) + `PCA9685 (0x40)` + cánh tay `6-DOF IC ĐÂY RỒI 109010009-1` (`50.5 cm`, ngàm G6 `55 mm`).
- **Nguồn:** Hiện test bằng pin `3S + LM2596 (2A)` → **ngày mai nâng lên `Buck 5V 8A`**.
- **Serial `esp32_cam_auto` (`115200` baud):** `AUTO:1|0`, `ESTOP`, `TARGET:all|xoai|bi_ngo|hong`, `FLASH:1|0`, `FRUIT:<cls>,<x>,<y>,<area>` (hệ tọa độ `160×120`).
- **Khớp PCA9685 (`CH0..CH5`):** `CH0` Base Yaw (`0°=Cây → 180°=Rổ sau`), `CH1` Vai (đỏ), `CH2` Khuỷu (ống bạc), `CH3` Cổ tay gập, `CH4` Xoay cổ tay (khóa `90°`), `CH5` Kẹp (**lật lên trên để gắn CAM**, an toàn `[95°..158°]`, `100°=Mở`, `152°=Đóng`).
- **Tư thế thật đã test:**
  - `HOME`: `{ 0, 90, 90, 90, 90, 100 }`
  - `PICK`: `{ 0, 70, 120, 70, 90, 152 }`
  - `DROP`: `{ 180, 70, 120, 30, 90, 100 }`

## Quy tắc tiết kiệm token (KHÔNG tự ý đọc các file/folder sau trừ khi user yêu cầu đích danh)
- `arm_6dof_sim/lib/*`, `arm_6dof_sim/sim_3d_interactive.html`, `arm_6dof_sim/*.mp4`, `arm_6dof_sim/real_arm_media/*`
- `esp32_cam_auto/web_ui.h` (chỉ đọc khi sửa UI web)
- `vision_ai/dataset*`, `vision_ai/phan_loai_theo_loai/`, `vision_ai/_archive/`, `vision_ai/runs/`
- `*.pdf`, `*.zip`, `*.pt`, `*.jpg`, `*.png`
