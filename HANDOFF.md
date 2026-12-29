# HANDOFF.md — Trạng thái hiện tại

*Cập nhật: 2026-12-28*

## Đã hoàn thành
- Firmware `esp32_cam_auto` ổn định; đã tách `web_ui.h` (giảm ~86% token khi sửa logic).
- Model YOLOv8s V2 (`best.pt`) đã đặt tại `vision_ai/runs/detect/fruit_3class/weights/best.pt` (`mAP50=0.9023`).
- Đã tìm ra bộ góc thật cánh tay 6-DOF (test bàn trên Vietduino + LM2596, chạy tuần tự `15°/s`, CH5 tự ngắt xung chống nóng).
- Đã viết sẵn code test ESP-NOW 4 bo (`espnow_4board_test/`), tương thích ESP32 Core 2.x & 3.x.
- Đã xác minh bộ mã ArUco: `cv2.aruco.DICT_4X4_100` (`T1–T6` = ID `1–6`, trái = ID `10–99`).
- Đã dọn `__pycache__`, `snapshots/` trống, gom các file `.zip` & notebook V1 vào `vision_ai/_archive/`.

## Còn thiếu / Cần làm tiếp
1. **Test 4 bo ESP-NOW trên breadboard** (3S + LM2596 chỉnh đúng `5.0V`, CHƯA cắm servo) → ghi lại **4 địa chỉ MAC**.
2. **So sánh live 2 file `best.pt`** (V2 vs bản bạn train `19/20`) trên ESP32-CAM thật (nhớ **đóng tab web** khi chạy YOLO).
3. **Mua `Buck 5V 8A`** → chuyển nguồn & PCA9685 sang `ESP32-S3 #2`, tăng tốc cánh tay lên `60–90°/s`, chạy đa khớp & giữ kẹp `CH5` khi mang quả.
4. **Hỏi lại BTC:** Ngày thi mới, có bắt buộc đọc ID trái `15×15 mm` (`10–99`) không, dùng Laptop xử lý Wi-Fi có hợp lệ không.
5. **Ghép code thi đấu tổng:** Đọc ArUco `T1–T6` (`CAM #2`) + YOLO trái (`CAM #1`) + ESP-NOW unicast khóa MAC kèm `TEAM_ID` + máy trạng thái bám ray & đổ rổ.
