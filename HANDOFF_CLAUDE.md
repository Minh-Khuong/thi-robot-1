# HANDOFF DỰ ÁN: ROBOT THU HOẠCH THÔNG MINH (`d:\Thi robot 1`) — NGÀY THI 30/12/2026

## 1. Kiến trúc hệ thống hiện tại (4 thiết bị — ĐÃ BỎ S3 #2)
- **Laptop (Windows, PowerShell 5.1, Python 3.13, OpenCV 5.1.0, Ultralytics YOLOv8):**
  - Chạy Web Dashboard nội bộ `http://127.0.0.1:5050` bằng:
    `& "d:\Thi robot 1\robot_competition\start_dashboard.ps1"`
  - Model AI: **YOLOv8 V4** tại `d:\Thi robot 1\vision_ai\runs\detect\fruit_3class\weights\best.pt` (`21.44 MB`, `mAP50=1.000`, `mAP50-95=0.8988`, 3 lớp: `0: xoai`, `1: bi_ngo`, `2: hong`), suy luận mặc định `--imgsz 320` trên luồng `yolo_loop()` tách riêng.
- **1× `ESP32-S3 #1 MASTER` (MakerEDU ESP32-S3 DEV v2.0 — All-in-One):**
  - Gộp chung điều khiển **2× `BTS7960` (2 bánh)** + **1× `PCA9685` (`0x40`, 6 servo cánh tay)** + Wi-Fi/UDP/HTTP.
  - *(Đã tháo bỏ hẳn `S3 #2` & dây UART `IO17↔IO18` vì `S3 #2` từng bị chập, nóng khi cấp nguồn ngoài; có `Vietduino` dự phòng nhưng không dùng vì lệch logic 5V/3.3V.)*
- **2× `ESP32-CAM AI-Thinker`:**
  - `CAM #1` (`CAM_ROLE 1`): gắn **úp ngược `180°`** trên lưng servo ngàm kẹp `CH5` (Eye-in-Hand soi trái cây).
  - `CAM #2` (`CAM_ROLE 2`): đọc mã **`ArUco DICT_4X4_100`** (`T1–T6`, `75×75 mm`, KHÔNG phải QR/AprilTag).
- **Mạng Wi-Fi:** Hotspot điện thoại **`Xiaomi` / `12344321`** (`2.4 GHz`, nên để kênh 1 hoặc 6, luôn sáng màn hình, tắt tiết kiệm pin).
  - UDP lệnh: port `8888` | UDP beacon tự tìm IP: port `8889` | HTTP: `/status`, `/cmd?c=...` | MJPEG stream: `:81/stream`.

## 2. Nguồn & Sơ đồ đấu dây (CHUẨN HIỆN TẠI)
- **Nguồn chính:** `1× Pin 3S (11.1–12.6V)` cấp song song cho:
  1. `2× BTS7960` (`B+`, `B-`)
  2. `Buck #1 (5.0V 8A)` → `OUT+` vào chân **`5V`** của `S3 #1` *(BẮT BUỘC rút dây Buck `5V` trước khi cắm cáp USB nạp code!)*
  3. `Buck #2 (5.9V 20A, 300W CV/CC)` → `OUT+` vào cọc xanh **`V+`** trên `PCA9685` *(KHÔNG chỉnh quá `6.0V` để bảo vệ 5× `MG996R` + 1× servo `25kg` + `PCA9685`!)*
- **Mass chung (`GND`):** Gom chung toàn bộ `− Pin 3S`, `IN−/OUT−` 2 Buck, `B−/GND (CND)` 2 BTS7960, `GND` của `S3 #1` và `PCA9685` (cọc xanh + hàng chân). KHÔNG nối chung các dây dương `OUT+`.
- **Nguồn 2× ESP32-CAM:** Sạc dự phòng `5V` riêng qua dây USB ngắn/xịn (dây yếu gây sụt áp làm ping nhảy `1400–3000 ms` và lag cứng; không cần nối chung mass với xe).
- **Chân `S3 #1` (ăng-ten hướng LÊN, cổng USB hướng XUỐNG — toàn bộ nằm ở cạnh PHẢI):**
  - `3V3` → gom `VCC + R_EN + L_EN` cả 2 `BTS7960` + `VCC` logic `PCA9685`
  - `IO4 / IO5` → `RPWM / LPWM` BTS Trái | `IO7 / IO15` → `RPWM / LPWM` BTS Phải (`IO6, R_IS, L_IS` để trống)
  - `IO8 / IO9` → `SDA / SCL` `PCA9685` (`0x40`) | `IO17 / IO18` để trống

## 3. Các file chính đang hoạt động
1. `d:\Thi robot 1\robot_competition\s3_master_drive\s3_master_drive.ino` — Firmware All-in-One cho `S3 #1` (2 BTS7960 + PCA9685 6-DOF + E-STOP ngắt tức thì cả motor & 6 servo trong `safetyTick()` kể cả lúc tay đang quay).
2. `d:\Thi robot 1\robot_competition\cam_wifi_node\cam_wifi_node.ino` — Firmware 2× ESP32-CAM (`AI Thinker ESP32-CAM`, chỉ đổi `#define CAM_ROLE 1` hoặc `2`). Bản ổn định nhất user đã chốt: `QVGA 320×240`, `jpeg_quality=20`, `fb_count=2` PSRAM, `STREAM_MIN_INTERVAL_MS=65UL` (`~15 FPS/cam`), `TCP_NODELAY`, gộp `boundary+header`, `lru_purge_enable=true`.
3. `d:\Thi robot 1\robot_competition\dashboard_app.py` — Giao diện tối Flight-Deck Dark UI (4 thiết bị, `MANUAL / SEMI-AUTO / FULL-AUTO`, nút đỏ `E-STOP / SPACE` bắn 3 gói UDP + 1 HTTP, bộ ước tính tải tĩnh + nhiệt cân bằng bậc 1 `analyze_arm_pose()`, nút `❄ Về HOME & Ngắt mát`, và Eye-in-Hand `Auto CAM 1`).
4. `d:\Thi robot 1\robot_competition\start_dashboard.ps1` — Tự kill bản `dashboard_app.py` cũ trước khi khởi chạy sạch.

## 4. Động học 6-DOF (`50.5 cm`), Quy ước chiều & Tư thế chuẩn mới nhất (30/12)
- **Chiều dài khâu:** `L1 = 10.5 cm` (vai→khuỷu), `L2 = 15.0 cm` (khuỷu→cổ tay), `L3 = 16.0 cm` (cổ tay→tâm kẹp đệm thun vàng).
- **Quy ước góc thật & giới hạn cơ khí:**
  - `CH0` Đế Yaw `[0°–180°]`: `0°` Phải · **`90°` Thẳng cây (HOME)** · `180°` Trái (ngược KĐH). Giới hạn xoay tự động đối xứng `[25°–155°]`.
  - `CH1` Vai **25kg đỏ** `[35°–150°]`: `→ 0°` Thuận (về quả), `→ 180°` Nghịch (ra sau). Thẳng đứng = **`97°`**.
  - `CH2` Khuỷu **MG996R** `[20°–170°]`: `→ 0°` Nghịch (ra sau), `→ 180°` Thuận (về quả). Thẳng đứng = **`90°`**.
  - `CH3` Cổ tay **MG996R** `[15°–170°]`: `→ 0°` Thuận (chúi về quả), `→ 180°` Nghịch (**`170°`** ngửa ra rổ sau, **KHÔNG cần xoay đế**!). Thẳng đứng = **`95°`**.
  - `CH4` Xoay cổ tay `[0°–180°]`: `0°` Trái · `180°` Phải (đã mở khóa). Chuẩn = **`5°`**.
  - `CH5` Ngàm kẹp **MG996R** `[105°–170°]` *(cấm `<105°` vì kẹt cơ khí!)*: `105°` Mở hết (tự ngắt xung sau `350 ms` cho mát), **`170°` Đóng gắp chặt** (chạy riêng **`GRIP_SPEED_DPS = 90°/s`** chống rung/giật, giữ lực liên tục tối đa `CH5_MAX_HOLD_MS = 30000 ms`, các khớp khác `MAX_SPEED_DPS = 25°/s`).
- **Tư thế chuẩn (`CH0..CH5`):**
  - `POSE_HOME` = `{ 90, 97, 90, 95, 5, 105 }` (`X=0.0, Y=41.5 cm`, `tau=0`)
  - `POSE_PICK_POS` (Chu trình 1 — quả cao/ngang) = `{ 90, 80, 115, 70, 5, 105→170 }` (`X=29.7, Y=+24.6 cm`)
  - `POSE_PICK_LOW` (Chu trình 2 — quả thấp) = `{ 90, 80, 170, 65, 5, 105→170 }` (`X=29.7, Y=-4.1 cm`)
  - `POSE_CARRY_HOME` = `{ 90, 97, 90, 95, 5, 170 }` *(thứ tự nâng: `CH1 (25kg) → CH2 → CH3` để giảm mô-men đỉnh cho `CH2`)*
  - `POSE_DROP_BACK` = `{ 90, 97, 90, 170, 5, 170 }` *(căn `CH0→90°`, ngửa thẳng `CH3→170°` thả vào rổ ngay sau đế, mở `105°`, trả `CH3→95°`)*

## 5. Hiệu chuẩn 3D Eye-in-Hand (`CAM #1`) & Logic `Auto CAM 1` mới nhất
- **Lật ảnh:** `CAM #1` gắn úp ngược `180°` → `dashboard_app.py` bật mặc định `cam1_flip180 = True` (`cv2.ROTATE_180`) trước khi chạy YOLO & tính toán.
- **Độ lệch ống kính đo bằng thước thực tế (từ góc nhìn camera sau khi lật `180°`):**
  - `CAM_OFF_X = -2.5 cm` (ống kính lệch trái `2.5 cm` → tâm ngàm kẹp ở bên **PHẢI `+2.5 cm`**)
  - `CAM_OFF_Y = +3.5 cm` (ống kính cao hơn `3.5 cm` → tâm ngàm kẹp ở bên **DƯỚI `-3.5 cm`**)
  - `CAM_OFF_Z = -2.5 cm` (ống kính lùi sau `2.5 cm` so với đệm thun vàng → `L_cam = 13.5 cm`)
- **Thông số quang học & quả mô hình:** `FX_NORM = 0.866`, `FY_NORM = 1.180`, `FOCAL_GEOM = 1.01`, `FRUIT_DIAM_CM = {"xoai": 5.5, "hong": 4.2, "bi_ngo": 5.8}`.
- **Tâm ngắm động `GRIP`** trên ảnh `CAM 1`: `u = 0.50 + FX_NORM * 2.5 / Z`, `v = 0.50 + FY_NORM * 3.5 / Z`.
- **Luồng `🎯 Auto CAM 1` (`_vision_pick_worker` trong `dashboard_app.py`):**
  1. Về `HOME [90,97,90,95,5,105]` → hạ nấc thấp nhất `POSE_SCAN = [90, 93, 130, 30, 5, 105]`.
  2. **Quét ngang trái↔phải từng tầng `CH3` từ thấp lên cao (dích-dắc):** 5 tầng `CH3 = [30, 48, 66, 84, 102]`, mỗi tầng quét `CH0 = [50, 70, 90, 110, 130]` (đảo chiều tầng lẻ). Bắt trúng **2 khung liên tiếp** là dừng quét và khóa ngay.
  3. **Căn tâm ngàm `GRIP` (5 nhịp):** `CH0 ∈ [25..155]`, `CH3 ∈ [25..120]` bám `(u_tgt, v_tgt)`.
  4. **Chiếu 3D (`estimate_fruit_3d`) + IK giải tích (`solve_arm_ik(..., allow_clamp=True)`):** Tiền tiếp cận cách quả `4.5 cm` → dừng `0.45s` chụp cận cảnh tinh chỉnh lại IK → vươn vào quả → bắt buộc đóng **`J5 170`** (`retries=2`).
  5. **Đồng bộ ACK `POSE:`:** `_send_joint_wait()` chờ `self.pose_seq` tăng thật (tránh `safetyTick()` nuốt gói UDP khi gửi quá sớm) → gọi `ARM:DROP` thả rổ sau & cộng sản lượng.
- **Đã verify tự động:** `py_compile` (`PY_COMPILE_OK`) và `verify_ik_3d.py` (`V2_ALL_VERIFIED_OK`: `HOME_FK = (0.0, 41.5)`, `SCAN_FK` `safe=True`, ca lỗi `hong` cũ đã giải được IK `safe=True`, `clamped=True`).

## 6. Việc cần làm tiếp trên sân thi (30/12)
1. **Nạp bản `s3_master_drive.ino` mới nhất lên `S3 #1`** (có `HOME = {90, 97, 90, 95, 5, 105}`) và kiểm tra sừng đế `CH0 = 90°` hướng thẳng phía trước, rổ thẳng phía sau.
2. **Test thực tế nút `🎯 Auto CAM 1`:** Nếu gắp trượt nhẹ vài cm do sai số cự ly hoặc góc nhìn ống kính, chỉ cần tinh chỉnh `FX_NORM / FY_NORM / FRUIT_DIAM_CM` trong `dashboard_app.py`.
3. **Test lái 2 bánh `BTS7960` + `CAM #2` (ArUco `T1–T6`)** và ghép `Auto CAM 1` vào pha `PICKING` của chế độ `SEMI-AUTO` / `FULL-AUTO` nếu muốn gắp động theo camera khi chạy toàn sân (hiện `SEMI-AUTO`/`FULL-AUTO` đang gọi `ARM:AUTO` cố định).

## 7. Lưu ý quan trọng (cần giữ nguyên, KHÔNG phá)
- KHÔNG dùng `&&`/`||` trong lệnh PowerShell 5.1; OpenCV `5.1.0` trả `ids` của `detectMarkers` là mảng 1D `(N,)` nên phải `np.asarray(ids).reshape(-1)`.
- Luôn giữ `CH5_SAFE_MIN = 105`, `CH5_SAFE_MAX = 170`, `Buck #2 ≤ 6.0V` (`5.9V`), giao diện tối (Flight-Deck Dark UI), và tuyệt đối không đọc các file nặng/rác liệt kê trong `d:\Thi robot 1\AGENTS.md`.
