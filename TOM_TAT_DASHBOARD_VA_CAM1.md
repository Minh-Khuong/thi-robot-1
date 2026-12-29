# TÓM TẮT DASHBOARD & TOÀN BỘ TỌA ĐỘ / GÓC CAM #1 (ĐỌC TỪ CODE 30/12/2026)

Dùng để đính kèm thẳng cho Claude. Tổng hợp trực tiếp từ:
- `robot_competition/dashboard_app.py`
- `robot_competition/cam_tren_gap_qua.py`
- `robot_competition/s3_master_drive/s3_master_drive.ino`
- `robot_competition/cam_wifi_node/cam_wifi_node.ino`
- `robot_competition/start_dashboard.ps1`
- `robot_competition/dia_chi_ip.json`

---

## 1. Kiến trúc & cách hoạt động của Dashboard
- **Server:** `ThreadingHTTPServer` tại `http://127.0.0.1:5050` (chạy bằng `start_dashboard.ps1`, tự kill bản cũ).
- **UI:** Offline 100%, Flight-Deck Dark UI. Frontend gọi `GET /api/state` mỗi `500 ms`; video lấy từ `/stream/cam1` & `/stream/cam2` (MJPEG, `TCP_NODELAY`, resize `480×360`, JPEG quality `78`).
- **7 luồng nền (`RobotHub.start_threads()`):**
  1. `beacon_loop`: nghe UDP `8889` tự tìm `MASTER:<ip>:<port>`, `CAM1:<ip>`, `CAM2:<ip>`.
  2. `udp_reply_loop`: nghe phản hồi UDP từ `S3 #1` (`SLAVE:...`, `PONG|...`).
  3. `master_poll_loop`: mỗi `0.8 s` gọi `GET http://<master_ip>/status`; mỗi `5 s` gửi `ARM:PING` (khi rảnh và không E-STOP).
  4. `cam1_loop`: ưu tiên `http://<cam1>:81/stream` (fallback `/capture`). Nếu `cam1_flip180=True` thì `cv2.rotate(frame, cv2.ROTATE_180)` **trước** khi đưa vào `cam1_raw` cho YOLO. Vẽ tâm quang học `(240,180)`, tâm ngắm `GRIP` xanh lá, bbox + `~cm`.
  5. `yolo_loop`: chạy tách riêng trên `cam1_raw` (mặc định `--imgsz 320`, `--conf 0.45`, model `vision_ai/runs/detect/fruit_3class/weights/best.pt`). `best_det` = box **diện tích lớn nhất** khớp `target` (`all|xoai|bi_ngo|hong`).
  6. `cam2_loop`: `cv2.aruco.DICT_4X4_100` trên ảnh xám gốc (`np.asarray(ids).reshape(-1)`), cập nhật `last_tree_id` cho ID `1–6`.
  7. `auto_loop`: chu kỳ `0.08 s`; tính mô hình tải tĩnh + nhiệt bậc 1 (`ch1_heat`, `ch2_heat`), timeout `arm_busy` (`60 s`), chạy máy trạng thái `MANUAL / SEMI-AUTO / FULL-AUTO`.
- **API & phím nóng:**
  - `POST /api/select_mode`, `/api/start` (có `allow_missing`), `/api/stop_run`, `/api/estop` (3 gói UDP `ESTOP` cách `25–30 ms` + 1 HTTP `/cmd?c=ESTOP`), `/api/clear_estop`, `/api/reset_mission`, `/api/toggle_tree`.
  - `POST /api/drive` (`DRIVE:<L>,<R>`, phím `WASD` lặp mỗi `140 ms`, `X` dừng), `/api/stop`, `/api/arm` (`ARM:<cmd>`), `/api/arm_cool` (về HOME rồi `OFF`).
  - `POST /api/cam1_flip`, `/api/vision_pick` (bật/tắt `_vision_pick_worker`), `/api/flash`, `/api/snapshot`, `/api/filter`, `/api/auto_speed`.
  - Phím `Space`: E-STOP toàn hệ thống mọi lúc.
- **3 chế độ:**
  - `MANUAL`: điều khiển 2 bánh, 6 servo, các tư thế mẫu và nút `🎯 Auto CAM 1`.
  - `SEMI-AUTO`: người lái; thấy cây `T1–T6` (`≤3 s`) + quả (`≤1 s`) đủ `3` tick → gọi **`ARM:AUTO` (cố định)**.
  - `FULL-AUTO`: tự chạy `auto_speed` (mặc định `95`) → gặp cây mới → dừng `VERIFY_FRUIT` (`0.55 s` ổn định, timeout `2.8 s`) → đủ `3` tick → gọi **`ARM:AUTO` cố định** → `NEXT_TREE` (`1.3–1.4 s`) → đủ 6 cây thì `DONE`.
  - *Lưu ý:* `SEMI-AUTO` & `FULL-AUTO` **chưa** gọi `_vision_pick_worker`.
- **Giám sát tải & nhiệt (`analyze_arm_pose()`):**
  - `L1=10.5`, `L2=15.0`, `L3=16.0 cm`; `m1=0.11`, `m2=0.13`, `m3=0.25 kg` (có quả) / `0.18 kg` (rỗng); ngưỡng `t1_max=20`, `t2_max=10`, `t3_max=10 kg·cm`.
  - Cảnh báo: `load1 >= 70%` (`warn`) / `>= 85%` (`crit`), `load2 >= 75%` (`warn`) / `>= 85%` (`crit`), `load3 >= 70%`, `y_tip < -10 cm`, `CH5` giữ `>20 s` (firmware tự ngắt ở `30 s`), `arm_busy` quá `25 s` (`52 s` cho `AUTO`).

---

## 2. Firmware & mạng
- **`s3_master_drive.ino` (đang dùng, All-in-One trên `S3 #1`):**
  - UDP lệnh `8888`, beacon `8889`, HTTP `/status` & `/cmd?c=...`, timeout dừng bánh `600 ms`.
  - PCA9685 `0x40` (`SDA=8, SCL=9`, `50 Hz`, tick `102..512`).
  - Tốc độ: `MAX_SPEED_DPS=25°/s` (min `500 ms`), `GRIP_SPEED_DPS=90°/s` (min `260 ms`).
  - `CH5`: `GRIP_OPEN=105`, `GRIP_CLOSE=170`, `CH5_SAFE=[105..170]`, `CH5_HOLD_DURING_CARRY=true`, `CH5_SETTLE_MS=350 ms`, `CH5_MAX_HOLD_MS=30000 ms`.
  - Tư thế chuẩn:
    - `POSE_HOME = { 90, 97, 90, 95, 5, 105 }`
    - `POSE_PICK_POS = { 90, 80, 115, 70, 5, 105 }`
    - `POSE_PICK_LOW = { 90, 80, 170, 65, 5, 105 }`
    - `POSE_CARRY_HOME = { 90, 97, 90, 95, 5, 170 }`
    - `POSE_DROP_BACK = { 90, 97, 90, 170, 5, 170 }`
  - `safetyTick()` chạy ngay trong lúc quay servo: bắt `ESTOP/STOP/S/OFF` ngắt tức thì cả motor + 6 servo.
- **`cam_wifi_node.ino`:** `QVGA 320×240`, `jpeg_quality=20`, `fb_count=2` PSRAM, `xclk=20 MHz`, stream port `81` giới hạn `65 ms` (`~15 FPS`), `TCP_NODELAY`.
- **`dia_chi_ip.json`:** `MASTER = 10.131.4.132`, `CAM1 = 10.131.4.178` (chưa ghi `CAM2`).
- **`s3_slave_arm.ino` (cũ, không dùng):** vẫn giữ `POSE_HOME = {5, 100, 90, 100, 5, 105}`.

---

## 3. Toàn bộ hệ tọa độ, góc khớp & hiệu chuẩn CAM #1

### 3.1. Quy ước góc & động học thuận (FK) — dùng chung ở cả 2 file Python
| Kênh | Vai trò | Giới hạn cơ khí | Tự động quét/gắp | HOME | Quy ước chiều |
|---|---|---|---|---|---|
| `CH0` | Đế Yaw | `0°..180°` | **`25°..155°`** | `90°` | `90°` thẳng cây · `0°` phải · `180°` trái |
| `CH1` | Vai (25kg) | `35°..150°` | `35°..150°` | `97°` | Giảm (`→0°`) = nghiêng tới trước |
| `CH2` | Khuỷu (MG996R) | `20°..170°` | `20°..170°` | `90°` | Tăng (`→180°`) = gập tới trước |
| `CH3` | Cổ tay (MG996R) | `15°..170°` | `15°..170°` | `95°` | Giảm (`→0°`) = chúi trước · `170°` = ngửa rổ sau |
| `CH4` | Xoay cổ tay | `0°..180°` | cố định `5°` | `5°` | `0°` trái · `180°` phải |
| `CH5` | Ngàm kẹp | **`105°..170°`** | **`105°..170°`** | `105°` | `105°` mở · `170°` đóng |

- **Chiều dài khâu:** `L1 = 10.5`, `L2 = 15.0`, `L3 = 16.0 cm` (vươn thẳng `41.5 cm` từ trục vai).
- **Góc khâu** (mặt phẳng tay, `0°` thẳng đứng lên, `90°` nằm ngang tới trước):
  - `th1 = rad(97 - CH1)`
  - `th2 = rad(CH2 - 90)`
  - `th3 = rad(95 - CH3)`
  - `phi1 = th1`, `phi2 = th1 + th2`, `phi3 = th1 + th2 + th3`
- **Tọa độ `(x, y)` tính từ trục vai (`+x` ra trước về cây, `+y` lên trên):**
  - Khuỷu `k = (L1·sin(phi1), L1·cos(phi1))`
  - Cổ tay `w = k + (L2·sin(phi2), L2·cos(phi2))`
  - Tâm kẹp `t = w + (L3·sin(phi3), L3·cos(phi3))`
- **Ống kính CAM #1 (gắn úp ngược `180°`, sau khi lật ảnh `180°`):**
  - `CAM_OFF_X = -2.5 cm` (ống kính lệch trái `2.5` → tâm kẹp ở bên phải `+2.5`)
  - `CAM_OFF_Y = +3.5 cm` (ống kính cao hơn `3.5` → tâm kẹp ở bên dưới `-3.5`)
  - `CAM_OFF_Z = -2.5 cm` (ống kính lùi sau `2.5` → `L_cam = 16.0 - 2.5 = 13.5 cm`)
  - `x_cam = x_w + 13.5·sin(phi3) - 3.5·cos(phi3)`
  - `y_cam = y_w + 13.5·cos(phi3) + 3.5·sin(phi3)`

### 3.2. Chiếu 3D & `Auto CAM 1` trong `dashboard_app.py`
- **Hằng số:**
  - `FX_NORM = 0.866` (`HFOV ~60°`), `FY_NORM = 1.180` (`VFOV ~46°`), `FOCAL_GEOM = 1.01`.
  - `FRUIT_DIAM_CM = {"xoai": 4.2, "hong": 3.0, "bi_ngo": 4.2}` (dòng 139).
  - `GRIP_BELLY_BIAS_Y = -0.5 cm` (dòng 134).
- **Công thức (`estimate_fruit_3d`, dòng 150):**
  - `area_sqrt = max(0.08, sqrt(max(1e-4, bw_n * bh_n)))`
  - `dist_cm = clamp(diam * FOCAL_GEOM / area_sqrt, 6.0, 40.0)`
  - `x_c = (cx_n - 0.50) / FX_NORM * dist_cm` (`+` phải)
  - `y_c = -(cy_n - 0.50) / FY_NORM * dist_cm` (`+` lên)
  - `x_f = x_cam + dist_cm·sin(phi3) - y_c·cos(phi3)`
  - `y_f = y_cam + dist_cm·cos(phi3) + y_c·sin(phi3) + GRIP_BELLY_BIAS_Y`
  - `lat_err = x_c - 2.5` → `d_ch0 = -deg(atan2(lat_err, max(12.0, x_f)))` → `target_ch0 = clamp(round(p[0] + d_ch0), 25, 155)`.
- **Tâm ngắm động `GRIP` (`gripper_target_uv`, dòng 142):**
  - `u = clamp(0.50 + FX_NORM * 2.5 / max(6.0, z), 0.52, 0.80)`
  - `v = clamp(0.50 + FY_NORM * 3.5 / max(6.0, z), 0.52, 0.78)` (mặc định `z=20.0 cm` khi chưa thấy quả).
- **IK giải tích (`_solve_ik_exact` / `solve_arm_ik`, dòng 196–260):**
  - Ưu tiên `phi3_cur = (97-CH1)+(CH2-90)+(95-CH3)`. Danh sách fallback: `y_f<8` → `[125,135,115,105,140,95]`; `y_f>=8` → `[80,75,90,70,100,65,110,55,120]`.
  - Khuỷu gập thuận (`th2 = acos(c2) >= 0`), `load1 < 85%`, `load2 < 85%`, `y_tip >= -10 cm`.
  - Khi `allow_clamp=True`: kẹp `cx ∈ [17, 34.5]`, `cy ∈ [-6, 32]`, co theo tỉ lệ `(1.0, 0.94, 0.88, 0.82, 0.76)`, bán kính `≤ 36.5 cm`.
- **Trình tự `_vision_pick_worker`:**
  1. `HOME [90,97,90,95,5,105]` → `pose_scan = [90, 97, 112, 20, 5, 105]` (thứ tự `CH5,0,1,2,3,4`).
  2. Quét 5 tầng `ch3_levels = [20, 38, 56, 74, 92]`: tầng 0 quét `CH0 = [90, 70, 50, 110, 130]`, tầng sau dích-dắc `[50,70,90,110,130]` / ngược lại. Chờ `0.45 s/điểm`, cần `2` frame tươi (`≤0.9 s`).
  3. Căn tâm ngàm tối đa `5` nhịp: dừng khi `|ex|<=0.07` & `|ey|<=0.08`; `d_ch0 = clamp(-ex*40, -10, 10)`, `d_ch3 = clamp(-ey*32, -10, 10)`, `CH0∈[25..155]`, `CH3∈[25..120]`.
  4. Hủy nếu `dist_cm > 34` & `bw_n < 0.12`. Giới hạn lao `max_x = x_tip + 10 cm`. Nếu `dist_cm > 14 cm` → tiền tiếp cận tại `max(18, est["x_f"] - 4.5)`, nghỉ `0.45 s`, tinh chỉnh lại IK.
  5. Vươn tới `fp[0..3]` → **bắt buộc** `J5 170` (`retries=2`, chờ `pose_seq` tăng thật) → gọi `ARM:DROP` → tăng `counts[cls_name]`.

### 3.3. Script độc lập `cam_tren_gap_qua.py` (mới hơn — phải tắt Dashboard khi chạy)
- **Hằng số & file hiệu chuẩn:** `hieu_chuan.json` (chưa tồn tại). Mặc định `TIEU_CU = 0.866` (phím `M` đo lại bằng ArUco `T1–T6` `7.5 cm`), `DUONG_KINH = {"xoai": 5.5, "bi_ngo": 5.8, "hong": 4.2}` (phím `K` dạy lại bằng quả thật).
- **Tham số khác:** `--imgsz 512`, `CONF=0.55`, `SO_ANH=6`, `TY_LE_DUNG=0.75`, `DO_XA_TOT=16.0 cm`, `CHUAN_BI=6.0 cm`, `SAU_THEM=0.0`, `CAO_THEM=0.0`, `SO_LAN_THU=2`, `TAI_TOI_DA=85%`, `THAP_NHAT=-10 cm`.
- **Slider:** `TOC_DO_TAY=10°/s` (`2..25`), `TOC_DO_AP_SAT=6 mm/s` (`2..20`), `TOC_DO_BANH=90` (`60..200`).
- **Tọa độ xe 3D `(trước, phải, cao)`:**
  - `ra_xe(ch0, x, phai, y) = [x·sin(q) - phai·cos(q), x·cos(q) + phai·sin(q), y]` với `q = rad(ch0)`.
  - `z = hypot(f * w_img * d / px, d / 2)`, `px = sqrt(w_box*h_box)` (hoặc cạnh không bị cắt mép nếu sát viền `<3 px`).
- **Quét & gắp:**
  - `QUET_TAY (CH1,CH2,CH3) = [(120,140,20), (120,160,20), (120,125,20), (110,165,20)]`, `QUET_CH0 = [90,70,50,110,130]` (dích-dắc).
  - `ke_hoach_nhin()`: `ch0 = az - deg(asin(2.5 / r))`, `x = sqrt(r² - 2.5²)`, giữ khoảng cách `DO_XA_TOT = 16 cm`.
  - `ke_hoach_gap()`: thử `phi ∈ [50..145]` bước `5°`, tối ưu `max(tai_servo) + 0.3*|phi - 90|` cho cả điểm chuẩn bị và điểm gắp.
  - Có `tien_thang()` đi tuyến tính vào quả, kéo ra, **kiểm tra lại quả còn trên cây không** rồi mới gọi `DROP`; trượt thì thử lại lần 2, ngoài tầm thì đưa vào `self.bo`.
- **Dấu `+` xanh UI:** cố định tại `z = 16 cm`: `gx = W/2 + 2.5*f/16`, `gy = H/2 + 3.5*f/16`.

---

## 4. Các điểm lệch / bug cần lưu ý cho Claude
1. **Lệch lớn đường kính quả & tiêu cự giữa 2 file và `HANDOFF_CLAUDE.md`:**
   - `dashboard_app.py`: `xoai=4.2, hong=3.0, bi_ngo=4.2`, `FOCAL_GEOM=1.01`, `dist = d * 1.01 / sqrt(bw_n*bh_n)`.
   - `cam_tren_gap_qua.py`: `xoai=5.5, hong=4.2, bi_ngo=5.8`, `TIEU_CU=0.866`, `z = hypot(0.866*w*d/px, d/2)` *(chênh ~30–40% khoảng cách)*.
   - `HANDOFF_CLAUDE.md` đang ghi thông số cũ (`5.5/4.2/5.8` và `POSE_SCAN = [90,93,130,30,5,105]`, `CH3 30–102°`).
2. **Lệch nội bộ `dashboard_app.py`:**
   - Code quét `pose_scan = [90, 97, 112, 20, 5, 105]` & `ch3_levels = [20, 38, 56, 74, 92]`, nhưng log cảnh báo dòng 2178 vẫn in `CH3 30–102°`.
   - `GRIP_BELLY_BIAS_Y = -0.5` (dòng 134), comment dòng 176 ghi `-1.0 cm`.
   - Dòng 2224: nhánh tiền tiếp cận dùng `est["x_f"] - 4.5` thay vì `x_target` (đã kẹp `+10 cm`).
   - `SEMI-AUTO` / `FULL-AUTO` vẫn gọi `ARM:AUTO` cố định, chưa nối `_vision_pick_worker`.
3. **File cũ dễ nhầm:** `s3_slave_arm.ino` còn giữ `POSE_HOME = {5,100,90,100,5,105}` (không còn dùng).
4. **Tranh cổng:** `cam_tren_gap_qua.py` và `dashboard_app.py` cùng dùng UDP `8889`, stream `:81/stream` và lệnh `S3 #1` nên chỉ được mở 1 chương trình mỗi lúc.
5. **Chưa có `hieu_chuan.json`** trong `robot_competition/` nên `cam_tren_gap_qua.py` đang dùng hằng mặc định.
