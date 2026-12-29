---
trigger: glob
globs: "**/*.ino, **/*.h"
---

# Quy ước Firmware (ESP32-S3 / ESP32-CAM / Vietduino)
- **ESP-NOW tương thích Core 2.x & 3.x:** Luôn guard `onDataRecv` bằng `#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)`. Khi thi đấu dùng unicast MAC + 1 byte `TEAM_ID` (không broadcast mở).
- **ESP32-CAM kết hợp Wi-Fi + ESP-NOW:** Nếu chạy chung trên 1 bo, dùng `WIFI_AP_STA` cùng kênh; tắt đèn Flash (`GPIO4 = LOW`) khi không cần để tiết kiệm 200–300 mA.
- **UI Web ESP32-CAM:** Giữ nguyên trong `esp32_cam_auto/web_ui.h` (`PROGMEM`), không dán ngược vào `esp32_cam_auto.ino`.
- **PCA9685 (`0x40`, `50Hz`, `102..512` ticks):**
  - `ESP32-S3`: `SDA=8`, `SCL=9`, `VCC=3V3`. `Vietduino`: `SDA=A4`, `SCL=A5`, `VCC=5V` (dùng `F("...")`, `uint8_t`, tránh `String` để không tràn 2 KB SRAM).
  - `CH5` Gripper luôn kẹp an toàn trong `[95..158]` (`100=Mở`, `152=Đóng`). Trên `LM2596 2A` chỉ chạy tuần tự chậm `15°/s`; khi lên `Buck 5V 8A` mới bật giữ kẹp liên tục & tăng `60–90°/s`.
