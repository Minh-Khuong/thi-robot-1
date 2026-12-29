#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// Địa chỉ I2C mặc định của PCA9685 là 0x40
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// Chỉ điều khiển duy nhất kênh 1 (kế kênh 0)
#define SERVO_CH     1
#define TARGET_ANGLE 90

// Chuẩn xung 500us - 2500us ở tần số 50Hz (chu kỳ 20000us, 4096 bước)
// 500us  -> ~102 ticks (0 độ)
// 1500us -> ~307 ticks (90 độ)
// 2500us -> ~512 ticks (180 độ)
// (Nếu servo của bạn dùng 180 độ loại 1000-2000us thì đổi thành 205 và 410)
#define SERVO_MIN 102
#define SERVO_MAX 512

void setServoAngle(uint8_t channel, int angle) {
  angle = constrain(angle, 0, 180);
  uint16_t pulse = map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
  pwm.setPWM(channel, 0, pulse);
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  pwm.setPWMFreq(50);  // Tần số chuẩn cho servo analog/digital là 50Hz
  delay(10);

  // Quay duy nhất servo kênh 1 về 90 độ
  setServoAngle(SERVO_CH, TARGET_ANGLE);
  Serial.println("Da dua servo kenh 1 ve 90 do.");
}

void loop() {
  // Không điều khiển thêm kênh nào khác; có thể nhập góc (0..180) qua Serial nếu cần chỉnh nhẹ
  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    if (s.length() > 0) {
      int angle = s.toInt();
      // Kiểm tra ký tự đầu là số để tránh chuỗi rác trả về 0 độ ngoài ý muốn
      if (isDigit(s[0]) && angle >= 0 && angle <= 180) {
        setServoAngle(SERVO_CH, angle);
        Serial.print("Kenh 1 -> ");
        Serial.print(angle);
        Serial.println(" do");
      }
    }
  }
}
