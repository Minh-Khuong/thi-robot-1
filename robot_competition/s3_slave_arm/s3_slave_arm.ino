/*
 * ============================================================================
 *  ROBOT THU HOẠCH THÔNG MINH — ESP32-S3 #2 (SLAVE: CÁNH TAY 6-DOF PCA9685)
 *  Vai trò:
 *    - Chuyên điều khiển cánh tay 6-DOF qua PCA9685 (0x40, SDA=8, SCL=9)
 *    - Nhận lệnh siêu nhanh qua UART1 từ ESP32-S3 #1 (MASTER)
 *    - Đồng thời nhận lệnh trực tiếp qua USB Serial (115200) khi cần test riêng
 *
 *  Đấu dây UART với S3 #1 (MASTER) — ĐẤU CHÉO:
 *    S3#2 GPIO18 (RX) <- S3#1 GPIO17 (TX)
 *    S3#2 GPIO17 (TX) -> S3#1 GPIO18 (RX)
 *    S3#2 GND         -- S3#1 GND  (BẮT BUỘC chung mass!)
 *
 *  Giữ nguyên toàn bộ tư thế & bảo vệ chống nóng CH5 từ arm_6dof_pca9685_test.ino.
 *  Board Arduino IDE: ESP32S3 Dev Module | Baud Serial: 115200
 * ============================================================================
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <esp_arduino_version.h>

// Tắt hẳn đèn LED RGB WS2812/SK68XX (không gọi pinMode sau RMT để tránh glitch sáng xanh!)
void clearWs2812Pin(uint8_t pin) {
  for (uint8_t i = 0; i < 3; i++) {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    rgbLedWrite(pin, 0, 0, 0);
#else
    neopixelWrite(pin, 0, 0, 0);
#endif
    delay(10);
  }
}

void turnOffOnboardLed() {
  clearWs2812Pin(48);
  clearWs2812Pin(38);
#ifdef RGB_BUILTIN
  if (RGB_BUILTIN != 48 && RGB_BUILTIN != 38) {
    clearWs2812Pin(RGB_BUILTIN);
  }
#endif
}

// ===================== CẤU HÌNH PHẦN CỨNG =====================
#define PCA_ADDR       0x40
#define I2C_SDA        8
#define I2C_SCL        9

#define MASTER_TX_PIN  17
#define MASTER_RX_PIN  18
#define MASTER_BAUD    115200

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR);

#define CH0_BASE_YAW        0
#define CH1_SHOULDER_PITCH  1
#define CH2_ELBOW_PITCH     2
#define CH3_WRIST_PITCH     3
#define CH4_WRIST_ROLL      4
#define CH5_GRIPPER         5

#define SERVO_MIN_TICK  102
#define SERVO_MAX_TICK  512

// Tốc độ mượt an toàn (đã lắp Buck 5.9V 20A).
// CH5 dùng tốc độ nhanh dứt khoát (GRIP_SPEED_DPS) để hết rung/giật khi kẹp quả.
// CH5_HOLD_DURING_CARRY = true: giữ chặt quả ở góc 170° suốt lúc nâng về HOME và ngửa CH3=170° thả rổ sau.
#define MAX_SPEED_DPS          25.0f
#define GRIP_SPEED_DPS         90.0f
#define GRIP_OPEN              105
#define GRIP_CLOSE             170
#define CH5_SAFE_MIN           105
#define CH5_SAFE_MAX           170
#define CH5_HOLD_DURING_CARRY  true
#define CH5_SETTLE_MS          350UL
#define CH5_MAX_HOLD_MS        30000UL

// Giới hạn an toàn cơ khí (đã tính theo statics 3 khâu & tránh chạm bàn/chân đế)
const uint8_t MIN_LIMIT[6] = {   0,  35,  20,  15,   0, CH5_SAFE_MIN };
const uint8_t MAX_LIMIT[6] = { 180, 150, 170, 170, 180, CH5_SAFE_MAX };

// Quy ước chiều thực tế đã xác nhận (29/12):
//   CH0 (Đế Yaw)   : 0° Thuận KĐH (cây) -> 180° Ngược KĐH (rổ sau)
//   CH1 (Vai 25kg) : gần 0° Thuận (về quả), gần 180° Nghịch (ra sau) | 100°=thẳng đứng, 80°=vươn gắp
//   CH2 (Khuỷu)    : gần 0° Nghịch (ra sau), gần 180° Thuận (về quả) | 90°=thẳng đứng, 115°=vươn gắp
//   CH3 (Cổ tay)   : gần 0° Thuận (về quả), gần 180° Nghịch (170° ngửa ra rổ sau) | 100°=thẳng đứng
//   CH4 (Xoay tay) : 0° Trái -> 180° Phải | 5°=thẳng chuẩn
//   CH5 (Kẹp)      : [105°..170°] (105°=mở hết, 170°=đóng gắp chặt)
const uint8_t POSE_HOME[6]       = {   5, 100,  90, 100,   5, GRIP_OPEN  };
const uint8_t POSE_PICK_POS[6]   = {   5,  80, 115,  70,   5, GRIP_OPEN  };
const uint8_t POSE_PICK_LOW[6]   = {   5,  80, 170,  65,   5, GRIP_OPEN  };
const uint8_t POSE_CARRY_HOME[6] = {   5, 100,  90, 100,   5, GRIP_CLOSE };
const uint8_t POSE_DROP_BACK[6]  = {   5, 100,  90, 170,   5, GRIP_CLOSE };

float         curAngle[6]   = { 5.0f, 100.0f, 90.0f, 100.0f, 5.0f, (float)GRIP_OPEN };
bool          chPowered[6]  = { false, false, false, false, false, false };
bool          isLocked      = false;
bool          estopFlag     = false;
unsigned long ch5OnSinceMs  = 0;

// Gửi phản hồi về cả USB Serial và S3#1 MASTER
void sendMsg(const String &msg) {
  Serial.println(msg);
  Serial1.println(msg);
}

float clampSafeAngle(uint8_t ch, float deg) {
  if (ch == CH5_GRIPPER) {
    return constrain(deg, (float)CH5_SAFE_MIN, (float)CH5_SAFE_MAX);
  }
  return constrain(deg, (float)MIN_LIMIT[ch], (float)MAX_LIMIT[ch]);
}

void setChannelOff(uint8_t ch) {
  if (ch >= 6) return;
  pwm.setPWM(ch, 0, 4096);
  chPowered[ch] = false;
  if (ch == CH5_GRIPPER) ch5OnSinceMs = 0;
}

void disableAllServos() {
  for (uint8_t ch = 0; ch < 6; ch++) setChannelOff(ch);
  isLocked = false;
  sendMsg("OFF_OK");
}

bool checkI2C() {
  Wire.beginTransmission(PCA_ADDR);
  return (Wire.endTransmission() == 0);
}

// Kiểm tra lệnh dừng khẩn cấp từ cả USB lẫn Master UART trong lúc đang quay
bool safetyTick() {
  auto checkStream = [&](Stream &st) -> bool {
    if (!st.available()) return false;
    String s = st.readStringUntil('\n');
    s.trim();
    s.toUpperCase();
    if (s == "S" || s == "STOP" || s == "ESTOP" || s == "OFF") {
      estopFlag = true;
      disableAllServos();
      sendMsg("ESTOP_OK");
      return true;
    }
    return false;
  };
  if (checkStream(Serial)) return false;
  if (checkStream(Serial1)) return false;

  if (chPowered[CH5_GRIPPER] && ch5OnSinceMs > 0) {
    if (millis() - ch5OnSinceMs >= CH5_MAX_HOLD_MS) {
      setChannelOff(CH5_GRIPPER);
      sendMsg("WARN:CH5_COOL");
    }
  }
  return !estopFlag;
}

void writeServoRaw(uint8_t ch, float deg) {
  deg = clampSafeAngle(ch, deg);
  uint16_t pulse = (uint16_t)(SERVO_MIN_TICK + (deg / 180.0f) * (SERVO_MAX_TICK - SERVO_MIN_TICK) + 0.5f);
  pwm.setPWM(ch, 0, pulse);
  if (ch == CH5_GRIPPER && !chPowered[ch]) ch5OnSinceMs = millis();
  chPowered[ch] = true;
}

bool moveOneJointSlow(uint8_t ch, float targetDeg, bool autoCoolCh5) {
  if (ch >= 6 || estopFlag) return false;
  float goal = clampSafeAngle(ch, targetDeg);
  float startA = curAngle[ch];

  if (!chPowered[ch] && ch != CH5_GRIPPER) {
    curAngle[ch] = goal;
    writeServoRaw(ch, goal);
    delay(400);
    return safetyTick();
  }

  float diff = fabs(goal - startA);
  if (diff < 0.8f && chPowered[ch]) {
    writeServoRaw(ch, goal);
  } else {
    float spd = (ch == CH5_GRIPPER) ? GRIP_SPEED_DPS : MAX_SPEED_DPS;
    unsigned long durMs = (unsigned long)((diff / spd) * 1000.0f);
    unsigned long minDur = (ch == CH5_GRIPPER) ? 260UL : 500UL;
    if (durMs < minDur) durMs = minDur;
    const unsigned long stepMs = 20;
    unsigned long steps = max(1UL, durMs / stepMs);

    if (!chPowered[ch]) {
      writeServoRaw(ch, startA);
      delay(60);
    }

    for (unsigned long s = 1; s <= steps; s++) {
      if (!safetyTick()) return false;
      float t = (float)s / (float)steps;
      float ease = t * t * (3.0f - 2.0f * t);
      curAngle[ch] = startA + (goal - startA) * ease;
      writeServoRaw(ch, curAngle[ch]);
      delay(stepMs);
    }
  }

  if (ch == CH5_GRIPPER && autoCoolCh5) {
    delay(CH5_SETTLE_MS);
    setChannelOff(CH5_GRIPPER);
  }
  return true;
}

bool movePoseSeq(const uint8_t target[6], const uint8_t order[6], bool coolCh5) {
  for (uint8_t i = 0; i < 6; i++) {
    uint8_t ch = order[i];
    if (fabs((float)target[ch] - curAngle[ch]) < 0.8f && chPowered[ch]) continue;
    if (!moveOneJointSlow(ch, (float)target[ch], coolCh5)) return false;
    delay(180);
  }
  return true;
}

bool lockToHome() {
  estopFlag = false;
  sendMsg("BUSY:HOME");
  const uint8_t order[6] = {
    CH4_WRIST_ROLL, CH3_WRIST_PITCH, CH2_ELBOW_PITCH,
    CH1_SHOULDER_PITCH, CH0_BASE_YAW, CH5_GRIPPER
  };
  for (uint8_t i = 0; i < 6; i++) {
    uint8_t ch = order[i];
    if (!moveOneJointSlow(ch, (float)POSE_HOME[ch], (ch == CH5_GRIPPER))) return false;
    delay(200);
  }
  isLocked = true;
  sendMsg("DONE:HOME");
  return true;
}

bool doPickOnly() {
  if (!isLocked && !lockToHome()) return false;
  estopFlag = false;
  sendMsg("BUSY:PICK");
  const uint8_t toReach[6] = { CH0_BASE_YAW, CH1_SHOULDER_PITCH, CH2_ELBOW_PITCH, CH3_WRIST_PITCH, CH4_WRIST_ROLL, CH5_GRIPPER };
  if (!movePoseSeq(POSE_PICK_POS, toReach, true)) return false;
  delay(250);
  if (!moveOneJointSlow(CH5_GRIPPER, (float)GRIP_CLOSE, !CH5_HOLD_DURING_CARRY)) return false;
  delay(150);
  sendMsg("DONE:PICK");
  return true;
}

bool doPickLowOnly() {
  if (!isLocked && !lockToHome()) return false;
  estopFlag = false;
  sendMsg("BUSY:PICK_LOW");
  const uint8_t toReach[6] = { CH0_BASE_YAW, CH1_SHOULDER_PITCH, CH2_ELBOW_PITCH, CH3_WRIST_PITCH, CH4_WRIST_ROLL, CH5_GRIPPER };
  if (!movePoseSeq(POSE_PICK_LOW, toReach, true)) return false;
  delay(220);
  if (!moveOneJointSlow(CH5_GRIPPER, (float)GRIP_CLOSE, !CH5_HOLD_DURING_CARRY)) return false;
  delay(150);
  sendMsg("DONE:PICK_LOW");
  return true;
}

bool doCarryHome() {
  if (!isLocked && !lockToHome()) return false;
  estopFlag = false;
  sendMsg("BUSY:CARRY");
  if (chPowered[CH5_GRIPPER]) ch5OnSinceMs = millis();  // Gia hạn thời gian giữ kẹp suốt lúc nâng về HOME
  // Nâng CH1 (vai 25kg) trước để giảm tay đòn & mô-men đỉnh cho CH2 (MG996R)
  const uint8_t toHome[6] = { CH1_SHOULDER_PITCH, CH2_ELBOW_PITCH, CH3_WRIST_PITCH, CH4_WRIST_ROLL, CH0_BASE_YAW, CH5_GRIPPER };
  if (!movePoseSeq(POSE_CARRY_HOME, toHome, !CH5_HOLD_DURING_CARRY)) return false;
  sendMsg("DONE:CARRY");
  return true;
}

bool doDropOnly() {
  if (!isLocked && !lockToHome()) return false;
  estopFlag = false;
  sendMsg("BUSY:DROP");
  if (chPowered[CH5_GRIPPER]) ch5OnSinceMs = millis();  // Gia hạn thời gian giữ kẹp suốt lúc nâng & ngửa CH3
  // Nâng CH1 (vai 25kg) trước để giảm tay đòn & mô-men đỉnh cho CH2 (MG996R)
  const uint8_t toHome[6] = { CH1_SHOULDER_PITCH, CH2_ELBOW_PITCH, CH3_WRIST_PITCH, CH4_WRIST_ROLL, CH0_BASE_YAW, CH5_GRIPPER };

  // Không xoay đế CH0: thu tay thẳng về HOME (giữ kẹp 170°), ngửa CH3 ra sau 170° thả vào rổ, rồi về 100°
  if (!movePoseSeq(POSE_CARRY_HOME, toHome, !CH5_HOLD_DURING_CARRY)) return false;
  delay(180);
  if (!moveOneJointSlow(CH3_WRIST_PITCH, (float)POSE_DROP_BACK[CH3_WRIST_PITCH], false)) return false;
  delay(200);
  if (!moveOneJointSlow(CH5_GRIPPER, (float)GRIP_OPEN, true)) return false;
  delay(220);
  if (!moveOneJointSlow(CH3_WRIST_PITCH, (float)POSE_HOME[CH3_WRIST_PITCH], true)) return false;
  sendMsg("DONE:DROP");
  return true;
}

void doAutoCycle() {
  sendMsg("BUSY:AUTO");
  if (!doPickOnly()) return;
  delay(350);
  if (!doDropOnly()) return;
  delay(500);
  disableAllServos();
  sendMsg("DONE:AUTO");
}

void doAutoLowCycle() {
  sendMsg("BUSY:AUTO_LOW");
  if (!doPickLowOnly()) return;
  delay(300);
  if (!doDropOnly()) return;
  delay(450);
  disableAllServos();
  sendMsg("DONE:AUTO_LOW");
}

String getPoseStr() {
  String s = "POSE:";
  for (uint8_t i = 0; i < 6; i++) {
    s += String((int)(curAngle[i] + 0.5f));
    if (i < 5) s += ",";
  }
  s += checkI2C() ? "|PCA=OK" : "|PCA=ERR";
  return s;
}

void handleCmd(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  String upper = cmd;
  upper.toUpperCase();

  if (upper == "S" || upper == "STOP" || upper == "ESTOP" || upper == "OFF") {
    estopFlag = true;
    disableAllServos();
    sendMsg("ESTOP_OK");
  } else if (upper.startsWith("OFF ")) {
    int ch = upper.substring(4).toInt();
    if (ch >= 0 && ch <= 5) {
      setChannelOff((uint8_t)ch);
      sendMsg("COOL:CH" + String(ch));
    }
  } else if (upper == "START" || upper == "HOME") {
    lockToHome();
  } else if (upper == "PICK") {
    doPickOnly();
  } else if (upper == "PICK_LOW") {
    doPickLowOnly();
  } else if (upper == "CARRY") {
    doCarryHome();
  } else if (upper == "DROP") {
    doDropOnly();
  } else if (upper == "AUTO" || upper == "R") {
    doAutoCycle();
  } else if (upper == "AUTO_LOW") {
    doAutoLowCycle();
  } else if (upper == "PING") {
    sendMsg(checkI2C() ? "PONG|PCA=OK" : "PONG|PCA=ERR");
  } else if (upper == "LED_OFF") {
    turnOffOnboardLed();
    sendMsg("LED_OFF_OK");
  } else if (upper == "?" || upper == "STATUS") {
    sendMsg(getPoseStr());
  } else if (upper.startsWith("J")) {
    int ch = -1, deg = -1;
    if (sscanf(upper.c_str() + 1, "%d %d", &ch, &deg) == 2 && ch >= 0 && ch <= 5) {
      if (!isLocked && !lockToHome()) return;
      estopFlag = false;
      // Riêng CH5: mở kẹp (<= 110°) thì tự ngắt xung cho mát; đóng/kẹp quả (> 110°) thì GIỮ lực liên tục
      bool autoCool = false;
      if (ch == CH5_GRIPPER) {
        autoCool = (deg <= GRIP_OPEN + 5) ? true : !CH5_HOLD_DURING_CARRY;
      }
      moveOneJointSlow((uint8_t)ch, (float)deg, autoCool);
      if (ch == CH5_GRIPPER && !autoCool && chPowered[CH5_GRIPPER]) {
        ch5OnSinceMs = millis();  // Reset đồng hồ bảo vệ 30s tính từ lúc kẹp xong
      }
      sendMsg(getPoseStr());
    } else {
      sendMsg("ERR:J_FMT");
    }
  } else {
    sendMsg("ERR:UNKNOWN:" + cmd);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(30);
  Serial1.begin(MASTER_BAUD, SERIAL_8N1, MASTER_RX_PIN, MASTER_TX_PIN);
  Serial1.setTimeout(30);
  delay(350);

  Wire.begin(I2C_SDA, I2C_SCL);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(20);
  disableAllServos();

  if (checkI2C()) {
    sendMsg("SLAVE_READY|PCA=OK");
  } else {
    sendMsg("SLAVE_READY|PCA=ERR");
  }

  turnOffOnboardLed();
}

void loop() {
  if (chPowered[CH5_GRIPPER] && ch5OnSinceMs > 0) {
    if (millis() - ch5OnSinceMs >= CH5_MAX_HOLD_MS) {
      setChannelOff(CH5_GRIPPER);
      sendMsg("WARN:CH5_COOL");
    }
  }

  if (Serial1.available()) {
    handleCmd(Serial1.readStringUntil('\n'));
  }
  if (Serial.available()) {
    handleCmd(Serial.readStringUntil('\n'));
  }
}