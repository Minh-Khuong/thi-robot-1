/*
 * ============================================================================
 *  ROBOT THU HOẠCH THÔNG MINH — ESP32-S3 #1 (ALL-IN-ONE: MASTER + CÁNH TAY)
 *  Gộp chung vào 1 bo ESP32-S3 duy nhất (BỎ HẲN S3 #2 & dây UART IO17/IO18!):
 *    - Kết nối Wi-Fi Hotspot (Xiaomi / 12344321)
 *    - Tự phát UDP beacon "MASTER:<ip>:8888" (port 8889) để Dashboard tự tìm
 *    - Điều khiển 2 bánh xe BTS7960 (IO4, IO5, IO7, IO15, IO6)
 *    - Điều khiển trực tiếp cánh tay 6-DOF qua PCA9685 (0x40, SDA=IO8, SCL=IO9)
 *    - E-STOP ngắt NGAY cả 2 motor & 6 servo kể cả khi cánh tay đang chạy!
 *
 *  Tương thích hoàn toàn với dashboard_app.py (không cần sửa Dashboard!).
 *  Tương thích ESP32 Arduino Core 2.x và 3.x (kể cả 3.3.x).
 *  Board Arduino IDE: ESP32S3 Dev Module | Baud Serial: 115200
 * ============================================================================
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <esp_arduino_version.h>

// ===================== 1. CẤU HÌNH WI-FI HOTSPOT =====================
const char* WIFI_SSID = "Xiaomi";
const char* WIFI_PASS = "12344321";

// ===================== 2. CHÂN ĐẤU NỐI PHẦN CỨNG =====================
// A. Cặp BTS7960 (2 bánh xe)
#define L_RPWM_PIN      4    // BTS7960 Bánh TRÁI - tiến
#define L_LPWM_PIN      5    // BTS7960 Bánh TRÁI - lùi
#define R_RPWM_PIN      7    // BTS7960 Bánh PHẢI - tiến
#define R_LPWM_PIN      15   // BTS7960 Bánh PHẢI - lùi
#define MOTOR_EN_PIN    6    // Không bắt buộc nếu R_EN+L_EN đã gom lên 3V3

#define INVERT_LEFT     false
#define INVERT_RIGHT    false

// B. PCA9685 (6 Servo cánh tay 6-DOF)
#define PCA_ADDR        0x40
#define I2C_SDA         8    // PCA9685 SDA -> S3 IO8
#define I2C_SCL         9    // PCA9685 SCL -> S3 IO9

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR);

#define CH0_BASE_YAW        0
#define CH1_SHOULDER_PITCH  1
#define CH2_ELBOW_PITCH     2
#define CH3_WRIST_PITCH     3
#define CH4_WRIST_ROLL      4
#define CH5_GRIPPER         5

#define SERVO_MIN_TICK      102
#define SERVO_MAX_TICK      512

// ===================== 3. THÔNG SỐ CÁNH TAY (ĐÃ TỐI ƯU 29/12) =====================
#define MAX_SPEED_DPS          25.0f
#define GRIP_SPEED_DPS         90.0f   // Kẹp nhanh dứt khoát hết rung/giật trên vỏ quả
#define GRIP_OPEN              105
#define GRIP_CLOSE             170
#define CH5_SAFE_MIN           105
#define CH5_SAFE_MAX           170
#define CH5_HOLD_DURING_CARRY  true
#define CH5_SETTLE_MS          350UL
#define CH5_MAX_HOLD_MS        30000UL

// Giới hạn an toàn cơ khí (theo mô hình statics 3 khâu & tránh chạm bàn/chân đế)
const uint8_t MIN_LIMIT[6] = {   0,  35,  20,  15,   0, CH5_SAFE_MIN };
const uint8_t MAX_LIMIT[6] = { 180, 150, 170, 170, 180, CH5_SAFE_MAX };

// Tư thế chuẩn đã cân chỉnh thực tế (HOME mới 30/12: CH0=90, CH1=97, CH2=90, CH3=95, CH4=5, CH5=105):
//   PICK_POS (1A): X=29.7cm, Y=+24.6cm (quả cao/ngang)
//   PICK_LOW (1B): X=29.7cm, Y=-4.1cm  (quả thấp, CH2=170°)
//   DROP_BACK (3): căn CH0 về 90° rồi ngửa thẳng CH3 -> 170° thả rổ sau!
const uint8_t POSE_HOME[6]       = {  90,  97,  90,  95,   5, GRIP_OPEN  };
const uint8_t POSE_PICK_POS[6]   = {  90,  80, 115,  70,   5, GRIP_OPEN  };
const uint8_t POSE_PICK_LOW[6]   = {  90,  80, 170,  65,   5, GRIP_OPEN  };
const uint8_t POSE_CARRY_HOME[6] = {  90,  97,  90,  95,   5, GRIP_CLOSE };
const uint8_t POSE_DROP_BACK[6]  = {  90,  97,  90, 170,   5, GRIP_CLOSE };

// ===================== 4. THÔNG SỐ MẠNG & AN TOÀN =====================
#define CMD_UDP_PORT        8888
#define BEACON_UDP_PORT     8889
#define PWM_FREQ            20000
#define PWM_RES             8
#define DRIVE_TIMEOUT_MS    600UL
#define BEACON_INTERVAL_MS  2000UL

WiFiUDP udpCmd;
WiFiUDP udpBeacon;
WebServer server(80);

// Trạng thái bánh xe & mạng
int curLeft  = 0;
int curRight = 0;
unsigned long lastDriveMs   = 0;
unsigned long lastBeaconMs  = 0;
unsigned long lastWifiChkMs = 0;
bool motorEnabled = true;

String lastSlaveMsg = "READY";
IPAddress laptopIp(0, 0, 0, 0);
uint16_t  laptopPort = 0;

// Trạng thái cánh tay 6-DOF
float         curAngle[6]   = { 90.0f, 97.0f, 90.0f, 95.0f, 5.0f, (float)GRIP_OPEN };
bool          chPowered[6]  = { false, false, false, false, false, false };
bool          isLocked      = false;
bool          estopFlag     = false;
volatile bool holdFlag      = false;
bool          armActive     = false;
unsigned long ch5OnSinceMs  = 0;

// -------------------- Tương thích PWM Core 2.x & 3.x --------------------
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  void pwmSetupPin(uint8_t pin) { ledcAttach(pin, PWM_FREQ, PWM_RES); }
  void pwmWritePin(uint8_t pin, uint8_t duty) { ledcWrite(pin, duty); }
#else
  int pinToCh(uint8_t pin) {
    if (pin == L_RPWM_PIN) return 0;
    if (pin == L_LPWM_PIN) return 1;
    if (pin == R_RPWM_PIN) return 2;
    return 3;
  }
  void pwmSetupPin(uint8_t pin) {
    int ch = pinToCh(pin);
    ledcSetup(ch, PWM_FREQ, PWM_RES);
    ledcAttachPin(pin, ch);
  }
  void pwmWritePin(uint8_t pin, uint8_t duty) { ledcWrite(pinToCh(pin), duty); }
#endif

// ===================== 5. ĐIỀU KHIỂN MẠNG & PHẢN HỒI =====================
void replyLaptop(const String &text) {
  if (laptopPort > 0) {
    udpCmd.beginPacket(laptopIp, laptopPort);
    udpCmd.print(text);
    udpCmd.endPacket();
  }
}

void sendArmMsg(const String &msg) {
  lastSlaveMsg = msg;
  Serial.print(F("[ARM] "));
  Serial.println(msg);
  replyLaptop("SLAVE:" + msg);
}

void sendBeacon() {
  if (WiFi.status() != WL_CONNECTED) return;
  IPAddress bcast(255, 255, 255, 255);
  String msg = "MASTER:" + WiFi.localIP().toString() + ":" + String(CMD_UDP_PORT);
  udpBeacon.beginPacket(bcast, BEACON_UDP_PORT);
  udpBeacon.print(msg);
  udpBeacon.endPacket();
}

// ===================== 6. ĐIỀU KHIỂN 2 BÁNH BTS7960 =====================
void setWheelRaw(uint8_t rpwmPin, uint8_t lpwmPin, int speed, bool invert) {
  if (invert) speed = -speed;
  if (speed > 255) speed = 255;
  if (speed < -255) speed = -255;

  if (speed > 0) {
    pwmWritePin(lpwmPin, 0);
    pwmWritePin(rpwmPin, (uint8_t)speed);
  } else if (speed < 0) {
    pwmWritePin(rpwmPin, 0);
    pwmWritePin(lpwmPin, (uint8_t)(-speed));
  } else {
    pwmWritePin(rpwmPin, 0);
    pwmWritePin(lpwmPin, 0);
  }
}

void setDrive(int left, int right) {
  curLeft = constrain(left, -255, 255);
  curRight = constrain(right, -255, 255);
  if (curLeft != 0 || curRight != 0) {
    motorEnabled = true;
    digitalWrite(MOTOR_EN_PIN, HIGH);
  }
  setWheelRaw(L_RPWM_PIN, L_LPWM_PIN, curLeft, INVERT_LEFT);
  setWheelRaw(R_RPWM_PIN, R_LPWM_PIN, curRight, INVERT_RIGHT);
  lastDriveMs = millis();
}

void stopWheels(bool disableEn) {
  curLeft = 0;
  curRight = 0;
  setWheelRaw(L_RPWM_PIN, L_LPWM_PIN, 0, false);
  setWheelRaw(R_RPWM_PIN, R_LPWM_PIN, 0, false);
  if (disableEn) {
    motorEnabled = false;
    digitalWrite(MOTOR_EN_PIN, LOW);
  }
}

// ===================== 7. ĐIỀU KHIỂN CÁNH TAY 6-DOF (PCA9685) =====================
float clampSafeAngle(uint8_t ch, float deg) {
  if (ch == CH5_GRIPPER) {
    return constrain(deg, (float)CH5_SAFE_MIN, (float)CH5_SAFE_MAX);
  }
  return constrain(deg, (float)MIN_LIMIT[ch], (float)MAX_LIMIT[ch]);
}

bool checkI2C() {
  Wire.beginTransmission(PCA_ADDR);
  return (Wire.endTransmission() == 0);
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
  sendArmMsg("OFF_OK");
}

void triggerEstopAll() {
  estopFlag = true;
  stopWheels(true);
  disableAllServos();
  sendArmMsg("ESTOP_OK");
}

// Giữ Wi-Fi, HTTP, UDP, Beacon & kiểm tra E-STOP liên tục ngay cả khi tay đang quay!
bool safetyTick() {
  server.handleClient();

  int pktLen = udpCmd.parsePacket();
  if (pktLen > 0) {
    char buf[128];
    int n = udpCmd.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      laptopIp = udpCmd.remoteIP();
      laptopPort = udpCmd.remotePort();
      String s = String(buf);
      s.trim();
      String su = s;
      su.toUpperCase();
      if (su == "ESTOP" || su == "STOP" || su == "S" ||
          su == "ARM:ESTOP" || su == "ARM:STOP" || su == "ARM:OFF" || su == "ARM:S") {
        triggerEstopAll();
        replyLaptop("OK:ESTOP");
        return false;
      } else if (su == "ARM:HOLD") {
        holdFlag = true;
      } else if (su == "PING" || su == "ARM:PING") {
        sendArmMsg(checkI2C() ? "PONG|PCA=OK" : "PONG|PCA=ERR");
      }
    }
  }

  if (Serial.available()) {
    String s = Serial.readStringUntil('\n');
    s.trim();
    s.toUpperCase();
    if (s == "S" || s == "STOP" || s == "ESTOP" || s == "OFF") {
      triggerEstopAll();
      return false;
    }
  }

  if ((curLeft != 0 || curRight != 0) && (millis() - lastDriveMs > DRIVE_TIMEOUT_MS)) {
    stopWheels(false);
  }

  if (millis() - lastBeaconMs >= BEACON_INTERVAL_MS) {
    lastBeaconMs = millis();
    sendBeacon();
  }

  if (chPowered[CH5_GRIPPER] && ch5OnSinceMs > 0) {
    if (millis() - ch5OnSinceMs >= CH5_MAX_HOLD_MS) {
      setChannelOff(CH5_GRIPPER);
      sendArmMsg("WARN:CH5_COOL");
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
    unsigned long t0 = millis();
    while (millis() - t0 < 350) {
      if (!safetyTick()) return false;
      delay(15);
    }
    return true;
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
    unsigned long t0 = millis();
    while (millis() - t0 < CH5_SETTLE_MS) {
      if (!safetyTick()) return false;
      delay(15);
    }
    setChannelOff(CH5_GRIPPER);
  }
  return true;
}

bool movePoseSeq(const uint8_t target[6], const uint8_t order[6], bool coolCh5) {
  for (uint8_t i = 0; i < 6; i++) {
    uint8_t ch = order[i];
    if (fabs((float)target[ch] - curAngle[ch]) < 0.8f && chPowered[ch]) continue;
    if (!moveOneJointSlow(ch, (float)target[ch], coolCh5)) return false;
    unsigned long t0 = millis();
    while (millis() - t0 < 160) {
      if (!safetyTick()) return false;
      delay(15);
    }
  }
  return true;
}

bool waitSafe(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (!safetyTick()) return false;
    delay(15);
  }
  return true;
}

bool lockToHome() {
  estopFlag = false;
  sendArmMsg("BUSY:HOME");
  const uint8_t order[6] = {
    CH4_WRIST_ROLL, CH3_WRIST_PITCH, CH2_ELBOW_PITCH,
    CH1_SHOULDER_PITCH, CH0_BASE_YAW, CH5_GRIPPER
  };
  for (uint8_t i = 0; i < 6; i++) {
    uint8_t ch = order[i];
    if (!moveOneJointSlow(ch, (float)POSE_HOME[ch], (ch == CH5_GRIPPER))) return false;
    if (!waitSafe(180)) return false;
  }
  isLocked = true;
  sendArmMsg("DONE:HOME");
  return true;
}

bool doPickOnly() {
  if (!isLocked && !lockToHome()) return false;
  estopFlag = false;
  sendArmMsg("BUSY:PICK");
  const uint8_t toReach[6] = { CH0_BASE_YAW, CH1_SHOULDER_PITCH, CH2_ELBOW_PITCH, CH3_WRIST_PITCH, CH4_WRIST_ROLL, CH5_GRIPPER };
  if (!movePoseSeq(POSE_PICK_POS, toReach, true)) return false;
  if (!waitSafe(220)) return false;
  if (!moveOneJointSlow(CH5_GRIPPER, (float)GRIP_CLOSE, !CH5_HOLD_DURING_CARRY)) return false;
  if (!waitSafe(150)) return false;
  sendArmMsg("DONE:PICK");
  return true;
}

bool doPickLowOnly() {
  if (!isLocked && !lockToHome()) return false;
  estopFlag = false;
  sendArmMsg("BUSY:PICK_LOW");
  const uint8_t toReach[6] = { CH0_BASE_YAW, CH1_SHOULDER_PITCH, CH2_ELBOW_PITCH, CH3_WRIST_PITCH, CH4_WRIST_ROLL, CH5_GRIPPER };
  if (!movePoseSeq(POSE_PICK_LOW, toReach, true)) return false;
  if (!waitSafe(220)) return false;
  if (!moveOneJointSlow(CH5_GRIPPER, (float)GRIP_CLOSE, !CH5_HOLD_DURING_CARRY)) return false;
  if (!waitSafe(150)) return false;
  sendArmMsg("DONE:PICK_LOW");
  return true;
}

bool doCarryHome() {
  if (!isLocked && !lockToHome()) return false;
  estopFlag = false;
  sendArmMsg("BUSY:CARRY");
  if (chPowered[CH5_GRIPPER]) ch5OnSinceMs = millis();
  // Nâng CH1 (vai 25kg) trước để giảm tay đòn & mô-men đỉnh cho CH2 (MG996R)
  const uint8_t toHome[6] = { CH1_SHOULDER_PITCH, CH2_ELBOW_PITCH, CH3_WRIST_PITCH, CH4_WRIST_ROLL, CH0_BASE_YAW, CH5_GRIPPER };
  if (!movePoseSeq(POSE_CARRY_HOME, toHome, !CH5_HOLD_DURING_CARRY)) return false;
  sendArmMsg("DONE:CARRY");
  return true;
}

bool doDropOnly() {
  if (!isLocked && !lockToHome()) return false;
  estopFlag = false;
  sendArmMsg("BUSY:DROP");
  if (chPowered[CH5_GRIPPER]) ch5OnSinceMs = millis();
  const uint8_t toHome[6] = { CH1_SHOULDER_PITCH, CH2_ELBOW_PITCH, CH3_WRIST_PITCH, CH4_WRIST_ROLL, CH0_BASE_YAW, CH5_GRIPPER };

  if (!movePoseSeq(POSE_CARRY_HOME, toHome, !CH5_HOLD_DURING_CARRY)) return false;
  if (!waitSafe(180)) return false;
  if (!moveOneJointSlow(CH3_WRIST_PITCH, (float)POSE_DROP_BACK[CH3_WRIST_PITCH], false)) return false;
  if (!waitSafe(200)) return false;
  if (!moveOneJointSlow(CH5_GRIPPER, (float)GRIP_OPEN, true)) return false;
  if (!waitSafe(220)) return false;
  if (!moveOneJointSlow(CH3_WRIST_PITCH, (float)POSE_HOME[CH3_WRIST_PITCH], true)) return false;
  sendArmMsg("DONE:DROP");
  return true;
}

void doAutoCycle() {
  sendArmMsg("BUSY:AUTO");
  if (!doPickOnly()) return;
  if (!waitSafe(300)) return;
  if (!doDropOnly()) return;
  if (!waitSafe(450)) return;
  disableAllServos();
  sendArmMsg("DONE:AUTO");
}

void doAutoLowCycle() {
  sendArmMsg("BUSY:AUTO_LOW");
  if (!doPickLowOnly()) return;
  if (!waitSafe(300)) return;
  if (!doDropOnly()) return;
  if (!waitSafe(450)) return;
  disableAllServos();
  sendArmMsg("DONE:AUTO_LOW");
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

// 5 khớp CH0..CH4 cùng xuất phát và cùng tới nơi, chạy êm đầu cuối (kẹp CH5 vẫn dùng lệnh J)
#define MOVE_ALL_MAX_DPS 60
void moveAllJoints(const int goalIn[5], int dps) {
  dps = constrain(dps, 5, MOVE_ALL_MAX_DPS);
  float a0[5], goal[5], diff = 0;
  for (uint8_t c = 0; c < 5; c++) {
    goal[c] = clampSafeAngle(c, (float)goalIn[c]);
    a0[c] = curAngle[c];
    diff = max(diff, (float)fabs(goal[c] - a0[c]));
  }
  unsigned long durMs = max(100UL, (unsigned long)(diff / dps * 1000.0f));
  unsigned long t0 = millis();
  holdFlag = false;
  while (true) {
    if (!safetyTick()) return;            // dừng khẩn cấp: servo đã bị ngắt
    if (holdFlag) break;
    float t = min(1.0f, (float)(millis() - t0) / durMs);
    float ease = t * t * (3.0f - 2.0f * t);
    for (uint8_t c = 0; c < 5; c++) {
      curAngle[c] = a0[c] + (goal[c] - a0[c]) * ease;
      writeServoRaw(c, curAngle[c]);
    }
    if (t >= 1.0f) break;
    delay(12);
  }
  holdFlag = false;
  sendArmMsg(getPoseStr());
}

void handleArmCommand(String armCmd) {
  armCmd.trim();
  if (armCmd.length() == 0) return;

  String upper = armCmd;
  upper.toUpperCase();

  armActive = true;
  if (upper == "S" || upper == "STOP" || upper == "ESTOP" || upper == "OFF") {
    estopFlag = true;
    disableAllServos();
    sendArmMsg("ESTOP_OK");
  } else if (upper.startsWith("OFF ")) {
    int ch = upper.substring(4).toInt();
    if (ch >= 0 && ch <= 5) {
      setChannelOff((uint8_t)ch);
      sendArmMsg("COOL:CH" + String(ch));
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
    stopWheels(false);
    doAutoCycle();
  } else if (upper == "AUTO_LOW") {
    stopWheels(false);
    doAutoLowCycle();
  } else if (upper == "PING") {
    sendArmMsg(checkI2C() ? "PONG|PCA=OK" : "PONG|PCA=ERR");
  } else if (upper == "M?") {
    sendArmMsg("MV:1");
  } else if (upper == "HOLD") {
    sendArmMsg(getPoseStr());
  } else if (upper.startsWith("M ")) {
    int g[5], v = 0;
    if (sscanf(upper.c_str() + 2, "%d %d %d %d %d %d", &g[0], &g[1], &g[2], &g[3], &g[4], &v) != 6) {
      sendArmMsg("ERR:M_FMT");
    } else if (!isLocked || estopFlag) {
      sendArmMsg("ERR:CAN_HOME");         // chưa về HOME thì không tự quay
    } else {
      moveAllJoints(g, v);
    }
  } else if (upper == "?" || upper == "STATUS") {
    sendArmMsg(getPoseStr());
  } else if (upper.startsWith("J")) {
    int ch = -1, deg = -1;
    if (sscanf(upper.c_str() + 1, "%d %d", &ch, &deg) == 2 && ch >= 0 && ch <= 5) {
      if (!isLocked && !lockToHome()) { armActive = false; return; }
      estopFlag = false;
      bool autoCool = false;
      if (ch == CH5_GRIPPER) {
        autoCool = (deg <= GRIP_OPEN + 5) ? true : !CH5_HOLD_DURING_CARRY;
      }
      moveOneJointSlow((uint8_t)ch, (float)deg, autoCool);
      if (ch == CH5_GRIPPER && !autoCool && chPowered[CH5_GRIPPER]) {
        ch5OnSinceMs = millis();
      }
      sendArmMsg(getPoseStr());
    } else {
      sendArmMsg("ERR:J_FMT");
    }
  } else {
    sendArmMsg("ERR:UNKNOWN:" + armCmd);
  }
  armActive = false;
}

// ===================== 8. XỬ LÝ LỆNH CHUNG (UDP / HTTP / SERIAL) =====================
String handleCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return "EMPTY";

  String upper = cmd;
  upper.toUpperCase();

  if (upper.startsWith("DRIVE:")) {
    int l = 0, r = 0;
    if (sscanf(cmd.c_str() + 6, "%d,%d", &l, &r) == 2) {
      setDrive(l, r);
      return "OK:DRIVE:" + String(curLeft) + "," + String(curRight);
    }
    return "ERR:DRIVE_FMT";
  }

  if (upper == "STOP") {
    stopWheels(false);
    return "OK:STOP";
  }

  if (upper == "ESTOP") {
    triggerEstopAll();
    return "OK:ESTOP";
  }

  if (upper.startsWith("ARM:")) {
    String armCmd = cmd.substring(4);
    armCmd.trim();
    if (armCmd.length() > 0) {
      handleArmCommand(armCmd);
      return "OK:ARM:" + armCmd;
    }
    return "ERR:ARM_EMPTY";
  }

  if (upper == "PING" || upper == "STATUS") {
    return "PONG|IP=" + WiFi.localIP().toString() +
           "|L=" + String(curLeft) +
           "|R=" + String(curRight) +
           "|RSSI=" + String(WiFi.RSSI()) +
           "|PCA=" + (checkI2C() ? "OK" : "ERR") +
           "|ARM=" + lastSlaveMsg;
  }

  // Cho phép gõ trực tiếp lệnh cánh tay trên Serial Monitor
  if (upper == "HOME" || upper == "START" || upper == "PICK" || upper == "PICK_LOW" ||
      upper == "CARRY" || upper == "DROP" || upper == "AUTO" || upper == "AUTO_LOW" ||
      upper == "R" || upper == "OFF" || upper == "?" || upper.startsWith("J")) {
    handleArmCommand(upper);
    return "OK:ARM:" + upper;
  }

  return "ERR:UNKNOWN:" + cmd;
}

void setupHttp() {
  server.on("/", []() {
    String html = "<h3>ESP32-S3 #1 ALL-IN-ONE (2 BTS7960 + PCA9685 6-DOF)</h3>";
    html += "<p>IP: " + WiFi.localIP().toString() + " | RSSI: " + String(WiFi.RSSI()) + "</p>";
    html += "<p>Wheel L/R: " + String(curLeft) + " / " + String(curRight) + "</p>";
    html += "<p>PCA9685: " + String(checkI2C() ? "OK" : "ERR") + " | Last Arm: " + lastSlaveMsg + "</p>";
    server.send(200, "text/html", html);
  });
  server.on("/status", []() {
    String j = "{\"role\":\"MASTER\",\"ip\":\"" + WiFi.localIP().toString() +
               "\",\"rssi\":" + String(WiFi.RSSI()) +
               ",\"left\":" + String(curLeft) +
               ",\"right\":" + String(curRight) +
               ",\"en\":" + String(motorEnabled ? "true" : "false") +
               ",\"pca\":\"" + String(checkI2C() ? "OK" : "ERR") +
               "\",\"arm\":\"" + lastSlaveMsg + "\"}";
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "application/json", j);
  });
  server.on("/cmd", []() {
    String c = server.arg("c");
    String res = handleCommand(c);
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.send(200, "text/plain", res);
  });
  server.begin();
}

void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print(F("[WIFI] Dang ket noi toi "));
  Serial.println(WIFI_SSID);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) {
    delay(300);
    Serial.print('.');
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("\n[WIFI OK] IP = "));
    Serial.println(WiFi.localIP());
  } else {
    Serial.println(F("\n[WIFI WARN] Chua ket noi duoc hotspot, se tu thu lai..."));
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(30);
  delay(300);

  // 1. Khởi tạo BTS7960 (dừng tuyệt đối khi cấp nguồn)
  pinMode(MOTOR_EN_PIN, OUTPUT);
  digitalWrite(MOTOR_EN_PIN, HIGH);
  pwmSetupPin(L_RPWM_PIN);
  pwmSetupPin(L_LPWM_PIN);
  pwmSetupPin(R_RPWM_PIN);
  pwmSetupPin(R_LPWM_PIN);
  stopWheels(false);

  // 2. Khởi tạo PCA9685 trực tiếp trên S3 #1 (SDA=IO8, SCL=IO9)
  Wire.begin(I2C_SDA, I2C_SCL);
  pwm.begin();
  pwm.setPWMFreq(50);
  delay(20);
  disableAllServos();

  // 3. Kết nối Wi-Fi & mở UDP/HTTP
  connectWiFi();
  udpCmd.begin(CMD_UDP_PORT);
  udpBeacon.begin(BEACON_UDP_PORT);
  setupHttp();

  if (checkI2C()) {
    sendArmMsg("SLAVE_READY|PCA=OK");
  } else {
    sendArmMsg("SLAVE_READY|PCA=ERR");
  }

  Serial.println(F("[ALL-IN-ONE READY] 2 BTS7960 (IO4/5/7/15) + PCA9685 (SDA=8, SCL=9)"));
  Serial.println(F("[TEST] DRIVE:100,100 | STOP | HOME | PICK | PICK_LOW | AUTO | AUTO_LOW | ESTOP | PING"));
}

void loop() {
  server.handleClient();

  // 1. Nhận lệnh UDP từ Laptop
  int pktLen = udpCmd.parsePacket();
  if (pktLen > 0) {
    char buf[128];
    int n = udpCmd.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      laptopIp = udpCmd.remoteIP();
      laptopPort = udpCmd.remotePort();
      String res = handleCommand(String(buf));
      replyLaptop(res);
    }
  }

  // 2. Nhận lệnh trực tiếp từ Serial Monitor (115200)
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    Serial.println(handleCommand(line));
  }

  // 3. Bảo vệ quá thời gian giữ lực CH5 (30s)
  if (chPowered[CH5_GRIPPER] && ch5OnSinceMs > 0) {
    if (millis() - ch5OnSinceMs >= CH5_MAX_HOLD_MS) {
      setChannelOff(CH5_GRIPPER);
      sendArmMsg("WARN:CH5_COOL");
    }
  }

  // 4. An toàn: tự dừng bánh nếu mất lệnh lái quá DRIVE_TIMEOUT_MS
  if ((curLeft != 0 || curRight != 0) && (millis() - lastDriveMs > DRIVE_TIMEOUT_MS)) {
    stopWheels(false);
    Serial.println(F("[SAFE] Qua 600ms khong co lenh -> tu dung banh xe!"));
  }

  // 5. Gửi beacon mỗi 2s để Dashboard tự phát hiện IP của Master
  if (millis() - lastBeaconMs >= BEACON_INTERVAL_MS) {
    lastBeaconMs = millis();
    sendBeacon();
  }

  // 6. Tự kết nối lại Wi-Fi nếu rớt mạng
  if (WiFi.status() != WL_CONNECTED && millis() - lastWifiChkMs >= 5000) {
    lastWifiChkMs = millis();
    stopWheels(false);
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.println(F("[WIFI] Thu ket noi lai..."));
  }
}
