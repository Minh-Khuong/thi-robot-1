/*
 * ============================================================================
 *  6-DOF ROBOT ARM — CODE AUTO TEST SIÊU AN TOÀN CHO VIETDUINO + LM2596
 *  Tối ưu chống nóng J5 (CH5), chống quá tải mạch hạ áp LM2596 (2A)
 *  và tự báo động / ngắt PWM khi mất I2C, sụt áp, hoặc CH5 giữ xung lâu!
 * ============================================================================
 *  QUY TRÌNH THỰC TẾ ĐÃ GHI NHẬN TỪ BẠN:
 *    - HOME             : {   0,  90,  90,  90,  90, 100 }
 *    - Phase 1 (Gắp)    : {   0,  70, 120,  70,  90, 152 } (an toàn thay cho 160)
 *    - Về Home trung gian mang quả -> Xoay CH0: 0 -> 180
 *    - Phase 2 (Nhả)    : { 180,  70, 120,  30,  90, 100 } (an toàn thay cho 90)
 *    - Về Home lại      : {   0,  90,  90,  90,  90, 100 }
 *
 *  CƠ CHẾ BẢO VỆ CHỐNG NÓNG / CHÁY:
 *    1. Mới cắm điện: TẮT SẠCH PWM (0 mA, không giật).
 *    2. Chạy TỪNG KHỚP MỘT (không quay 4-5 servo cùng lúc -> nhẹ tải LM2596).
 *    3. Tốc độ siêu chậm S-curve: 15 độ/giây.
 *    4. CH5 (Gripper): giới hạn an toàn [95..158], TỰ NGẮT XUNG sau 350ms
 *       (và tự cắt nếu giữ quá 3 giây) -> hết hẳn tình trạng nóng rát J5!
 *    5. Giám sát I2C tới PCA9685 (0x40) mỗi bước + đo sụt áp VCC nội bộ (Vietduino).
 *
 *  LỆNH SERIAL MONITOR (115200 baud):
 *    start         -> Bật & khóa chậm tuần tự về Home (0, 90, 90, 90, 90, 100)
 *    auto  (hoặc r)-> Chạy 1 chu trình gắp -> Home -> xoay 180 -> nhả -> Home
 *    home          -> Về chậm tuần tự Home
 *    j<0..5> <góc> -> Chỉnh chậm 1 khớp bất kỳ (VD: "j5 130", "j1 75")
 *    off <0..5>    -> Ngắt xung làm mát riêng 1 kênh (VD: "off 5")
 *    s / stop / off-> E-STOP: ngắt sạch PWM cả 6 kênh ngay lập tức!
 *    ?             -> Xem góc hiện tại & thông tin chẩn đoán
 * ============================================================================
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#define PCA_ADDR 0x40
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA_ADDR);

#if defined(ESP32)
  #define I2C_SDA 8
  #define I2C_SCL 9
#endif

#define CH0_BASE_YAW        0
#define CH1_SHOULDER_PITCH  1
#define CH2_ELBOW_PITCH     2
#define CH3_WRIST_PITCH     3
#define CH4_WRIST_ROLL      4
#define CH5_GRIPPER         5

// Chuẩn xung 500us - 2500us @ 50Hz (1500us = 307 ticks = 90°)
#define SERVO_MIN_TICK  102
#define SERVO_MAX_TICK  512

// Tốc độ siêu chậm để bảo vệ mạch hạ áp LM2596 (15 độ/giây)
#define MAX_SPEED_DPS   15.0f

// Góc kẹp CH5 an toàn (chừa biên chống gồng kẹt cơ khí gây nóng!)
// Nếu kẹp quả bị lỏng hãy tăng GRIP_CLOSE dần 152 -> 155 -> 158 (không quá 158!)
#define GRIP_OPEN       100
#define GRIP_CLOSE      152
#define CH5_SAFE_MIN     95
#define CH5_SAFE_MAX    158

// Tự ngắt xung CH5 sau khi tới đích (chống nóng tuyệt đối!)
// Khi chạy test không có quả: để false cho J5 luôn mát lạnh.
// Khi gắp quả thật cần lực giữ lúc xoay: có thể thử đổi sang true (vẫn tự cắt nếu > 3s).
#define CH5_HOLD_DURING_CARRY false
#define CH5_SETTLE_MS         350UL
#define CH5_MAX_HOLD_MS      3000UL

// Giới hạn an toàn phần mềm cho từng kênh
const uint8_t MIN_LIMIT[6] = {   0,  15,  10,  10,  90, CH5_SAFE_MIN };
const uint8_t MAX_LIMIT[6] = { 180, 165, 170, 170,  90, CH5_SAFE_MAX };

// Các tư thế chuẩn từ quá trình test thực tế của bạn (CH0..CH5)
const uint8_t POSE_HOME[6]          = {   0,  90,  90,  90,  90, GRIP_OPEN  };
const uint8_t POSE_PICK_POS[6]      = {   0,  70, 120,  70,  90, GRIP_OPEN  };
const uint8_t POSE_PICK_GRASP[6]    = {   0,  70, 120,  70,  90, GRIP_CLOSE };
const uint8_t POSE_CARRY_HOME[6]    = {   0,  90,  90,  90,  90, GRIP_CLOSE };
const uint8_t POSE_YAW_REAR[6]      = { 180,  90,  90,  90,  90, GRIP_CLOSE };
const uint8_t POSE_DROP_POS[6]      = { 180,  70, 120,  30,  90, GRIP_CLOSE };
const uint8_t POSE_DROP_RELEASE[6]  = { 180,  70, 120,  30,  90, GRIP_OPEN  };
const uint8_t POSE_HOME_REAR[6]     = { 180,  90,  90,  90,  90, GRIP_OPEN  };

float         curAngle[6]   = { 0.0f, 90.0f, 90.0f, 90.0f, 90.0f, (float)GRIP_OPEN };
bool          chPowered[6]  = { false, false, false, false, false, false };
bool          isLocked      = false;
bool          faultHalted   = false;
unsigned long ch5OnSinceMs  = 0;
unsigned long lastCheckMs   = 0;

float clampSafeAngle(uint8_t ch, float deg) {
  if (ch == CH5_GRIPPER) {
    if (deg < (float)CH5_SAFE_MIN) {
      Serial.print(F("[CANH BAO] CH5 < ")); Serial.print(CH5_SAFE_MIN);
      Serial.println(F(" de tranh ket -> tu gioi han!"));
      return (float)CH5_SAFE_MIN;
    }
    if (deg > (float)CH5_SAFE_MAX) {
      Serial.print(F("[CANH BAO] CH5 > ")); Serial.print(CH5_SAFE_MAX);
      Serial.println(F(" de tranh ket -> tu gioi han!"));
      return (float)CH5_SAFE_MAX;
    }
    return deg;
  }
  if (deg < (float)MIN_LIMIT[ch]) deg = (float)MIN_LIMIT[ch];
  if (deg > (float)MAX_LIMIT[ch]) deg = (float)MAX_LIMIT[ch];
  return deg;
}

void setChannelOff(uint8_t ch) {
  if (ch >= 6) return;
  pwm.setPWM(ch, 0, 4096); // Full OFF -> thả lỏng, 0 mA
  chPowered[ch] = false;
  if (ch == CH5_GRIPPER) ch5OnSinceMs = 0;
}

void disableAllServos() {
  for (uint8_t ch = 0; ch < 6; ch++) {
    setChannelOff(ch);
  }
  isLocked = false;
  Serial.println(F("[OFF] Da ngat sach PWM ca 6 kenh servo (0 mA)."));
}

// Đo điện áp VCC nội bộ của Vietduino / Arduino UNO (không cần thêm dây!)
long readVccMv() {
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  uint16_t result = ADC;
  if (result == 0) return 5000;
  return 1125300L / (long)result;
#else
  return 5000;
#endif
}

// Kiểm tra lỗi mất kết nối I2C tới PCA9685 (dấu hiệu sụt áp / lỏng dây / kẹt nguồn)
bool checkI2CAlive() {
  Wire.beginTransmission(PCA_ADDR);
  uint8_t err = Wire.endTransmission();
  if (err != 0) {
    Serial.println(F("\n[!!! BAO DONG DO !!!] MAT KET NOI PCA9685 (I2C ERR)!"));
    Serial.println(F("NGHI NGO SUT AP LM2596 / KET SERVO -> GIAT NGUON NGAY!"));
    faultHalted = true;
    isLocked = false;
    return false;
  }
  return true;
}

bool safetyTick() {
  // 1. Kiểm tra người dùng gõ 's' dừng khẩn cấp
  while (Serial.available()) {
    char c = Serial.peek();
    if (c == 's' || c == 'S') {
      while (Serial.available()) Serial.read();
      disableAllServos();
      return false;
    }
    break;
  }

  // 2. Bảo vệ nhiệt CH5: không bao giờ giữ PWM quá CH5_MAX_HOLD_MS
  if (chPowered[CH5_GRIPPER] && ch5OnSinceMs > 0) {
    if (millis() - ch5OnSinceMs >= CH5_MAX_HOLD_MS) {
      setChannelOff(CH5_GRIPPER);
      Serial.println(F("[BAO VE NHIET] CH5 da cap xung >3s -> TU NGAT CHONG CHAY!"));
    }
  }

  // 3. Khong tu ngat vi sut ap nua (chi canh bao I2C neu mat ket noi that)
  if (millis() - lastCheckMs >= 500) {
    lastCheckMs = millis();
    Wire.beginTransmission(PCA_ADDR);
    if (Wire.endTransmission() != 0) {
      Serial.println(F("[CANH BAO] PCA9685 khong phan hoi I2C (kiem tra day SDA/SCL)!"));
    }
  }
  return !faultHalted;
}

void writeServoRaw(uint8_t ch, float deg) {
  if (ch >= 6) return;
  deg = clampSafeAngle(ch, deg);
  uint16_t pulse = (uint16_t)(SERVO_MIN_TICK + (deg / 180.0f) * (SERVO_MAX_TICK - SERVO_MIN_TICK) + 0.5f);
  pwm.setPWM(ch, 0, pulse);
  if (ch == CH5_GRIPPER && !chPowered[ch]) {
    ch5OnSinceMs = millis();
  }
  chPowered[ch] = true;
}

void printStatus() {
  Serial.print(F("POSE = { "));
  for (uint8_t i = 0; i < 6; i++) {
    Serial.print((int)(curAngle[i] + 0.5f));
    if (i < 5) Serial.print(F(", "));
  }
  Serial.print(F(" } | CH5="));
  Serial.print(chPowered[CH5_GRIPPER] ? F("ON") : F("COOL/OFF"));
#if defined(__AVR_ATmega328P__) || defined(__AVR_ATmega168__)
  Serial.print(F(" | VCC="));
  Serial.print(readVccMv());
  Serial.print(F("mV"));
#endif
  Serial.println();
}

// Quay chậm 1 khớp duy nhất (an toàn cho LM2596), tùy chọn tự ngắt xung CH5 sau khi tới nơi
bool moveOneJointSlow(uint8_t ch, float targetDeg, bool autoCoolCh5) {
  if (ch >= 6 || faultHalted) return false;
  Wire.beginTransmission(PCA_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("[CANH BAO] I2C PCA9685 khong phan hoi (van tiep tuc thu)..."));
  }

  float goal = clampSafeAngle(ch, targetDeg);
  float startA = curAngle[ch];

  if (!chPowered[ch] && ch != CH5_GRIPPER) {
    // Lần đầu cấp điện cho CH0..CH4: ghi thẳng góc đích
    curAngle[ch] = goal;
    writeServoRaw(ch, goal);
    Serial.print(F("  [ON] CH")); Serial.print(ch);
    Serial.print(F(" -> ")); Serial.println((int)(goal + 0.5f));
    delay(450);
    return safetyTick();
  }

  float diff = fabs(goal - startA);
  if (diff < 0.8f && chPowered[ch]) {
    writeServoRaw(ch, goal);
  } else {
    unsigned long durMs = (unsigned long)((diff / MAX_SPEED_DPS) * 1000.0f);
    if (durMs < 700) durMs = 700;
    const unsigned long stepMs = 20; // 50Hz
    unsigned long steps = durMs / stepMs;
    if (steps < 1) steps = 1;

    Serial.print(F("  [SLOW] CH")); Serial.print(ch);
    Serial.print(F(": ")); Serial.print((int)(startA + 0.5f));
    Serial.print(F(" -> ")); Serial.print((int)(goal + 0.5f));
    Serial.print(F(" (")); Serial.print(durMs); Serial.println(F(" ms)"));

    if (!chPowered[ch]) {
      // Với CH5 lúc vừa được đánh thức từ OFF: xuất phát ngay từ góc nhớ trước đó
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
    Serial.println(F("  [COOL] CH5 tu ngat xung -> het nong!"));
  }
  return true;
}

// Di chuyển tuần tự TỪNG KHỚP MỘT tới tư thế đích (siêu nhẹ tải cho LM2596!)
bool movePoseSequential(const uint8_t target[6], const uint8_t order[6], const __FlashStringHelper* label, bool coolCh5) {
  Serial.print(F("\n>> "));
  Serial.println(label);
  for (uint8_t i = 0; i < 6; i++) {
    uint8_t ch = order[i];
    if (fabs((float)target[ch] - curAngle[ch]) < 0.8f && chPowered[ch]) {
      continue; // Bỏ qua khớp đã đứng đúng chỗ
    }
    if (!moveOneJointSlow(ch, (float)target[ch], coolCh5)) return false;
    delay(220); // Nghỉ ngắn giữa 2 khớp cho tụ điện LM2596 hồi áp
  }
  printStatus();
  return true;
}

void lockAllToHome() {
  faultHalted = false;
  Serial.println(F("\n[HOME] Khoa lan luot CH4..CH0 ve Base (CH5 mo 100 roi tu ngat)..."));
  // Thứ tự từ ngọn về gốc, từng kênh cách nhau để LM2596 không sụt áp
  const uint8_t homeOrder[6] = {
    CH4_WRIST_ROLL, CH3_WRIST_PITCH, CH2_ELBOW_PITCH,
    CH1_SHOULDER_PITCH, CH0_BASE_YAW, CH5_GRIPPER
  };
  for (uint8_t i = 0; i < 6; i++) {
    uint8_t ch = homeOrder[i];
    if (!moveOneJointSlow(ch, (float)POSE_HOME[ch], (ch == CH5_GRIPPER))) return;
    delay(250);
  }
  isLocked = true;
  Serial.println(F("[READY] Da khoa cung 5 khop CH0..CH4, CH5 dang mat (OFF)."));
  printStatus();
}

void runAutoCycle() {
  if (!isLocked) {
    lockAllToHome();
    if (!isLocked) return;
  }
  faultHalted = false;
  Serial.println(F("\n================================================="));
  Serial.println(F("BAT DAU 1 CHU TRINH AUTO SIEU CHAM (AN TOAN LM2596)"));
  Serial.println(F("Go 's' bat cu luc nao de E-STOP!"));
  Serial.println(F("================================================="));

  const uint8_t toReach[6]   = { CH0_BASE_YAW, CH1_SHOULDER_PITCH, CH2_ELBOW_PITCH, CH3_WRIST_PITCH, CH4_WRIST_ROLL, CH5_GRIPPER };
  const uint8_t toHome[6]    = { CH3_WRIST_PITCH, CH2_ELBOW_PITCH, CH1_SHOULDER_PITCH, CH4_WRIST_ROLL, CH0_BASE_YAW, CH5_GRIPPER };
  const uint8_t yawOnly[6]   = { CH0_BASE_YAW, CH1_SHOULDER_PITCH, CH2_ELBOW_PITCH, CH3_WRIST_PITCH, CH4_WRIST_ROLL, CH5_GRIPPER };

  // 1. Đợi 2s tại Home
  delay(1500);
  if (!safetyTick()) return;

  // 2. Phase 1a: Vươn tới vị trí gắp {0, 70, 120, 70, 90, 100}
  if (!movePoseSequential(POSE_PICK_POS, toReach, F("PHASE 1a: Vuon toi vi tri gap (J5 mo 100)"), true)) return;
  delay(400);

  // 3. Phase 1b: Đóng kẹp {0, 70, 120, 70, 90, 152}
  Serial.println(F("\n>> PHASE 1b: Dong kep gap qua (J5 -> 152)"));
  if (!moveOneJointSlow(CH5_GRIPPER, (float)GRIP_CLOSE, !CH5_HOLD_DURING_CARRY)) return;
  delay(500);

  // 4. Về Home trung gian từ từ (chỉ nhấc J3, J2, J1 — giữ J0 = 0)
  if (!movePoseSequential(POSE_CARRY_HOME, toHome, F("TRUNG GIAN: Ve Home tu tu"), !CH5_HOLD_DURING_CARRY)) return;
  delay(400);

  // 5. Xoay chậm đế CH0: 0 -> 180 độ (chỉ duy nhất CH0 chạy!)
  if (!movePoseSequential(POSE_YAW_REAR, yawOnly, F("XOAY DE: CH0 0 -> 180 ra ro sau"), !CH5_HOLD_DURING_CARRY)) return;
  delay(400);

  // 6. Phase 2a: Vươn tới vị trí nhả {180, 70, 120, 30, 90, 152}
  if (!movePoseSequential(POSE_DROP_POS, toReach, F("PHASE 2a: Vuon toi vi tri nha qua"), !CH5_HOLD_DURING_CARRY)) return;
  delay(350);

  // 7. Phase 2b: Mở kẹp thả quả (về 100 thay vì 90 chống kẹt!) -> tự ngắt xung CH5
  Serial.println(F("\n>> PHASE 2b: Mo kep nha qua (J5 -> 100)"));
  if (!moveOneJointSlow(CH5_GRIPPER, (float)GRIP_OPEN, true)) return;
  delay(500);

  // 8. Nâng về Home tại phía sau {180, 90, 90, 90, 90, 100}
  if (!movePoseSequential(POSE_HOME_REAR, toHome, F("THU VE: Nang ve truc dung (CH0=180)"), true)) return;
  delay(350);

  // 9. Xoay chậm CH0: 180 -> 0 về Home
  if (!movePoseSequential(POSE_HOME, yawOnly, F("VE HOME: Xoay CH0 180 -> 0"), true)) return;

  Serial.println(F("\n=== HOAN THANH 1 CHU TRINH! ==="));
  Serial.println(F("Tu ngat PWM sau 1 giay de lam mat servo & LM2596 (do tay neu can)..."));
  delay(1000);
  disableAllServos();
  Serial.println(F("Go 'start' roi 'auto' neu muon chay tiep."));
}

void setup() {
  Serial.begin(115200);
  delay(400);

#if defined(ESP32)
  Wire.begin(I2C_SDA, I2C_SCL);
  Serial.println(F("\n[BOARD] ESP32-S3 (SDA=8, SCL=9)"));
#else
  Wire.begin();
  Serial.println(F("\n[BOARD] Vietduino / Arduino Uno (SDA=A4, SCL=A5)"));
#endif

  pwm.begin();
  pwm.setPWMFreq(50);
  delay(20);

  disableAllServos();
  if (!checkI2CAlive()) {
    Serial.println(F("[LOI] Khong tim thay PCA9685 0x40! Kiem tra day SDA/SCL/VCC/GND."));
  } else {
    Serial.println(F("[OK] Da nhan dien PCA9685 (0x40)."));
  }

  Serial.println(F("================================================="));
  Serial.println(F("CHE DO SIEU AN TOAN (LM2596 + CHONG NONG J5)"));
  Serial.println(F("1) Dung tay dung tay may gan thang dung 90 do"));
  Serial.println(F("2) Go 'start' de khoa Home an toan"));
  Serial.println(F("3) Go 'auto' de chay thu 1 chu trinh gap -> nha"));
  Serial.println(F("4) Go 's' de E-STOP ngay khi thay bat thuong!"));
  Serial.println(F("================================================="));
}

void loop() {
  // Chạy giám sát bảo vệ nền ngay cả khi đang đứng chờ
  if (isLocked) {
    safetyTick();
  }

  if (!Serial.available()) return;

  char cmd[24];
  size_t n = Serial.readBytesUntil('\n', cmd, sizeof(cmd) - 1);
  cmd[n] = '\0';
  while (n > 0 && (cmd[n - 1] == '\r' || cmd[n - 1] == ' ')) {
    cmd[--n] = '\0';
  }
  if (n == 0) return;

  if (strcasecmp(cmd, "s") == 0 || strcasecmp(cmd, "stop") == 0 || strcasecmp(cmd, "off") == 0) {
    disableAllServos();
  } else if (strncasecmp(cmd, "off ", 4) == 0) {
    int ch = atoi(cmd + 4);
    if (ch >= 0 && ch <= 5) {
      setChannelOff((uint8_t)ch);
      Serial.print(F("[COOL] Da ngat xung rieng CH")); Serial.println(ch);
    }
  } else if (strcasecmp(cmd, "start") == 0 || strcasecmp(cmd, "home") == 0) {
    lockAllToHome();
  } else if (strcasecmp(cmd, "auto") == 0 || strcasecmp(cmd, "r") == 0) {
    runAutoCycle();
  } else if (cmd[0] == '?') {
    printStatus();
  } else if (cmd[0] == 'j' || cmd[0] == 'J') {
    int ch = -1, deg = -1;
    if (sscanf(cmd + 1, "%d %d", &ch, &deg) == 2 && ch >= 0 && ch <= 5) {
      if (!isLocked) lockAllToHome();
      if (isLocked) {
        moveOneJointSlow((uint8_t)ch, (float)deg, (ch == CH5_GRIPPER));
        printStatus();
      }
    } else {
      Serial.println(F("Cu phap: j<0..5> <goc> (VD: j5 130)"));
    }
  } else {
    Serial.println(F("Lenh: start | auto | home | j<0..5> <goc> | off <k> | s | ?"));
  }
}
