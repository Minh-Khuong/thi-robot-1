/*
 * ============================================================================
 *  ESP-NOW 4-BOARD TEST — PHẦN NODE GỬI (DÙNG CHO 3 BO CÒN LẠI)
 *  CHỈ CẦN SỬA DUY NHẤT 1 DÒNG NODE_ID KHI NẠP TỪNG BO:
 *    - ESP32-S3 #1 (Laptop Bridge) -> #define NODE_ID 1
 *    - ESP32-CAM #1 (Fruit Cam)    -> #define NODE_ID 2
 *    - ESP32-CAM #2 (ArUco Cam)    -> #define NODE_ID 3
 *
 *  Tương thích cả ESP32 Arduino Core 2.x lẫn 3.x (kể cả 3.3.x).
 *  Mở Serial Monitor: 115200 baud (tuỳ chọn, không cắm USB vẫn tự gửi).
 * ============================================================================
 */

// >>> ĐỔI SỐ NÀY CHO TỪNG BO: 1 = S3#1 | 2 = CAM#1 | 3 = CAM#2 <<<
#define NODE_ID         1

#define ESPNOW_CHANNEL  1
#define SEND_INTERVAL_MS 1200

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>
#if NODE_ID >= 2
  #include "soc/soc.h"
  #include "soc/rtc_cntl_reg.h"
#endif

typedef struct __attribute__((packed)) {
  uint8_t  node_id;
  uint32_t seq;
  uint32_t uptime_ms;
  char     msg[24];
} Packet_t;

const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
uint32_t seqNum = 0;
uint32_t lastSendMs = 0;
volatile bool gotHubMsg = false;
char hubMsgBuf[24];

void handleIncoming(const uint8_t *data, int len) {
  if (len != sizeof(Packet_t)) return;
  Packet_t pkt;
  memcpy(&pkt, data, sizeof(Packet_t));
  if (pkt.node_id == 0) { // Chỉ nhận gói broadcast từ HUB (id=0)
    strncpy(hubMsgBuf, pkt.msg, sizeof(hubMsgBuf) - 1);
    hubMsgBuf[sizeof(hubMsgBuf) - 1] = '\0';
    gotHubMsg = true;
  }
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  handleIncoming(data, len);
}
#else
void onDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
  handleIncoming(data, len);
}
#endif

const char* getRoleText() {
#if NODE_ID == 1
  return "S3_1_BRIDGE";
#elif NODE_ID == 2
  return "CAM_1_FRUIT";
#elif NODE_ID == 3
  return "CAM_2_ARUCO";
#else
  return "NODE_UNKNOWN";
#endif
}

void setup() {
#if NODE_ID >= 2
  // Tránh reset brownout giả trên AI-Thinker ESP32-CAM khi test breadboard
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  // Tắt đèn Flash LED (GPIO4) để không ngốn thêm 200-300mA của LM2596
  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);
#endif

  Serial.begin(115200);
  delay(400);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  Serial.print(F("\n[NODE ")); Serial.print(NODE_ID);
  Serial.print(F(" - ")); Serial.print(getRoleText());
  Serial.print(F("] MAC = ")); Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println(F("[ERR] esp_now_init FAILED!"));
    while (true) delay(500);
  }

  esp_now_register_recv_cb(onDataRecv);

  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_MAC, 6);
  peer.channel = ESPNOW_CHANNEL;
  peer.encrypt = false;
  esp_now_add_peer(&peer);

  // Lệch nhẹ thời điểm gửi để 3 bo không bắn đụng nhau cùng mili-giây
  lastSendMs = millis() + (NODE_ID * 250);
  Serial.println(F("[NODE] San sang gui ESP-NOW ve HUB!"));
}

void loop() {
  if (gotHubMsg) {
    gotHubMsg = false;
    Serial.print(F("[RX FROM HUB] "));
    Serial.println(hubMsgBuf);
  }

  if (millis() - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = millis();
    Packet_t tx = {};
    tx.node_id = NODE_ID;
    tx.seq = ++seqNum;
    tx.uptime_ms = millis();
    snprintf(tx.msg, sizeof(tx.msg), "%s#%lu", getRoleText(), (unsigned long)seqNum);

    esp_err_t res = esp_now_send(BROADCAST_MAC, (const uint8_t *)&tx, sizeof(tx));
    Serial.print(F("[TX] ")); Serial.print(tx.msg);
    Serial.println(res == ESP_OK ? F(" -> OK") : F(" -> ERR"));
  }
}
