/*
 * ============================================================================
 *  ESP-NOW 4-BOARD TEST — PHẦN HUB NHẬN (NẠP CHO ESP32-S3 #2 TRÊN ROBOT)
 *  Nhận dữ liệu đồng thời từ:
 *    - NODE_ID = 1 : ESP32-S3 #1 (Laptop Bridge)
 *    - NODE_ID = 2 : ESP32-CAM #1 (Camera gắp trái trên ngàm kẹp)
 *    - NODE_ID = 3 : ESP32-CAM #2 (Camera đọc ArUco cây trên thân xe)
 *
 *  Tương thích cả ESP32 Arduino Core 2.x lẫn 3.x (kể cả 3.3.x).
 *  Mở Serial Monitor: 115200 baud.
 * ============================================================================
 */

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_arduino_version.h>

#define ESPNOW_CHANNEL 1

typedef struct __attribute__((packed)) {
  uint8_t  node_id;    // 0 = Hub, 1 = S3#1, 2 = CAM#1, 3 = CAM#2
  uint32_t seq;
  uint32_t uptime_ms;
  char     msg[24];
} Packet_t;

typedef struct {
  bool     seen;
  uint32_t last_rx_ms;
  uint32_t last_seq;
  uint32_t count;
  uint8_t  mac[6];
  char     last_msg[24];
} NodeStat_t;

volatile bool newRxFlag = false;
Packet_t      lastPkt;
uint8_t       lastMac[6];
NodeStat_t    nodes[4]; // index 1..3

const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
uint32_t lastReportMs = 0;
uint32_t hubSeq = 0;

void handleIncoming(const uint8_t *mac, const uint8_t *data, int len) {
  if (len != sizeof(Packet_t)) return;
  memcpy((void *)&lastPkt, data, sizeof(Packet_t));
  memcpy((void *)lastMac, mac, 6);
  newRxFlag = true;
}

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  handleIncoming(info->src_addr, data, len);
}
#else
void onDataRecv(const uint8_t *mac, const uint8_t *data, int len) {
  handleIncoming(mac, data, len);
}
#endif

void printMac(const uint8_t *m) {
  for (int i = 0; i < 6; i++) {
    if (m[i] < 0x10) Serial.print('0');
    Serial.print(m[i], HEX);
    if (i < 5) Serial.print(':');
  }
}

void sendBroadcast(const char *text) {
  Packet_t tx = {};
  tx.node_id = 0;
  tx.seq = ++hubSeq;
  tx.uptime_ms = millis();
  strncpy(tx.msg, text, sizeof(tx.msg) - 1);
  esp_now_send(BROADCAST_MAC, (const uint8_t *)&tx, sizeof(tx));
}

void printTable() {
  unsigned long now = millis();
  Serial.println(F("\n================ TRANG THAI 4 BO ESP-NOW ================"));
  const char *names[4] = { "HUB (S3#2)", "S3#1 (Laptop)", "CAM#1 (Fruit)", "CAM#2 (ArUco)" };
  for (int id = 1; id <= 3; id++) {
    Serial.print(F("  [")); Serial.print(id); Serial.print(F("] "));
    Serial.print(names[id]);
    if (!nodes[id].seen) {
      Serial.println(F(" -> CHUA KET NOI"));
      continue;
    }
    unsigned long age = now - nodes[id].last_rx_ms;
    Serial.print(age < 4000 ? F(" -> ONLINE  ") : F(" -> LOST    "));
    Serial.print(F("| MAC=")); printMac(nodes[id].mac);
    Serial.print(F(" | rx=")); Serial.print(nodes[id].count);
    Serial.print(F(" | age=")); Serial.print(age); Serial.print(F("ms"));
    Serial.print(F(" | msg=")); Serial.println(nodes[id].last_msg);
  }
  Serial.println(F("========================================================="));
}

void setup() {
  Serial.begin(115200);
  delay(500);

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  Serial.print(F("\n[HUB ESP32-S3 #2] MAC = "));
  Serial.println(WiFi.macAddress());
  Serial.print(F("[HUB] Channel = "));
  Serial.println(ESPNOW_CHANNEL);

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

  Serial.println(F("[HUB] San sang! Cap nguon 3 bo con lai (NODE 1, 2, 3)..."));
  Serial.println(F("[TIP] Go noi dung bat ky + Enter de gui PING toi ca 3 bo."));
}

void loop() {
  if (newRxFlag) {
    newRxFlag = false;
    Packet_t pkt;
    uint8_t mac[6];
    memcpy(&pkt, (const void *)&lastPkt, sizeof(Packet_t));
    memcpy(mac, (const void *)lastMac, 6);

    if (pkt.node_id >= 1 && pkt.node_id <= 3) {
      NodeStat_t &st = nodes[pkt.node_id];
      st.seen = true;
      st.last_rx_ms = millis();
      st.last_seq = pkt.seq;
      st.count++;
      memcpy(st.mac, mac, 6);
      strncpy(st.last_msg, pkt.msg, sizeof(st.last_msg) - 1);
      st.last_msg[sizeof(st.last_msg) - 1] = '\0';

      Serial.print(F("[RX] Node ")); Serial.print(pkt.node_id);
      Serial.print(F(" | seq=")); Serial.print(pkt.seq);
      Serial.print(F(" | ")); Serial.println(pkt.msg);
    }
  }

  if (Serial.available()) {
    char buf[24];
    size_t n = Serial.readBytesUntil('\n', buf, sizeof(buf) - 1);
    buf[n] = '\0';
    while (n > 0 && (buf[n - 1] == '\r' || buf[n - 1] == ' ')) buf[--n] = '\0';
    if (n > 0) {
      sendBroadcast(buf);
      Serial.print(F("[TX -> ALL] ")); Serial.println(buf);
    }
  }

  if (millis() - lastReportMs >= 3000) {
    lastReportMs = millis();
    printTable();
  }
}
