/*
 * ============================================================================
 *  ROBOT THU HOẠCH THÔNG MINH — ESP32-CAM WI-FI NODE (DÙNG CHO CẢ 2 CAMERA)
 *  CHỈ CẦN SỬA DUY NHẤT 1 DÒNG CAM_ROLE KHI NẠP TỪNG CON:
 *    - CAM #1 (Soi trái cây trên ngàm kẹp) -> #define CAM_ROLE 1
 *    - CAM #2 (Đọc mã ArUco T1-T6)         -> #define CAM_ROLE 2
 *
 *  Cơ chế:
 *    - Kết nối chung vào Wi-Fi Hotspot với S3 #1 (MASTER) và Laptop
 *    - Tự gửi gói UDP beacon "CAM1:<ip>" / "CAM2:<ip>" (port 8889) để Laptop tự tìm thấy
 *    - Laptop lấy ảnh tại: http://<ip>/capture
 *    - Đổi độ phân giải nóng: /res?size=qvga (nhanh) hoặc /res?size=vga (nét hơn cho ArUco)
 *    - Đèn flash: /flash?state=1 hoặc 0
 *
 *  Board Arduino IDE: AI Thinker ESP32-CAM | Baud Serial: 115200
 * ============================================================================
 */

// >>> ĐỔI SỐ NÀY CHO TỪNG BO: 1 = CAM#1 (Fruit) | 2 = CAM#2 (ArUco) <<<
#define CAM_ROLE  2

// >>> ĐỔI ĐÚNG TÊN & MẬT KHẨU HOTSPOT GIỐNG HỆT FILE s3_master_drive.ino <<<
const char* WIFI_SSID = "Xiaomi";
const char* WIFI_PASS = "12344321";

#include "esp_camera.h"
#include "esp_http_server.h"
#include <lwip/sockets.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// Chân AI-Thinker ESP32-CAM
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22
#define FLASH_PIN          4

#define BEACON_UDP_PORT    8889
#define BEACON_INTERVAL_MS 2000UL

WebServer server(80);
WiFiUDP udpBeacon;
bool cameraReady = false;
esp_err_t camErr = ESP_OK;
bool flashState = false;
unsigned long lastBeaconMs = 0;
unsigned long lastWifiChkMs = 0;

void addCors() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
}

const char* roleTag() {
  return (CAM_ROLE == 1) ? "CAM1" : "CAM2";
}

void handleRoot() {
  addCors();
  String s = String(roleTag()) + " | IP=" + WiFi.localIP().toString() +
             " | CAM=" + (cameraReady ? "OK" : "ERR") +
             " | RSSI=" + String(WiFi.RSSI()) + "\nEndpoint: /capture | /status | /flash?state=1|0 | /res?size=qvga|vga";
  server.send(200, "text/plain", s);
}

void handleCapture() {
  addCors();
  if (!cameraReady) {
    server.send(503, "text/plain", "Camera loi");
    return;
  }
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    server.send(500, "text/plain", "Khong lay duoc anh");
    return;
  }
  server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
  server.send_P(200, "image/jpeg", (const char*)fb->buf, fb->len);
  esp_camera_fb_return(fb);
}

void handleStatus() {
  addCors();
  char json[160];
  snprintf(json, sizeof(json),
           "{\"role\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,\"camera\":%s,\"err\":%d,\"flash\":%s}",
           roleTag(), WiFi.localIP().toString().c_str(), WiFi.RSSI(),
           cameraReady ? "true" : "false", (int)camErr, flashState ? "true" : "false");
  server.send(200, "application/json", json);
}

void handleFlash() {
  addCors();
  flashState = (server.arg("state") == "1");
  digitalWrite(FLASH_PIN, flashState ? HIGH : LOW);
  server.send(200, "text/plain", flashState ? "FLASH:1" : "FLASH:0");
}

void handleRes() {
  addCors();
  sensor_t *s = esp_camera_sensor_get();
  if (!s) {
    server.send(500, "text/plain", "No sensor");
    return;
  }
  String sz = server.arg("size");
  sz.toLowerCase();
  if (sz == "vga") {
    s->set_framesize(s, FRAMESIZE_VGA);
    s->set_quality(s, 14);
    server.send(200, "text/plain", "RES:VGA");
  } else if (sz == "cif") {
    s->set_framesize(s, FRAMESIZE_CIF);
    s->set_quality(s, 18);
    server.send(200, "text/plain", "RES:CIF");
  } else {
    s->set_framesize(s, FRAMESIZE_QVGA);
    s->set_quality(s, 20);
    server.send(200, "text/plain", "RES:QVGA");
  }
}

bool initCamera() {
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000; // 20 MHz -> nhanh gap doi 10 MHz
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode    = CAMERA_GRAB_LATEST;
  // Dùng QVGA 320x240 + quality=20 cho CẢ 2 CAM: giảm ~50% dung lượng gói tin Wi-Fi
  // nhưng vẫn nét màu trái cây & đọc rõ ArUco T1-T6 (75x75mm) trên hotspot 2.4GHz!
  config.frame_size   = FRAMESIZE_QVGA;
  config.jpeg_quality = 20;
  if (psramFound()) {
    config.fb_count    = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
  } else {
    config.fb_count    = 1;
    config.fb_location = CAMERA_FB_IN_DRAM;
  }

  camErr = esp_camera_init(&config);
  if (camErr != ESP_OK) return false;

  sensor_t *s = esp_camera_sensor_get();
  if (s && s->id.PID == OV3660_PID) {
    s->set_vflip(s, 1);
    s->set_brightness(s, 1);
    s->set_saturation(s, 1);
  }
  return true;
}

// ================= MJPEG STREAM NHANH TRÊN CỔNG 81 (esp_http_server) =================
#define PART_BOUNDARY "123456789000000000000987654321"
#define STREAM_MIN_INTERVAL_MS 65UL   // Giới hạn ~15 FPS/cam -> 2 cam chạy song song siêu mượt, 0 nghẽn hotspot!
static const char* _STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* _STREAM_HDR = "\r\n--" PART_BOUNDARY "\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";
httpd_handle_t stream_httpd = NULL;

static esp_err_t stream_handler(httpd_req_t *req) {
  if (!cameraReady) return httpd_resp_send_500(req);

  // Tắt Nagle (TCP_NODELAY) để đẩy khung ảnh đi ngay lập tức, hết khựng 40-100ms!
  int sock = httpd_req_to_sockfd(req);
  if (sock >= 0) {
    int nodelay = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
  }

  esp_err_t res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");

  char hdr_buf[128];
  while (true) {
    unsigned long tStart = millis();
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      res = ESP_FAIL;
    } else {
      // Gộp boundary + header thành 1 gói duy nhất thay vì 2 gói riêng -> mượt hơn rõ rệt
      int hlen = snprintf(hdr_buf, sizeof(hdr_buf), _STREAM_HDR, (unsigned int)fb->len);
      res = httpd_resp_send_chunk(req, hdr_buf, (size_t)hlen);
      if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
      esp_camera_fb_return(fb);
    }
    if (res != ESP_OK) break;

    unsigned long elapsed = millis() - tStart;
    if (elapsed < STREAM_MIN_INTERVAL_MS) {
      vTaskDelay(pdMS_TO_TICKS(STREAM_MIN_INTERVAL_MS - elapsed));
    } else {
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
  return res;
}

void startStreamServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();
  config.server_port = 81;
  config.ctrl_port   = 32769;
  config.lru_purge_enable = true; // Tự đóng kết nối cũ bị treo khi Dashboard F5/reconnect!
  config.max_open_sockets = 4;
  httpd_uri_t stream_uri = {
    .uri       = "/stream",
    .method    = HTTP_GET,
    .handler   = stream_handler,
    .user_ctx  = NULL
  };
  if (httpd_start(&stream_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream_uri);
    Serial.println(F("[STREAM] MJPEG muot (~15 FPS) tai http://<ip>:81/stream"));
  }
}

void sendBeacon() {
  if (WiFi.status() != WL_CONNECTED) return;
  IPAddress bcast(255, 255, 255, 255);
  String msg = String(roleTag()) + ":" + WiFi.localIP().toString();
  udpBeacon.beginPacket(bcast, BEACON_UDP_PORT);
  udpBeacon.print(msg);
  udpBeacon.endPacket();
}

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(300);

  pinMode(FLASH_PIN, OUTPUT);
  digitalWrite(FLASH_PIN, LOW);

  cameraReady = initCamera();
  if (!cameraReady) {
    delay(500);
    cameraReady = initCamera();
  }
  Serial.print(F("[")); Serial.print(roleTag());
  Serial.println(cameraReady ? F("] Camera OK") : F("] Camera LOI!"));

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) {
    delay(300);
    Serial.print('.');
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("\n[")); Serial.print(roleTag());
    Serial.print(F("] Wi-Fi OK! IP = "));
    Serial.println(WiFi.localIP());
  } else {
    Serial.println(F("\n[WIFI WARN] Chua ket noi duoc hotspot, se tu thu lai..."));
  }

  udpBeacon.begin(BEACON_UDP_PORT);
  server.on("/", handleRoot);
  server.on("/capture", handleCapture);
  server.on("/status", handleStatus);
  server.on("/flash", handleFlash);
  server.on("/res", handleRes);
  server.begin();
  startStreamServer();
}

void loop() {
  server.handleClient();

  if (millis() - lastBeaconMs >= BEACON_INTERVAL_MS) {
    lastBeaconMs = millis();
    sendBeacon();
  }

  if (WiFi.status() != WL_CONNECTED && millis() - lastWifiChkMs >= 5000) {
    lastWifiChkMs = millis();
    WiFi.disconnect();
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }
}
