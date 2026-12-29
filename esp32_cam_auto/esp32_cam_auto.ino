#include "esp_camera.h"
#include <WiFi.h>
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

#define FLASH_PIN 4

const char* AP_SSID = "ESP32-CAM-6DOF";
const char* AP_PASS = "12345678";

WebServer server(80);
bool cameraReady = false;
esp_err_t camErr = ESP_OK;

// Trạng thái điều khiển tự động
bool autoMode = false;
bool flashState = false;
String targetFilter = "all"; // all | xoai | bi_ngo | hong

#include "web_ui.h"
void addCors() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
}

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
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
  snprintf(
    json,
    sizeof(json),
    "{\"camera\":%s,\"err\":%d,\"auto\":%s,\"target\":\"%s\",\"flash\":%s}",
    cameraReady ? "true" : "false",
    (int)camErr,
    autoMode ? "true" : "false",
    targetFilter.c_str(),
    flashState ? "true" : "false"
  );
  server.send(200, "application/json", json);
}

void handleFlash() {
  addCors();
  String state = server.arg("state");
  flashState = (state == "1");
  digitalWrite(FLASH_PIN, flashState ? HIGH : LOW);
  Serial.println(flashState ? "FLASH:1" : "FLASH:0");
  server.send(200, "text/plain", flashState ? "FLASH:1" : "FLASH:0");
}

void handleAuto() {
  addCors();
  String state = server.arg("state");
  autoMode = (state == "1");
  String msg = autoMode ? "AUTO:1" : "AUTO:0";
  Serial.println(msg);
  server.send(200, "text/plain", msg);
}

void handleEstop() {
  addCors();
  autoMode = false;
  Serial.println("ESTOP");
  server.send(200, "text/plain", "E-STOP ACTIVATED");
}

void handleConfig() {
  addCors();
  String t = server.arg("target");
  if (t == "all" || t == "xoai" || t == "bi_ngo" || t == "hong") {
    targetFilter = t;
    String msg = "TARGET:" + targetFilter;
    Serial.println(msg);
    server.send(200, "text/plain", msg);
  } else {
    server.send(400, "text/plain", "Invalid target");
  }
}

void handleTarget() {
  addCors();
  bool force = (server.arg("force") == "1");
  if (!autoMode && !force) {
    server.send(200, "text/plain", "IGNORED (STANDBY)");
    return;
  }

  String cls  = server.arg("cls");
  String x    = server.arg("x");
  String y    = server.arg("y");
  String area = server.arg("area");
  String conf = server.arg("conf");

  if (cls.length() == 0) {
    server.send(400, "text/plain", "Missing cls");
    return;
  }

  String msg = "FRUIT:" + cls + "," + x + "," + y + "," + area;
  Serial.println(msg);
  if (conf.length() > 0) {
    server.send(200, "text/plain", msg + " (" + conf + ")");
  } else {
    server.send(200, "text/plain", msg);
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
  config.xclk_freq_hz = 10000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.grab_mode    = CAMERA_GRAB_LATEST;
  config.frame_size   = FRAMESIZE_QVGA;
  config.jpeg_quality = 15;
  config.fb_count     = 1;
  config.fb_location  = CAMERA_FB_IN_DRAM;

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

void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  Serial.begin(115200);
  delay(300);

  pinMode(FLASH_PIN, OUTPUT);
  digitalWrite(FLASH_PIN, LOW);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 4);

  cameraReady = initCamera();

  server.on("/", handleRoot);
  server.on("/capture", handleCapture);
  server.on("/status", handleStatus);
  server.on("/flash", handleFlash);
  server.on("/auto", handleAuto);
  server.on("/estop", handleEstop);
  server.on("/config", handleConfig);
  server.on("/target", handleTarget);
  server.begin();
}

void loop() {
  server.handleClient();
}
