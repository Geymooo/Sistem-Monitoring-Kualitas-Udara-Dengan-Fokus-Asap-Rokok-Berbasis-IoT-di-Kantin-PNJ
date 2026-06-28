/*
  ESP32-CAM (AI Thinker) - Receiver ESP-NOW + Telegram
  - Menerima trigger dari ESP-NOW (AQI dari sender)
  - Capture foto + kirim ke Telegram (HTTPS)
*/

#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include "esp_camera.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#include "secrets.h"  

/********* PIN AI-Thinker ESP32-CAM *********/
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

#define FLASH_LED_PIN      4   

/********* TIMERS *********/
unsigned long lastCapture = 0;
const unsigned long CAPTURE_COOLDOWN_MS = 60000;  // 60s jeda antar capture
unsigned long lastWiFiRetry = 0;
const unsigned long WIFI_RETRY_MS = 10000;

/********* ESP-NOW MESSAGE *********/
typedef struct __attribute__((packed)) {
  int aqi;   
} espnow_msg_t;

volatile bool captureRequested = false;
volatile int  lastAQIFromSender = 0;
bool espNowInitialized = false;

void setupWiFiSTA();
void setupCamera();
void initEspNowReceiver();
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len);

bool sendTelegramMessage(const String& msg);
bool sendTelegramPhoto(camera_fb_t* fb);
camera_fb_t* capturePhoto();
void processCapture();

/********* SETUP *********/
void setup() {
  // WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32-CAM Receiver (ESP-NOW + Telegram) ===");

  // Flash LED
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);

  // Kamera
  setupCamera();
  delay(500);

  setupWiFiSTA();

  Serial.print("STA MAC: "); Serial.println(WiFi.macAddress());
  Serial.print("AP  MAC: "); Serial.println(WiFi.softAPmacAddress());

  // ESP-NOW RX
  initEspNowReceiver();

  sendTelegramMessage("ESP32-CAM receiver online.");
  lastCapture = millis() - CAPTURE_COOLDOWN_MS;
}

/********* LOOP *********/
void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWiFiRetry >= WIFI_RETRY_MS) {
      lastWiFiRetry = millis();
      Serial.println("WiFi lost, reconnecting...");
      WiFi.disconnect(true);
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      espNowInitialized = false;  // Reset flag karena WiFi putus
    }
  } else {
    if (!espNowInitialized) {
      initEspNowReceiver();
      espNowInitialized = true;
      Serial.println("ESP-NOW initialized (WiFi connected)");
    }
  }

  if (captureRequested) {
    if (millis() - lastCapture >= CAPTURE_COOLDOWN_MS) {
      int aqi = lastAQIFromSender;  
      captureRequested = false;     
      Serial.printf("Trigger capture - AQI=%d\n", aqi);

      processCapture();

      lastCapture = millis();
    } else {
      captureRequested = false;
      Serial.println("Capture ignored (cooldown active)");
    }
  }

  delay(5);
}

void setupWiFiSTA() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("🔗 Connecting WiFi");
  for (int i=0; i<30 && WiFi.status()!=WL_CONNECTED; ++i) {
    Serial.print(".");
    delay(500);
  }
  Serial.println();
  if (WiFi.status()==WL_CONNECTED) {
    Serial.print("WiFi IP: "); Serial.println(WiFi.localIP());
    Serial.printf("Channel: %d\n", WiFi.channel());
  } else {
    Serial.println("WiFi connect failed (will retry in loop).");
  }
}

void setupCamera() {
  Serial.println("Initializing camera...");
  camera_config_t config{};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk  = XCLK_GPIO_NUM;
  config.pin_pclk  = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href  = HREF_GPIO_NUM;

  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn  = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 10000000;
  config.pixel_format = PIXFORMAT_JPEG;

  config.frame_size   = FRAMESIZE_SVGA;  
  config.jpeg_quality = 20;              

  config.fb_count     = 2;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed 0x%x\n", err);
    delay(3000);
    ESP.restart();
  }
  Serial.println("Camera ready");

  sensor_t * s = esp_camera_sensor_get();
  if (s) {
    s->set_gain_ctrl(s, 1);
    s->set_exposure_ctrl(s, 1);
    s->set_brightness(s, 0);
    s->set_contrast(s, 0);
  }
}

void initEspNowReceiver() {
  esp_now_deinit();
  delay(50);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    espNowInitialized = false;  
    return;
  }
  
  esp_now_register_recv_cb(onDataRecv);
  Serial.println("ESP-NOW RX ready (WIFI_STA)");
}

void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (!data || len < (int)sizeof(espnow_msg_t)) {
    Serial.printf("ESP-NOW RX len=%d (invalid)\n", len);
    return;
  }

  espnow_msg_t msg;
  memcpy(&msg, data, sizeof(msg));

  Serial.printf("ESP-NOW RX from %02X:%02X:%02X:%02X:%02X:%02X, AQI=%d\n",
    info->src_addr[0], info->src_addr[1], info->src_addr[2],
    info->src_addr[3], info->src_addr[4], info->src_addr[5], msg.aqi);

  lastAQIFromSender = msg.aqi;
  captureRequested  = true;
}

bool sendTelegramMessage(const String& msg){
  if (WiFi.status() != WL_CONNECTED) return false;
  WiFiClientSecure client; client.setInsecure();

  if (!client.connect("api.telegram.org", 443)) return false;

  String url = "/bot" + String(TELEGRAM_BOT_TOKEN) + "/sendMessage";
  String payload = "chat_id=" + String(TELEGRAM_CHAT_ID) + "&text=" + msg;

  client.println("POST " + url + " HTTP/1.1");
  client.println("Host: api.telegram.org");
  client.println("Content-Type: application/x-www-form-urlencoded");
  client.println("Content-Length: " + String(payload.length()));
  client.println();
  client.print(payload);

  unsigned long t = millis() + 10000;
  while(!client.available() && millis() < t) delay(10);

  String resp = "";
  while(client.available()) resp += client.readString();
  return resp.indexOf("\"ok\":true") > 0;
}

bool sendTelegramPhoto(camera_fb_t* fb){
  if (!fb || fb->len == 0) return false;
  if (WiFi.status() != WL_CONNECTED) return false;

  WiFiClientSecure client;
  client.setInsecure();

  if (!client.connect("api.telegram.org", 443)) return false;

  String url = "/bot" + String(TELEGRAM_BOT_TOKEN) + "/sendPhoto";
  String boundary = "----ESP32CAM" + String((uint32_t)esp_random());

  String head;
  head  = "--" + boundary + "\r\n";
  head += "Content-Disposition: form-data; name=\"chat_id\"\r\n\r\n";
  head += String(TELEGRAM_CHAT_ID) + "\r\n";
  head += "--" + boundary + "\r\n";
  head += "Content-Disposition: form-data; name=\"photo\"; filename=\"photo.jpg\"\r\n";
  head += "Content-Type: image/jpeg\r\n\r\n";

  String tail = "\r\n--" + boundary + "--\r\n";

  uint32_t totalLen = head.length() + fb->len + tail.length();

  client.println("POST " + url + " HTTP/1.1");
  client.println("Host: api.telegram.org");
  client.println("Connection: close");
  client.println("Content-Type: multipart/form-data; boundary=" + boundary);
  client.println("Content-Length: " + String(totalLen));
  client.println();

  client.print(head);

  const uint8_t* p = fb->buf;
  size_t remaining = fb->len;
  const size_t CHUNK = 1024; 
  while (remaining) {
    size_t n = remaining > CHUNK ? CHUNK : remaining;
    size_t w = client.write(p, n);
    if (w == 0) { return false; } // koneksi putus
    p += w; remaining -= w;
    delay(1); 
  }

  client.print(tail);

  unsigned long tmo = millis() + 20000;
  while (!client.available() && millis() < tmo) delay(10);

  String resp;
  while (client.available()) resp += client.readString();

  return resp.indexOf("\"ok\":true") > 0;
}

camera_fb_t* capturePhoto() {
  // Nyalakan flash sedikit sebelum ambil frame agar exposure menyesuaikan
  digitalWrite(FLASH_LED_PIN, HIGH);
  delay(80);

  camera_fb_t* fb = esp_camera_fb_get();
  if (fb) esp_camera_fb_return(fb);

  fb = esp_camera_fb_get();
  digitalWrite(FLASH_LED_PIN, LOW);

  if (!fb) Serial.println("Camera capture failed");
  else     Serial.printf("Captured %d bytes\n", fb->len);

  return fb;
}

void processCapture() {
  sendTelegramMessage("Capturing...");
  yield();

  camera_fb_t* fb = capturePhoto();
  if (!fb) { sendTelegramMessage("Capture failed"); return; }

  bool ok = sendTelegramPhoto(fb);
  esp_camera_fb_return(fb);
  yield();

  if (ok) sendTelegramMessage("Photo sent");
  else    sendTelegramMessage("Failed to send photo");
}