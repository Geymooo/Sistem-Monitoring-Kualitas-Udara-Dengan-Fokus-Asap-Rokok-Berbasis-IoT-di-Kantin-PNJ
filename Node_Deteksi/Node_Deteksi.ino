#include <WiFi.h>
#include <esp_now.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <Firebase_ESP_Client.h>
#include <time.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Preferences.h>
#include <math.h>

#include "secrets.h"

#define MQ135_PIN   34        
#define BUZZER_PIN  25
#define LED_GREEN   4
#define LED_YELLOW  2
#define LED_RED     5

// Sensor Debu PM2.5
#define DUST_SENSOR_LED_PIN    27
#define DUST_SENSOR_ANALOG_PIN 35

#define LCD_ADDRESS 0x27
#define LCD_COLUMNS 16
#define LCD_ROWS    2
LiquidCrystal_I2C lcd(LCD_ADDRESS, LCD_COLUMNS, LCD_ROWS);

String RT_ID         = "PNJ";
String LOCATION_NAME = "Kantin Spirit - Politeknik Negeri Jakarta";
float LATITUDE       = -6.222870475586725;
float LONGITUDE      = 106.8926745769288;

// ===================== SENSOR MQ-135 =====================
#define RL_VALUE 10.0f
#define RO_CLEAN_AIR_FACTOR 3.6f
float Ro = 10.0f;

// ===================== SENSOR PM2.5 PARAMETERS =====================
#define SAMPLING_TIME    280   
#define DELTA_TIME       40    
#define SLEEP_TIME       9680  
#define ADC_RESOLUTION   4095.0
#define VREF             3.3
#define VOLTAGE_OFFSET   0.6
#define SENSITIVITY      0.005

// ===================== AMBANG BATAS KESEHATAN =====================
const float CO2_THRESH_HEALTH = 1000.0f;    // ppm - tidak sehat
const float NH3_THRESH_HEALTH = 2.0f;       // ppm - bahaya
const float BZN_THRESH_HEALTH = 1.0f;       // ppm - bahaya
const float PM25_THRESH_HEALTH = 25.0f;     // μg/m³ - tidak sehat
const float ALC_THRESH_SMOKE = 20.0f;       // ppm - untuk deteksi rokok

FirebaseData fbdo;
FirebaseAuth auth;
FirebaseConfig fbconf;
String gUID = "";

unsigned long lastWiFiCheck = 0;
const unsigned long WIFI_RETRY_INTERVAL = 10000UL;
unsigned long lastSample = 0;
const unsigned long SAMPLE_MS = 30000UL;  

Preferences prefs;

// ===================== STRUCT DATA =====================
struct AirQualityData {
  float co2_ppm;
  float nh3_ppm;
  float benzene_ppm;
  float pm25;           // PM2.5 dalam μg/m³
  
  float alcohol_ppm;
  
  // status overall
  String air_quality_status; 
  
  // meta/raw
  String timestamp;
  String location_id;
  int   raw_sensor_value;
  float raw_voltage;
  float rs_kohm;
  float ratio_rs_ro;
};

// ===================== Air Quality Alerts =====================
unsigned long lastAirQualityAlert = 0;
const unsigned long AIR_QUALITY_ALERT_COOLDOWN = 180000UL; // 3 menit
bool airQualityAlertInitialized = false;

// ===================== Smoke Detection =====================
unsigned long lastSmokeAlert = 0;
const unsigned long SMOKE_ALERT_COOLDOWN = 180000UL; // 3 menit
const int SMOKE_PERSIST_N = 3;          
int smokePersistCnt = 0;
bool lastIsSmoke = false;
bool smokeAlertInitialized = false;

// ===================== ESP-NOW PAYLOAD =====================
typedef struct __attribute__((packed)) {
  uint8_t version;
  uint8_t msgType;   
  uint16_t aqi;      
} CamTriggerMsg;

enum : uint8_t { MSG_TRIGGER_CAPTURE = 1 };
const uint8_t ESPNOW_PROTO_VERSION = 1;
bool espNowInitialized = false;

static inline float adcToVolt(int raw) { return raw * (3.3f/4095.0f); }
static inline float computeRS(float vout) { if (vout<0.05f) vout=0.05f; return ((3.3f*RL_VALUE)/vout)-RL_VALUE; }
static inline float fclamp(float x, float lo, float hi){ return (x<lo)?lo:((x>hi)?hi:x); }

int readADCFiltered(int pin) {
  const int N=15; int v[N];
  for (int i=0;i<N;i++){ v[i]=analogRead(pin); delay(3); }
  for (int i=0;i<N-1;i++) for(int j=i+1;j<N;j++) if(v[j]<v[i]){int t=v[i];v[i]=v[j];v[j]=t;}
  long sum=0; for(int i=5;i<N-5;i++) sum+=v[i];
  return sum/(N-10);
}

void saveRo(float ro){ prefs.begin("mq135", false); prefs.putFloat("ro", ro); prefs.end(); }
bool loadRo(){ prefs.begin("mq135", true); if(!prefs.isKey("ro")){ prefs.end(); return false; } Ro = prefs.getFloat("ro", 10.0f); prefs.end(); return true; }

float calibrateRo(uint16_t seconds=120) {
  const uint16_t stepMs = 500;
  uint32_t count = (seconds * 1000UL) / stepMs;
  double acc = 0; 
  uint32_t ok = 0;
  
  lcd.clear();
  lcd.setCursor(0,0); lcd.print("CALIBRATING...");
  lcd.setCursor(0,1); lcd.print("Clean Air Only!");
  
  Serial.println("Kalibrasi Ro - pastikan udara BERSIH!");
  Serial.println("Tunggu 2 menit...");
  
  for(uint32_t i = 0; i < count; i++) {
    int raw = readADCFiltered(MQ135_PIN);
    float v = adcToVolt(raw);
    float rs = computeRS(v);
    
    if(rs > 1.0f && rs < 100.0f) {
      acc += rs; 
      ok++;
      
      lcd.setCursor(0,1);
      lcd.print((i * 100 / count)); lcd.print("% ");
      lcd.print("RS:"); lcd.print(rs, 1);
    }
    delay(stepMs);
  }
  
  if(!ok) {
    Serial.println("Kalibrasi gagal - nilai RS tidak valid");
    return Ro;
  }
  
  float rs_clean = (float)(acc / ok);
  float newRo = rs_clean / 1.0f;
  
  Serial.printf("Kalibrasi selesai: RS_clean=%.3fkΩ, Ro=%.3fkΩ\n", rs_clean, newRo);
  return newRo;
}

float readPM25() {
  digitalWrite(DUST_SENSOR_LED_PIN, LOW);
  delayMicroseconds(SAMPLING_TIME);
  
  int voMeasured = analogRead(DUST_SENSOR_ANALOG_PIN);
  
  delayMicroseconds(DELTA_TIME);

  digitalWrite(DUST_SENSOR_LED_PIN, HIGH);
  delayMicroseconds(SLEEP_TIME);

  float calcVoltage = voMeasured * (VREF / ADC_RESOLUTION);

  float density_mg_m3 = 0;
  if (calcVoltage >= VOLTAGE_OFFSET) {
    density_mg_m3 = (calcVoltage - VOLTAGE_OFFSET) / SENSITIVITY;
  }
  
  return density_mg_m3 * 1000.0; 
}

void connectWiFi();
void initFirebase();
void initEspNow();
bool espnowSendTrigger(uint16_t aqi);

AirQualityData readAirQuality();
String determineAirQualityStatus(const AirQualityData& d);
void updateLCD(const AirQualityData& data);
void displayData(const AirQualityData& data);
void sendToFirebase(const AirQualityData& data);
void updateCurrentData(const AirQualityData& data);

bool detectCigaretteSmoke(const AirQualityData& d);
void sendTelegramAirQualityAlert(const AirQualityData& d, bool co2Bad, bool nh3Bad, bool bznBad, bool pm25Bad);
void sendTelegramSmokeAlert(const AirQualityData& d);
void checkAirQualityAlert(const AirQualityData& d);
void checkSmokeAlert(const AirQualityData& d);
void alertBuzzer();
void updateStatusLEDs(const AirQualityData& d, bool smoke);
String getCurrentTimestamp();

void onEspNowSent(const wifi_tx_info_t *info, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    Serial.println("ESP-NOW send success");
  } else {
    Serial.println("ESP-NOW send fail");
  }
}

void setup() {
  Serial.begin(115200);

  Wire.begin();
  lcd.init(); lcd.backlight();
  lcd.setCursor(0,0); lcd.print("Air Quality");
  lcd.setCursor(0,1); lcd.print("Monitor"); delay(1000);

  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  
  // Sensor PM2.5
  pinMode(DUST_SENSOR_LED_PIN, OUTPUT);
  pinMode(DUST_SENSOR_ANALOG_PIN, INPUT);
  digitalWrite(DUST_SENSOR_LED_PIN, HIGH);

  digitalWrite(LED_GREEN,HIGH); digitalWrite(LED_YELLOW,HIGH); digitalWrite(LED_RED,HIGH); delay(400);
  digitalWrite(LED_GREEN,LOW);  digitalWrite(LED_YELLOW,LOW);  digitalWrite(LED_RED,LOW);

  analogReadResolution(12);
  analogSetPinAttenuation(MQ135_PIN, ADC_11db);

  WiFi.mode(WIFI_STA);

  connectWiFi();
  initFirebase();
  
  if (WiFi.status() == WL_CONNECTED) {
    initEspNow();
  } else {
    Serial.println("ESP-NOW akan diinisialisasi nanti saat WiFi terhubung");
  }

  // NTP
  configTime(7*3600, 0, "pool.ntp.org", "time.google.com");

  if (!loadRo()) {
    lcd.clear(); lcd.setCursor(0,0); lcd.print("Calibrating Ro");
    lcd.setCursor(0,1); lcd.print("Please wait...");
    Ro = calibrateRo(120);
    saveRo(Ro);
  }
  
  Serial.println("\nSEMARAK Vision - Air Quality Monitor");
  Serial.println("Lokasi: " + LOCATION_NAME);
  Serial.println("Ro (loaded): " + String(Ro,3) + " kΩ");

  lcd.clear();
  lcd.setCursor(0,0); lcd.print("System Ready");
  lcd.setCursor(0,1); lcd.print("Starting..."); delay(800);
}

// ===================== LOOP =====================
void loop() {
  unsigned long now = millis();

  // WiFi auto-reconnect non-blocking
  if (WiFi.status() != WL_CONNECTED) {
    if (now - lastWiFiCheck >= WIFI_RETRY_INTERVAL) {
      lastWiFiCheck = now;
      Serial.println("WiFi lost, retrying...");
      WiFi.disconnect(true, true);
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      espNowInitialized = false;
    }
  } else {
    if (!espNowInitialized) {
      initEspNow();
    }
  }

  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;

    AirQualityData data = readAirQuality();
    displayData(data);
    updateLCD(data);

    // Kirim ke Firebase hanya jika online
    if (WiFi.status() == WL_CONNECTED && Firebase.ready()) {
      sendToFirebase(data);
      updateCurrentData(data);
    }

    // Cek alert
    checkAirQualityAlert(data);
    checkSmokeAlert(data);
    updateStatusLEDs(data, lastIsSmoke);
  }
}

void connectWiFi() {
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to WiFi");
  lcd.clear(); lcd.setCursor(0,0); lcd.print("Connecting WiFi");
  lcd.setCursor(0,1); lcd.print("Please wait...");

  int attempts=0;
  while (WiFi.status()!=WL_CONNECTED && attempts<20){
    delay(250); Serial.print(".");
    attempts++;
  }
  if (WiFi.status()==WL_CONNECTED){
    Serial.println(); Serial.print("Connected! IP: "); Serial.println(WiFi.localIP());
    lcd.clear(); lcd.setCursor(0,0); lcd.print("WiFi Connected");
    lcd.setCursor(0,1); lcd.print(WiFi.localIP().toString()); delay(800);
  } else {
    Serial.println("\nℹ️ Offline mode (WiFi failed).");
    lcd.clear(); lcd.setCursor(0,0); lcd.print("Offline Mode");
    lcd.setCursor(0,1); lcd.print("WiFi Failed"); delay(800);
  }
}

void initFirebase() {
  fbconf.api_key      = FB_API_KEY;
  fbconf.database_url = FB_DB_URL;
  auth.user.email     = FB_USER_EMAIL;
  auth.user.password  = FB_USER_PASSWORD;
  fbconf.timeout.serverResponse = 10 * 1000;

  Firebase.begin(&fbconf, &auth);
  Firebase.reconnectWiFi(true);

  Serial.print("Firebase signing in");
  unsigned long t0 = millis();
  while (WiFi.status()==WL_CONNECTED && auth.token.uid == "" && millis() - t0 < 15000) {
    Serial.print(".");
    delay(300);
  }
  gUID = String(auth.token.uid.c_str());
  if (gUID.length()) {
    Serial.println("\nFirebase UID = " + gUID);
    lcd.clear(); lcd.setCursor(0,0); lcd.print("Firebase Ready");
  } else {
    Serial.println("\n Firebase offline (skip auth).");
    lcd.clear(); lcd.setCursor(0,0); lcd.print("Firebase Offline");
  }
  delay(600);
}

void initEspNow() {
  esp_now_deinit();
  delay(50);
  
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init gagal");
    espNowInitialized = false;
    return;
  }
  esp_now_register_send_cb(onEspNowSent);

  esp_now_peer_info_t peer{};
  memcpy(peer.peer_addr, CAM_PEER_MAC, 6);
  
  int wifiChannel = WiFi.channel();
  if (wifiChannel > 0) {
    peer.channel = wifiChannel;
    Serial.printf("Using WiFi channel: %d\n", wifiChannel);
  } else {
    peer.channel = ESPNOW_WIFI_CHANNEL;
    Serial.printf("Using predefined channel: %d\n", ESPNOW_WIFI_CHANNEL);
  }
  
  peer.encrypt = false;

  esp_now_del_peer(peer.peer_addr);

  if (esp_now_add_peer(&peer) == ESP_OK) {
    Serial.printf("ESP-NOW peer added: %02X:%02X:%02X:%02X:%02X:%02X ch=%d\n",
      peer.peer_addr[0],peer.peer_addr[1],peer.peer_addr[2],
      peer.peer_addr[3],peer.peer_addr[4],peer.peer_addr[5],
      peer.channel);
    espNowInitialized = true;
  } else {
    Serial.println("Gagal tambah peer ESP32-CAM");
    espNowInitialized = false;
  }
}

bool espnowSendTrigger(uint16_t aqi) {
  CamTriggerMsg msg;
  msg.version = ESPNOW_PROTO_VERSION;
  msg.msgType = MSG_TRIGGER_CAPTURE;
  msg.aqi     = aqi;

  esp_err_t err = esp_now_send(CAM_PEER_MAC, (uint8_t*)&msg, sizeof(msg));
  if (err == ESP_OK) {
    Serial.println("ESP-NOW trigger sent");
    return true;
  } else {
    Serial.printf("ESP-NOW send error: 0x%x\n", err);
    return false;
  }
}

String determineAirQualityStatus(const AirQualityData& d) {
  bool co2Bad = (d.co2_ppm > CO2_THRESH_HEALTH);
  bool nh3Bad = (d.nh3_ppm > NH3_THRESH_HEALTH);
  bool bznBad = (d.benzene_ppm > BZN_THRESH_HEALTH);
  bool pm25Bad = (d.pm25 > PM25_THRESH_HEALTH);
  
  int badCount = (co2Bad?1:0) + (nh3Bad?1:0) + (bznBad?1:0) + (pm25Bad?1:0);
  
  if (badCount == 0) {
    return "Udara Bersih";
  } else if (badCount >= 3) {
    return "Kualitas Buruk";
  } else {
    // Tampilkan polutan yang paling berbahaya
    if (nh3Bad) return "NH3 Tinggi";
    if (bznBad) return "Benzene Tinggi"; 
    if (pm25Bad) return "PM2.5 Tinggi";
    if (co2Bad) return "CO2 Tinggi";
  }
  
  return "Udara Bersih";
}

AirQualityData readAirQuality() {
  AirQualityData data;

  // Baca MQ135
  int raw = readADCFiltered(MQ135_PIN);
  float voltage = adcToVolt(raw);
  float rs = computeRS(voltage);
  float ratio = rs / Ro;

  data.raw_sensor_value = raw;
  data.raw_voltage = voltage;
  data.rs_kohm = rs;
  data.ratio_rs_ro = ratio;

  data.co2_ppm = 400.0f + (1.0f - ratio) * 2000.0f;
  data.nh3_ppm = (1.0f - ratio) * 10.0f;
  data.benzene_ppm = (1.0f - ratio) * 5.0f;
  data.alcohol_ppm = (1.0f - ratio) * 50.0f;

  data.co2_ppm = fclamp(data.co2_ppm, 300, 5000);
  data.nh3_ppm = fclamp(data.nh3_ppm, 0, 20);
  data.benzene_ppm = fclamp(data.benzene_ppm, 0, 10);
  data.alcohol_ppm = fclamp(data.alcohol_ppm, 0, 100);
  
  // Baca PM2.5
  data.pm25 = readPM25();
  data.pm25 = fclamp(data.pm25, 0, 500);

  // Tentukan status kualitas udara
  data.air_quality_status = determineAirQualityStatus(data);
  
  data.timestamp = getCurrentTimestamp();
  data.location_id = RT_ID;

  return data;
}

void updateLCD(const AirQualityData& d) {
  lcd.clear();
  
  // Baris 1: PM2.5
  lcd.setCursor(0,0);
  lcd.print("PM2.5: ");
  lcd.print(d.pm25, 1);
  
  // Baris 2: Status udara
  lcd.setCursor(0,1);
  String status = d.air_quality_status;
  if (status.length() > 16) {
    status = status.substring(0, 16);
  }
  lcd.print(status);
}

void displayData(const AirQualityData& d) {
  Serial.println("\n╔══════════════════════════════════╗");
  Serial.println("║     SEMARAK VISION MONITOR    ║");
  Serial.println("╠══════════════════════════════════╣");
  Serial.println("║ Lokasi: " + LOCATION_NAME);
  Serial.println("║ Waktu : " + d.timestamp);
  Serial.println("╠══════════════════════════════════╣");
  Serial.println("║ DATA POLUTAN:");
  Serial.println("║   PM2.5: " + String(d.pm25,1) + " μg/m³");
  Serial.println("║   MQ-135: ");
  Serial.println("║   Raw: " + String(d.raw_sensor_value));
  Serial.println("║   Vout: " + String(d.raw_voltage,3) + " V");
  Serial.println("║   RS: " + String(d.rs_kohm,3) + " kΩ  Ratio: " + String(d.ratio_rs_ro,3));
  Serial.println("║   CO₂: " + String(d.co2_ppm,0) + " ppm");
  Serial.println("║   NH₃: " + String(d.nh3_ppm,2) + " ppm");
  Serial.println("║   Benzene: " + String(d.benzene_ppm,2) + " ppm");
  Serial.println("║   Alcohol: " + String(d.alcohol_ppm,1) + " ppm");
  Serial.println("╠══════════════════════════════════╣");
  Serial.println("║ STATUS: " + d.air_quality_status);
  Serial.println("╚══════════════════════════════════╝");
}

bool detectCigaretteSmoke(const AirQualityData& d) {
  bool smokeCondition = 
      (d.co2_ppm > CO2_THRESH_HEALTH) &&
      (d.nh3_ppm > NH3_THRESH_HEALTH) &&
      (d.benzene_ppm > BZN_THRESH_HEALTH) &&
      (d.pm25 > PM25_THRESH_HEALTH) &&
      (d.alcohol_ppm > ALC_THRESH_SMOKE);

  if (smokeCondition) {
    smokePersistCnt = min(SMOKE_PERSIST_N, smokePersistCnt + 1);
  } else {
    smokePersistCnt = max(0, smokePersistCnt - 1);
  }
  
  Serial.printf("Smoke Detection: Condition=%s, Persist=%d/%d\n", 
                smokeCondition ? "YES" : "NO", smokePersistCnt, SMOKE_PERSIST_N);
  
  return (smokePersistCnt >= SMOKE_PERSIST_N);
}

void sendTelegramAirQualityAlert(const AirQualityData& d, bool co2Bad, bool nh3Bad, bool bznBad, bool pm25Bad) {
  if (WiFi.status() != WL_CONNECTED) return;

  HTTPClient http;
  String url = String("https://api.telegram.org/bot") + TELEGRAM_BOT_TOKEN + "/sendMessage";
  http.begin(url);
  http.addHeader("Content-Type", "application/json");

  String msg = "*Kualitas Udara Menurun*\n\n";
  msg += "*Lokasi:* " + LOCATION_NAME + "\n";
  msg += "*Waktu:* " + d.timestamp + "\n\n";
  
  if (co2Bad) msg += "CO₂: " + String(d.co2_ppm,0) + " ppm (Tidak Sehat)\n";
  if (nh3Bad) msg += "NH₃: " + String(d.nh3_ppm,2) + " ppm (Bahaya)\n";
  if (bznBad) msg += "Benzene: " + String(d.benzene_ppm,2) + " ppm (Bahaya)\n";
  if (pm25Bad) msg += "PM2.5: " + String(d.pm25,1) + " μg/m³ (Tidak Sehat)\n";
  msg += "*PPM Hanya Estimasi*\n";
  
  msg += "\n*Status:* " + d.air_quality_status;

  DynamicJsonDocument doc(1024);
  doc["chat_id"] = TELEGRAM_CHAT_ID;
  doc["text"] = msg;
  doc["parse_mode"] = "Markdown";

  String payload; serializeJson(doc, payload);
  int code = http.POST(payload);
  if (code == 200) Serial.println("Telegram Air Quality alert terkirim");
  else Serial.println(String("Telegram Air Quality fail: ") + code);
  
  http.end();
}

void sendTelegramSmokeAlert(const AirQualityData& d) {
  if (WiFi.status() != WL_CONNECTED) return;

  HTTPClient http;
  String url = String("https://api.telegram.org/bot") + TELEGRAM_BOT_TOKEN + "/sendMessage";
  http.begin(url);
  http.addHeader("Content-Type", "application/json");

  String msg = "*Dugaan Asap Rokok Terdeteksi*\n\n";
  msg += "*Lokasi:* " + LOCATION_NAME + "\n";
  msg += "*Waktu:* " + d.timestamp + "\n\n";
  msg += "*Nilai Polutan:*\n";
  msg += "CO₂: " + String(d.co2_ppm,0) + " ppm\n";
  msg += "NH₃: " + String(d.nh3_ppm,2) + " ppm\n";
  msg += "Benzene: " + String(d.benzene_ppm,2) + " ppm\n";
  msg += "PM2.5: " + String(d.pm25,1) + " μg/m³\n";
  msg += "Alcohol: " + String(d.alcohol_ppm,1) + " ppm\n";
  msg += "*PPM Hanya Estimasi*\n\n";

  DynamicJsonDocument doc(1024);
  doc["chat_id"] = TELEGRAM_CHAT_ID;
  doc["text"] = msg;
  doc["parse_mode"] = "Markdown";

  String payload; serializeJson(doc, payload);
  int code = http.POST(payload);
  if (code == 200) Serial.println("Telegram SMOKE alert terkirim");
  else Serial.println(String("Telegram SMOKE fail: ") + code);
  
  http.end();
}

void checkAirQualityAlert(const AirQualityData& d) {
  bool co2Bad = (d.co2_ppm > CO2_THRESH_HEALTH);
  bool nh3Bad = (d.nh3_ppm > NH3_THRESH_HEALTH);
  bool bznBad = (d.benzene_ppm > BZN_THRESH_HEALTH);
  bool pm25Bad = (d.pm25 > PM25_THRESH_HEALTH);
  
  bool needsAlert = co2Bad || nh3Bad || bznBad || pm25Bad;
  unsigned long now = millis();

  if (!airQualityAlertInitialized) {
    if (needsAlert) {
      airQualityAlertInitialized = true;
      lastAirQualityAlert = now - AIR_QUALITY_ALERT_COOLDOWN; 
      Serial.println("ALERT AWAL: Kondisi buruk terdeteksi");
      alertBuzzer();
      sendTelegramAirQualityAlert(d, co2Bad, nh3Bad, bznBad, pm25Bad);
      espnowSendTrigger(1);
    }
    return;
  }

  if (needsAlert && (now - lastAirQualityAlert >= AIR_QUALITY_ALERT_COOLDOWN)) {
    Serial.println("Kualitas udara buruk");
    alertBuzzer();
    espnowSendTrigger(1);
    sendTelegramAirQualityAlert(d, co2Bad, nh3Bad, bznBad, pm25Bad);
    lastAirQualityAlert = now;
  }
}

void checkSmokeAlert(const AirQualityData& d) {
  unsigned long now = millis();

  bool isSmoke = detectCigaretteSmoke(d);
  lastIsSmoke = isSmoke;

  if (!smokeAlertInitialized) {
    if (isSmoke) {
      smokeAlertInitialized = true;
      lastSmokeAlert = now - SMOKE_ALERT_COOLDOWN;
      Serial.println("ALERT AWAL: Dugaan asap rokok");
      alertBuzzer();
      sendTelegramSmokeAlert(d);
      espnowSendTrigger(1);
    }
    return;
  }

  if (isSmoke && (now - lastSmokeAlert >= SMOKE_ALERT_COOLDOWN)) {
    Serial.println("Asap rokok terdeteksi");
    alertBuzzer();
    sendTelegramSmokeAlert(d);
    espnowSendTrigger(1);
    lastSmokeAlert = now;
  }
}

void alertBuzzer() {
  for (int i=0;i<3;i++){
    digitalWrite(BUZZER_PIN, HIGH); delay(200);
    digitalWrite(BUZZER_PIN, LOW);  delay(200);
  }
}

void updateStatusLEDs(const AirQualityData& d, bool smoke) {
  String status = d.air_quality_status;
  
  bool red = smoke || 
             status == "Kualitas Buruk" || 
             status == "NH3 Tinggi" || 
             status == "Benzene Tinggi";
  
  bool yellow = !red && (status == "CO2 Tinggi" || status == "PM2.5 Tinggi");
  
  bool green = !red && !yellow;
  
  digitalWrite(LED_GREEN, green ? HIGH : LOW);
  digitalWrite(LED_YELLOW, yellow ? HIGH : LOW);
  digitalWrite(LED_RED, red ? HIGH : LOW);
}

void sendToFirebase(const AirQualityData& d) {
  if (gUID.isEmpty()) return;
  String path = "/air_quality/history/" + gUID + "/" + String(millis());
  FirebaseJson json;

  json.set("timestamp", d.timestamp);
  json.set("location_id", d.location_id);
  json.set("location_name", LOCATION_NAME);
  json.set("latitude", LATITUDE);
  json.set("longitude", LONGITUDE);

  // data polutan
  json.set("co2_ppm", d.co2_ppm);
  json.set("nh3_ppm", d.nh3_ppm);
  json.set("benzene_ppm", d.benzene_ppm);
  json.set("pm25", d.pm25);
  json.set("alcohol_ppm", d.alcohol_ppm);

  // raw data
  json.set("raw_sensor_value", d.raw_sensor_value);
  json.set("raw_voltage", d.raw_voltage);
  json.set("rs_kohm", d.rs_kohm);
  json.set("ratio_rs_ro", d.ratio_rs_ro);

  // status
  json.set("air_quality_status", d.air_quality_status);
  json.set("smoke_detected", lastIsSmoke);

  if (Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json))
    Serial.println("History -> Firebase");
  else
    Serial.println(String("History err: ") + fbdo.errorReason().c_str());
}

void updateCurrentData(const AirQualityData& d) {
  if (gUID.isEmpty()) return;
  String path = "/air_quality/current/" + gUID;
  FirebaseJson json;

  json.set("timestamp", d.timestamp);
  json.set("location_id", d.location_id);
  json.set("location_name", LOCATION_NAME);
  json.set("latitude", LATITUDE);
  json.set("longitude", LONGITUDE);

  json.set("co2_ppm", d.co2_ppm);
  json.set("nh3_ppm", d.nh3_ppm);
  json.set("benzene_ppm", d.benzene_ppm);
  json.set("pm25", d.pm25);
  json.set("alcohol_ppm", d.alcohol_ppm);

  json.set("air_quality_status", d.air_quality_status);
  json.set("smoke_detected", lastIsSmoke);
  json.set("device_status", "online");

  if (Firebase.RTDB.setJSON(&fbdo, path.c_str(), &json))
    Serial.println("Current -> Firebase");
  else
    Serial.println(String("Current err: ") + fbdo.errorReason().c_str());
}

String getCurrentTimestamp() {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    unsigned long s = millis()/1000UL;
    unsigned long hh = (s/3600UL)%24UL;
    unsigned long mm = (s/60UL)%60UL;
    unsigned long ss = s%60UL;
    char buf[24];
    sprintf(buf, "OFFLINE %02lu:%02lu:%02lu", hh, mm, ss);
    return String(buf);
  }
  char buffer[25];
  strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", &timeinfo);
  return String(buffer);
}