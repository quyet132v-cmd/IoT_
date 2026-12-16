#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <LittleFS.h>
#include <LiquidCrystal_I2C.h>
#include <ArduinoJson.h>
#include <Preferences.h>
#include <atomic>
#include <time.h>
#include "GoogleRoots.h"
#include "ModelMQ135.h"
#include "FastAlarm.h"
#include <esp_timer.h>
#include <ctype.h>
#include <esp_system.h>
#include <stddef.h>

const uint32_t SAMPLE_INTERVAL_MS = 1000;
const uint32_t CHECKPOINT_INTERVAL_MS = 30000;
const char* CHECKPOINT_FILE = "/predict_active.bin";
const char* CHECKPOINT_TEMP = "/predict_active.tmp";
const char* WINDOW_PREFIX = "/predict_w_";
const char* PROGRESS_PREFIX = "/predict_p_";

// Bat day du lieu len Google Sheets (30 phut dau, sau do moi 5 phut 1 lan).
const bool SEND_TO_SHEETS = true;
bool sheetsActive = SEND_TO_SHEETS;
const char* WIFI_SSID = "Bui";
const char* WIFI_PASS = "12341234";
const char* WEBAPP_URL = "https://script.google.com/macros/s/AKfycbyq-1DoGfn0yyMHdzpKfq_BJzpIGgggIVqiyu5Vis4AFS7ZhK9wjRi0Z7tHk58n6B3IWg/exec";
const char* API_TOKEN = "MQ-135";
const char* DEVICE_ID = "ESP32S3_01";
const char* ENVIRONMENT = "Indoor_01";

// Gui tin nhan canh bao ve dien thoai qua Telegram Bot khi phat hien bat thuong.
const bool ENABLE_TELEGRAM_ALERT = true;
const char* TELEGRAM_BOT_TOKEN = "9081441743:AAFkF1djEHzBMmqnOUMN9evxAqMnfSWIpSg";
const char* TELEGRAM_CHAT_ID = "5518214633";
const uint32_t TELEGRAM_COOLDOWN_MS = 60000;  // Toi thieu 60s giua 2 tin nhan canh bao

const bool ENABLE_FAST_BUZZER = true;
const bool ENABLE_ML_BUZZER = true;
const uint32_t FAST_WARMUP_MS = 60000;
const uint32_t MODE_HOLD_MS = 2000;
const uint32_t LCD_RECOVER_HOLD_MS = 2000;
const uint32_t LCD_REFRESH_MS = 1000;
const uint32_t LCD_RETRY_MS = 5000;
const uint32_t LCD_I2C_HZ = 100000;
const uint16_t LCD_I2C_TIMEOUT_MS = 20;
const uint8_t LCD_ADDR = 0x27;
const bool FORMAT_FS_ON_FAIL = false;

// SW1 = MUTE, SW2 = MODE (both active LOW).
const int MQ_PIN = 4, BUZZER = 5, MODE = 15, MUTE = 16, SDA_PIN = 11, SCL_PIN = 12;
const int LED_GREEN = 38; 
const int LED_RED = 37;    
// N8R8/N16R8: IO37 is connected to Octal PSRAM. Disconnect LED from IO37.
 // Move LED2/R3 to IO13 and set LED_RED = 13 for these modules.
 // Only enable IO37 on a module verified to have this pin available.
constexpr bool GPIO37_AVAILABLE_ON_THIS_BOARD = false;
constexpr bool RED_LED_ENABLED = LED_RED != 37 || GPIO37_AVAILABLE_ON_THIS_BOARD;

LiquidCrystal_I2C lcd(LCD_ADDR, 16, 2);
bool lcdOnline = false;
bool lcdWireStarted = false;
uint32_t lastLcdProbeMs = 0;
String lcdCache[2];
bool lcdCacheValid[2] = {false, false};
SemaphoreHandle_t fsLock = nullptr;
std::atomic<unsigned> sent{0};
std::atomic<bool> queueDirty{true};
bool flashError = false;
std::atomic<bool> muted{false};
std::atomic<bool> mlAlertActive{false};
// Hang doi rieng: giu thong bao cho den khi Telegram xac nhan da gui.
struct TelegramAlert {
  char text[384];
};
QueueHandle_t telegramQueue = nullptr;
const uint8_t TELEGRAM_QUEUE_LENGTH = 12;
const uint32_t TELEGRAM_RETRY_MS = 15000;
int page = 0, adc = 0;
uint32_t lastEpoch = 0;
uint32_t lastCheckpointMs = 0;
uint32_t missedSeconds = 0;

struct AdcPacket {
  uint32_t epoch;
  uint16_t value;
  uint32_t sampleMs;
};
QueueHandle_t adcQueue = nullptr;
std::atomic<uint32_t> queueDrops{0};
std::atomic<uint32_t> samplerLate{0};
std::atomic<uint32_t> samplerTotal{0};
std::atomic<uint32_t> duplicateEpochDrops{0};
std::atomic<uint32_t> backwardClockDrops{0};
int64_t localStartUs = 0;
uint32_t fastStartMs = 0;

mqfast::Alarm fastAlarm;  // Only the ADC task updates it after setup.
std::atomic<mqfast::State> fastState{mqfast::State::Warming};
std::atomic<bool> fastCalibrationRequest{false}, fastCalibrationRejected{false};
std::atomic<unsigned> fastMedian{0}, fastCalibrationCount{0};
std::atomic<uint32_t> fastPendingRange{0};
Preferences fastPreferences;
bool fastStorageReady = false;
char fastRangeKey[12];
inline uint16_t scaleAdcToModel(uint16_t rawAdc) {
  return uint16_t(200u + (uint32_t(rawAdc) * 700u) / 4095u);
}

void queueTelegramAlert(const String& msg) {
  if (!ENABLE_TELEGRAM_ALERT) return;
  if (strcmp(TELEGRAM_BOT_TOKEN, "DIEN_BOT_TOKEN_CUA_BAN") == 0 ||
      strcmp(TELEGRAM_CHAT_ID, "DIEN_CHAT_ID_CUA_BAN") == 0) {
    return;
  }
  if (!telegramQueue) {
    Serial.println("[TELEGRAM] Queue unavailable");
    return;
  }
  TelegramAlert alert{};
  msg.toCharArray(alert.text, sizeof(alert.text));
  if (xQueueSend(telegramQueue, &alert, 0) != pdTRUE)
    Serial.println("[TELEGRAM] Queue full; new alert not queued");
  else
    Serial.println("[TELEGRAM] Alert queued");
}

void restoreFastRange() {
  const String scope = String(DEVICE_ID) + "/" + ENVIRONMENT + "/adc12_fast1";
  uint32_t key = 2166136261u;
  for (size_t i = 0; i < scope.length(); ++i) key = (key ^ uint8_t(scope[i])) * 16777619u;
  snprintf(fastRangeKey, sizeof(fastRangeKey), "r%08lx", (unsigned long)key);
  fastStorageReady = fastPreferences.begin("mq135_fast", false);
  if (!fastStorageReady) {
    Serial.println("[FAST] NVS unavailable; calibration can be used until power-off");
    return;
  }
  const uint32_t packed = fastPreferences.getUInt(fastRangeKey, 0);
  if (fastAlarm.restoreRange(packed)) {
    const auto bounds = fastAlarm.range();
    Serial.printf("[FAST] Restored ADC range %u..%u\n", (unsigned)bounds.low, (unsigned)bounds.high);
  }
}
uint32_t measurementEpoch() {
  if (!sheetsActive) {
    return 1800u + uint32_t((esp_timer_get_time() - localStartUs) / 1000000);
  }
  const time_t now = time(nullptr);
  return now >= 1735689600 ? uint32_t(now) : 0;
}

void adcSamplerTask(void*) {
  const TickType_t interval = pdMS_TO_TICKS(SAMPLE_INTERVAL_MS);
  TickType_t wakeTick = xTaskGetTickCount();
  uint32_t priorMs = 0;
  bool warmed = false;
  for (;;) {
    vTaskDelayUntil(&wakeTick, interval);
    const uint32_t sampleMs = millis();
    if (priorMs && (uint32_t)(sampleMs - priorMs) > 1500) ++samplerLate;
    priorMs = sampleMs;
    const uint16_t value = (uint16_t)analogRead(MQ_PIN);
    warmed = warmed || sampleMs - fastStartMs >= FAST_WARMUP_MS;
    if (warmed) {
      if (fastCalibrationRequest.exchange(false) && fastAlarm.state() != mqfast::State::Calibrating)
        fastAlarm.beginCalibration();
      const auto update = fastAlarm.push(value, sampleMs);
      fastMedian.store(fastAlarm.median());
      fastCalibrationCount.store(fastAlarm.calibrationCount());
      if (update == mqfast::Update::SavedRangeReady) fastPendingRange.store(fastAlarm.range().packed());
      if (update == mqfast::Update::CalibrationRejected) fastCalibrationRejected.store(true);
      fastState.store(fastAlarm.state());
    }

    const uint32_t epoch = measurementEpoch();
    if (!epoch) continue;
    AdcPacket pkt{epoch, value, sampleMs};
    ++samplerTotal;
    if (xQueueSend(adcQueue, &pkt, 0) != pdTRUE) ++queueDrops;
  }
}
struct Window {
  uint32_t start = 0;
  unsigned count = 0;
  int low = 4095, high = 0;
  double mean = 0, m2 = 0;
  uint32_t saturated = 0, zero = 0, gaps = 0;
  void add(int x) {
    ++count;
    if (x < low) low = x;
    if (x > high) high = x;
    if (x >= 900) ++saturated;
    if (x <= 200) ++zero;
    double delta = x - mean;
    mean += delta / count;
    m2 += delta * (x - mean);
  }
};
Window current;

struct Checkpoint {
  uint32_t magic = 0x514D3135;   // "QM15"
  uint32_t version = 1;
  Window window{};
  uint32_t lastSampleEpoch = 0;
  uint32_t checksum = 0;
};

uint32_t checksumOf(const struct Checkpoint &c) {
  const uint8_t *p = reinterpret_cast<const uint8_t*>(&c);
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < offsetof(Checkpoint, checksum); ++i)
    h = (h ^ p[i]) * 16777619u;
  return h;
}

bool writeCheckpoint() {
  if (!current.count) return true;
  Checkpoint c;
  c.window = current;
  c.lastSampleEpoch = lastEpoch;
  c.checksum = checksumOf(c);
  if (xSemaphoreTake(fsLock, pdMS_TO_TICKS(100)) != pdTRUE) return false;
  File f = LittleFS.open(CHECKPOINT_TEMP, FILE_WRITE);
  bool ok = false;
  if (f) {
    ok = f.write(reinterpret_cast<const uint8_t*>(&c), sizeof(c)) == sizeof(c);
    f.close();
    if (ok) ok = LittleFS.rename(CHECKPOINT_TEMP, CHECKPOINT_FILE);
  }
  xSemaphoreGive(fsLock);
  return ok;
}

void restoreCheckpoint() {
  if (xSemaphoreTake(fsLock, pdMS_TO_TICKS(1000)) != pdTRUE) return;
  File f = LittleFS.open(CHECKPOINT_FILE, FILE_READ);
  Checkpoint c;
  bool found = bool(f);
  bool ok = false;
  if (f) {
    ok = f.size() == sizeof(c) && f.readBytes(reinterpret_cast<char*>(&c), sizeof(c)) == sizeof(c);
    f.close();
    ok = ok && c.magic == 0x514D3135 && c.version == 1 &&
         c.window.count > 0 && c.window.count <= 1800 &&
         c.window.start >= 1735689600 && c.window.start % 1800 == 0 &&
         c.lastSampleEpoch >= c.window.start &&
         c.lastSampleEpoch < c.window.start + 1800 &&
         c.checksum == checksumOf(c);
  }
  xSemaphoreGive(fsLock);
  if (ok) {
    current = c.window;
    lastEpoch = c.lastSampleEpoch;
    Serial.printf("[RESTORE] Window=%lu, samples=%u, last=%lu\n",
                  (unsigned long)current.start, current.count, (unsigned long)lastEpoch);
  } else if (found) {
    Serial.println("[RESTORE] Invalid checkpoint, ignored; check LittleFS");
  }
}

void clearCheckpoint() {
  if (xSemaphoreTake(fsLock, pdMS_TO_TICKS(100)) != pdTRUE) return;
  LittleFS.remove(CHECKPOINT_FILE);
  xSemaphoreGive(fsLock);
}

const uint32_t ML_WINDOW_SECONDS = 1800;  // 30 phut dau
const uint32_t ML_STEP_SECONDS = 300;     // Tiep theo moi 5 phut 1 lan
const unsigned ML_MIN_SAMPLES = 1710;
uint32_t mlEpochs[ML_WINDOW_SECONDS] = {};
uint16_t mlValues[ML_WINDOW_SECONDS] = {};
uint32_t mlLatestEpoch = 0, mlNextEpoch = 0;
const char* rollingResult = "READY";

unsigned rollingSampleCount() {
  if (!mlLatestEpoch) return 0;
  const uint32_t from = mlLatestEpoch >= ML_WINDOW_SECONDS - 1
    ? mlLatestEpoch - (ML_WINDOW_SECONDS - 1) : 0;
  unsigned n = 0;
  for (unsigned i = 0; i < ML_WINDOW_SECONDS; ++i) {
    const uint32_t t = mlEpochs[i];
    if (t && t >= from && t <= mlLatestEpoch) ++n;
  }
  return n;
}
bool queueRollingWindowToSheets(const struct Window& stats, uint32_t windowStart, const char* resultLabel,
                                float score, bool hasScore) {
  if (!sheetsActive) return true;
  const String path = String(WINDOW_PREFIX) + String(windowStart) + ".json";
  if (xSemaphoreTake(fsLock, pdMS_TO_TICKS(500)) != pdTRUE) return false;
  const bool exists = LittleFS.exists(path);
  xSemaphoreGive(fsLock);
  if (exists) {
    queueDirty = true;
    return true;
  }

  JsonDocument d;
  d["device"] = DEVICE_ID;
  d["environment"] = ENVIRONMENT;
  d["start"] = windowStart;
  d["count"] = stats.count;
  d["min"] = stats.low;
  d["max"] = stats.high;
  d["mean"] = stats.mean;
  d["std"] = stats.count > 0 ? sqrt(stats.m2 / stats.count) : 0.0;
  d["modelVersion"] = mqmodel::kVersion;
  d["trainedWindows"] = mqmodel::kTrainingWindows;
  d["ml"] = resultLabel;
  d["ketLuan"] = strcmp(resultLabel, "ALERT") == 0 ? "BAT THUONG"
               : (strcmp(resultLabel, "OK") == 0 ? "BINH THUONG" : "THIEU MAU");
  if (hasScore) {
    d["ifScore"] = score;
    d["ifThreshold"] = mqmodel::kThreshold;
  }
  d["satCount"] = stats.saturated;
  d["zeroCount"] = stats.zero;
  d["gapSeconds"] = stats.gaps;
  d["samplerLateTotal"] = samplerLate.load();
  d["queueDropsTotal"] = queueDrops.load();

  String body;
  serializeJson(d, body);
  if (xSemaphoreTake(fsLock, pdMS_TO_TICKS(500)) != pdTRUE) return false;
  File f = LittleFS.open("/predict_window.tmp", FILE_WRITE);
  bool ok = false;
  if (f) {
    ok = f.print(body) == body.length();
    f.close();
    if (ok) ok = LittleFS.rename("/predict_window.tmp", path);
  }
  xSemaphoreGive(fsLock);
  if (ok) {
    queueDirty = true;
    Serial.printf("[SHEETS QUEUE] %s (%s) start=%lu N=%u\n",
                  path.c_str(), d["ketLuan"].as<const char*>(),
                  (unsigned long)windowStart, stats.count);
  } else {
    flashError = true;
  }
  return ok;
}

void rollingAdd(uint32_t epoch, uint16_t value) {
  if (!epoch || (mlLatestEpoch && epoch <= mlLatestEpoch)) return;
  const unsigned slot = epoch % ML_WINDOW_SECONDS;
  mlEpochs[slot] = epoch;
  mlValues[slot] = value;
  mlLatestEpoch = epoch;
  if (!mlNextEpoch) mlNextEpoch = epoch + ML_WINDOW_SECONDS - 1;  // 30 phut dau tien
  if (epoch < mlNextEpoch) return;
  mlNextEpoch = epoch + ML_STEP_SECONDS;  // Tiep theo moi 5 phut 1 lan

  const uint32_t from = epoch - (ML_WINDOW_SECONDS - 1);
  Window stats{};
  stats.start = from;
  for (unsigned i = 0; i < ML_WINDOW_SECONDS; ++i) {
    const uint32_t t = mlEpochs[i];
    if (t && t >= from && t <= epoch) stats.add(mlValues[i]);
  }
  if (stats.count < ML_MIN_SAMPLES) {
    rollingResult = "SHORT";
    mlAlertActive.store(false);
    Serial.printf("[ML5] SHORT N=%u/1800; no inference\n", stats.count);
    queueRollingWindowToSheets(stats, from, rollingResult, 0.0f, false);
    return;
  }
  const float stdVal = float(sqrt(stats.m2 / stats.count));
  const mqmodel::Features x = {{float(stats.mean), float(stats.low), float(stats.high), stdVal}};
  const int64_t started = esp_timer_get_time();
  const double score = mqmodel::score(x);
  const double elapsed = (esp_timer_get_time() - started) / 1000.0;
  const bool isAlert = score > mqmodel::kThreshold;
  rollingResult = isAlert ? "ALERT" : "OK";
  mlAlertActive.store(isAlert);
  Serial.printf("[ML5] %s (%s) N=%u/1800 mean=%.2f min=%d max=%d std=%.2f score=%.6f threshold=%.6f infer_ms=%.3f\n",
    rollingResult, isAlert ? "BAT THUONG" : "BINH THUONG",
    stats.count, stats.mean, stats.low, stats.high, stdVal,
    score, mqmodel::kThreshold, elapsed);

  queueRollingWindowToSheets(stats, from, rollingResult, score, true);
  if (isAlert) {
    String msg = "CANH BAO BAT THUONG (ML 5p)\n";
    msg += "Thiet bi: " + String(DEVICE_ID) + " (" + String(ENVIRONMENT) + ")\n";
    msg += "ADC mean: " + String(stats.mean, 1) + " (min=" + String(stats.low) + ", max=" + String(stats.high) + ")\n";
    msg += "Score: " + String(score, 4) + " > Nguong " + String(mqmodel::kThreshold, 4);
    queueTelegramAlert(msg);
  }
}

void buzzerTask(void*) {
  bool wasAlert = false, pinHigh = false;
  uint32_t alertStarted = 0;
  for (;;) {
    const uint32_t now = millis();
    const bool fastAlert = ENABLE_FAST_BUZZER && fastState.load() == mqfast::State::Alert;
    const bool mlAlert = ENABLE_ML_BUZZER && mlAlertActive.load();
    const bool anyAlert = fastAlert || mlAlert;
    if (anyAlert && !wasAlert) alertStarted = now;
    wasAlert = anyAlert;

    const bool isMuted = muted.load();
    const bool pulse = anyAlert && ((now - alertStarted) % 2000 < 800);
    const bool sound = !isMuted && pulse;
    if (sound != pinHigh) {
      digitalWrite(BUZZER, sound ? HIGH : LOW);
      pinHigh = sound;
    }
    vTaskDelay(pdMS_TO_TICKS(25));
  }
}

void invalidateLcdCache() {
  lcdCacheValid[0] = false;
  lcdCacheValid[1] = false;
}

bool lcdResponds() {
  if (!lcdWireStarted) return false;
  Wire.beginTransmission(LCD_ADDR);
  return Wire.endTransmission() == 0;
}

void markLcdOffline() {
  if (lcdOnline) Serial.println("[LCD] I2C no ACK; will retry");
  lcdOnline = false;
  invalidateLcdCache();
  lastLcdProbeMs = millis();
}

bool recoverLcd() {
  invalidateLcdCache();
  lcdOnline = false;
  if (lcdWireStarted) Wire.end();
  lcdWireStarted = Wire.begin(SDA_PIN, SCL_PIN, LCD_I2C_HZ);
  if (lcdWireStarted) Wire.setTimeOut(LCD_I2C_TIMEOUT_MS);
  if (!lcdResponds()) {
    lastLcdProbeMs = millis();
    Serial.println("[LCD] No ACK at 0x27; check VCC/GND/SDA/SCL");
    return false;
  }
  lcd.init();
  Wire.setClock(LCD_I2C_HZ);
  Wire.setTimeOut(LCD_I2C_TIMEOUT_MS);
  lcd.backlight();
  lcdOnline = lcdResponds();
  lastLcdProbeMs = millis();
  Serial.println(lcdOnline ? "[LCD] Reinitialized" : "[LCD] Init failed; retry later");
  return lcdOnline;
}

void serviceLcd() {
  if (uint32_t(millis() - lastLcdProbeMs) < LCD_RETRY_MS) return;
  lastLcdProbeMs = millis();
  if (!lcdOnline) {
    recoverLcd();
  } else if (!lcdResponds()) {
    markLcdOffline();
  }
}

void lcdRow(int row, String s) {
  if (row < 0 || row > 1 || !lcdOnline) return;
  s.remove(16);
  while (s.length() < 16) s += ' ';
  if (lcdCacheValid[row] && lcdCache[row] == s) return;
  if (!lcdResponds()) { markLcdOffline(); return; }
  lcd.setCursor(0, row);
  lcd.print(s);
  if (!lcdResponds()) { markLcdOffline(); return; }
  lcdCache[row] = s;
  lcdCacheValid[row] = true;
}

String readOldest(String &body) {
  String path;
  xSemaphoreTake(fsLock, portMAX_DELAY);
  File root = LittleFS.open("/");
  if (root) {
    File f = root.openNextFile();
    while (f) {
      String name = f.name();
      if (!name.startsWith("/")) name = "/" + name;
      const bool windowFile = name.startsWith(WINDOW_PREFIX);
      const bool valid = (windowFile || name.startsWith(PROGRESS_PREFIX)) && name.endsWith(".json");
      if (valid) {
        const bool previousWindow = path.startsWith(WINDOW_PREFIX);
        if (!path.length() || (windowFile && !previousWindow) ||
            (windowFile == previousWindow && name < path)) path = name;
      }
      f.close();
      f = root.openNextFile();
    }
    root.close();
  }
  if (path.length()) {
    File f = LittleFS.open(path, FILE_READ);
    if (f) { body = f.readString(); f.close(); }
  }
  xSemaphoreGive(fsLock);
  return path;
}

bool upload(const String &body) {
  JsonDocument d;
  if (deserializeJson(d, body)) {
    Serial.println("[UPLOAD FAIL] Invalid JSON in Flash; manual inspection required");
    return false;
  }
  const String id = String(d["device"].as<const char*>()) + "_" + d["start"].as<uint32_t>();
  d["token"] = API_TOKEN;
  String payload, response;
  serializeJson(d, payload);
  WiFiClientSecure client;
  client.setCACert(GOOGLE_ROOTS);
  HTTPClient http;
  if (!http.begin(client, WEBAPP_URL)) {
    Serial.println("[UPLOAD FAIL] Cannot begin HTTPS connection");
    return false;
  }
  http.setTimeout(12000);
  const char* keys[] = {"Location"};
  http.collectHeaders(keys, 1);
  http.addHeader("Content-Type", "application/json");
  int status = http.POST(payload);
  String location = http.header("Location");
  Serial.printf("[HTTP] POST=%d redirect=%d\n", status, location.length() > 0);
  if (status < 0) Serial.printf("[HTTP ERR] %s\n", http.errorToString(status).c_str());
  if (status == 200) response = http.getString();
  http.end();
  if ((status == 302 || status == 303) && location.startsWith("https://script.googleusercontent.com/")) {
    if (!http.begin(client, location)) {
      Serial.println("[UPLOAD FAIL] Cannot follow Google redirect");
      return false;
    }
    http.setTimeout(12000);
    status = http.GET();
    Serial.printf("[HTTP] REDIRECT GET=%d\n", status);
    if (status < 0) Serial.printf("[HTTP ERR] %s\n", http.errorToString(status).c_str());
    if (status == 200) response = http.getString();
    http.end();
  }
  JsonDocument ack;
  if (status != 200 || deserializeJson(ack, response)) {
    Serial.printf("[UPLOAD FAIL] HTTP=%d response_len=%u; kept in Flash\n", status, (unsigned)response.length());
    if (response.length()) Serial.printf("[SERVER REPLY] %.160s\n", response.c_str());
    return false;
  }
  if (!ack["ok"].as<bool>() || ack["id"].as<String>() != id) {
    const String serverError = ack["error"].as<String>();
    const String replyId = ack["id"].as<String>();
    Serial.printf("[UPLOAD REJECTED] reason=%s idMatch=%d; kept in Flash\n",
      serverError.c_str(), replyId == id);
    return false;
  }
  return true;
}

bool sendTelegramMessage(const String& text) {
  WiFiClientSecure client;
  client.setInsecure();  // api.telegram.org su dung chung chi rieng khac GoogleRoots
  HTTPClient http;
  const String url = "https://api.telegram.org/bot" + String(TELEGRAM_BOT_TOKEN) + "/sendMessage";
  if (!http.begin(client, url)) {
    Serial.println("[TELEGRAM] Cannot begin HTTPS");
    return false;
  }
  http.setTimeout(10000);
  http.addHeader("Content-Type", "application/json");
  JsonDocument doc;
  doc["chat_id"] = TELEGRAM_CHAT_ID;
  doc["text"] = text;
  String payload;
  serializeJson(doc, payload);
  const int code = http.POST(payload);
  http.end();
  Serial.printf("[TELEGRAM] HTTP=%d\n", code);
  return code == 200;
}

void uploader(void*) {
  uint32_t lastTelegramMs = 0, lastTelegramAttemptMs = 0;
  bool sentTelegram = false, attemptedTelegram = false;
  for (;;) {
    if (WiFi.status() == WL_CONNECTED) {
      const uint32_t now = millis();
      if (telegramQueue &&
          (!sentTelegram || now - lastTelegramMs >= TELEGRAM_COOLDOWN_MS) &&
          (!attemptedTelegram || now - lastTelegramAttemptMs >= TELEGRAM_RETRY_MS)) {
        TelegramAlert alert{};
        if (xQueuePeek(telegramQueue, &alert, 0) == pdTRUE) {
          attemptedTelegram = true;
          if (sendTelegramMessage(String(alert.text))) {
            // Only the uploader removes messages; a failed send retains the head.
            xQueueReceive(telegramQueue, &alert, 0);
            sentTelegram = true;
            lastTelegramMs = millis();
            Serial.println("[TELEGRAM] Sent");
          } else {
            Serial.println("[TELEGRAM] Retry; alert remains queued");
          }
          lastTelegramAttemptMs = millis();
        }
      }
      if (time(nullptr) >= 1735689600 && queueDirty.exchange(false)) {
        String body;
        String path = readOldest(body);
        if (path.length()) {
          Serial.printf("[UPLOAD TRY] %s\n", path.c_str());
          if (upload(body)) {
            Serial.printf("[UPLOAD OK] %s\n", path.c_str());
            xSemaphoreTake(fsLock, portMAX_DELAY);
            if (LittleFS.remove(path)) ++sent;
            xSemaphoreGive(fsLock);
          } else {
            Serial.printf("[UPLOAD RETRY] %s; data stays in Flash\n", path.c_str());
            vTaskDelay(pdMS_TO_TICKS(20000));
          }
          queueDirty = true;
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

bool consumePacket(const struct AdcPacket& pkt) {
  if (lastEpoch && pkt.epoch <= lastEpoch) {
    if (pkt.epoch == lastEpoch) ++duplicateEpochDrops;
    else ++backwardClockDrops;
    if (pkt.epoch < lastEpoch) {
      static uint32_t lastClockWarning = 0;
      if (millis() - lastClockWarning > 10000) {
        lastClockWarning = millis();
        Serial.printf("[CLOCK] packet=%lu <= last=%lu; waiting for synchronized time\n",
          (unsigned long)pkt.epoch, (unsigned long)lastEpoch);
      }
    }
    return true;
  }
  const uint32_t start = pkt.epoch - pkt.epoch % 1800;
  if (current.count && current.start != start) {
    if (sheetsActive) clearCheckpoint();
    current = Window{};
    Serial.printf("[WINDOW] Next local window %lu; sample-queue=%u\n",
      (unsigned long)start, (unsigned)uxQueueMessagesWaiting(adcQueue));
  }
  if (current.count && current.start == start && lastEpoch && pkt.epoch > lastEpoch + 1) {
    const uint32_t lost = pkt.epoch - lastEpoch - 1;
    current.gaps += lost;
    missedSeconds += lost;
    Serial.printf("[GAP] %lu missing UTC seconds in window=%lu\n",
      (unsigned long)lost, (unsigned long)start);
  }
  const uint16_t modelValue = scaleAdcToModel(pkt.value);
  adc = modelValue;
  current.start = start;
  current.add(modelValue);
  lastEpoch = pkt.epoch;
  rollingAdd(pkt.epoch, modelValue);
  flashError = false;
  if (sheetsActive && pkt.sampleMs - lastCheckpointMs >= CHECKPOINT_INTERVAL_MS) {
    if (writeCheckpoint()) lastCheckpointMs = pkt.sampleMs;
    else Serial.println("[CHECKPOINT] Save failed - retry in later samples");
  }
  if (current.count == 1 || current.count % 60 == 0) {
    Serial.printf("[SAMPLE] N=%u ADC_200_900=%d (raw=%u) Mean=%.1f SAT=%lu ZERO=%lu GAPS=%lu "
      "TAKEN=%lu Q=%u QDROP=%lu LATE=%lu DUP=%lu CLOCKBACK=%lu WiFi=%d\n",
      current.count, adc, (unsigned)pkt.value, current.mean,
      (unsigned long)current.saturated, (unsigned long)current.zero,
      (unsigned long)current.gaps, (unsigned long)samplerTotal.load(),
      (unsigned)uxQueueMessagesWaiting(adcQueue),
      (unsigned long)queueDrops.load(), (unsigned long)samplerLate.load(),
      (unsigned long)duplicateEpochDrops.load(),
      (unsigned long)backwardClockDrops.load(), (int)WiFi.status());
  }
  return true;
}

// Bat thuong (Fast Alarm hoac ML Alert): LED do sang + coi keu.
// Binh thuong: LED xanh sang + coi tat.
void updateStatusLeds() {
  const auto fast = fastState.load();
  const bool alert = (fast == mqfast::State::Alert) || mlAlertActive.load();
  if (RED_LED_ENABLED) digitalWrite(LED_RED, alert ? HIGH : LOW);
  digitalWrite(LED_GREEN, alert ? LOW : HIGH);
}

void setup() {
  Serial.begin(115200);
  delay(250);
  Serial.printf("[BOOT] Reset reason=%d; uptime-ms=%lu\n",
      (int)esp_reset_reason(), (unsigned long)millis());
  pinMode(BUZZER, OUTPUT); digitalWrite(BUZZER, LOW);
  pinMode(MODE, INPUT_PULLUP); pinMode(MUTE, INPUT_PULLUP);
  pinMode(LED_GREEN, OUTPUT); digitalWrite(LED_GREEN, HIGH);
  if (RED_LED_ENABLED) {
    pinMode(LED_RED, OUTPUT);
    digitalWrite(LED_RED, LOW);
  } else {
    Serial.println("[LED2] GPIO37 disabled; red LED output off");
  }
  analogReadResolution(12);
  analogSetPinAttenuation(MQ_PIN, ADC_11db);
  recoverLcd();
  adcQueue = xQueueCreate(256, sizeof(AdcPacket));
  if (!adcQueue) {
    lcdRow(0, "ADC queue error");
    for (;;) delay(1000);
  }
  restoreFastRange();
  if (ENABLE_TELEGRAM_ALERT) {
    telegramQueue = xQueueCreate(TELEGRAM_QUEUE_LENGTH, sizeof(TelegramAlert));
    if (!telegramQueue) Serial.println("[TELEGRAM] Queue allocation failed");
  }
  if (sheetsActive) {
    fsLock = xSemaphoreCreateMutex();
    if (!fsLock || !LittleFS.begin(FORMAT_FS_ON_FAIL)) {
      sheetsActive = false;
      Serial.println("[SHEETS] LittleFS unavailable; using local operation");
    } else {
      WiFi.mode(WIFI_STA);
      WiFi.setAutoReconnect(true); WiFi.begin(WIFI_SSID, WIFI_PASS);
      configTime(0, 0, "pool.ntp.org", "time.google.com");
      if (xTaskCreatePinnedToCore(uploader, "send", 16384, nullptr, 1, nullptr, 0) == pdPASS) {
        restoreCheckpoint();
      } else {
        sheetsActive = false;
        Serial.println("[SHEETS] Upload task unavailable; using local operation");
      }
    }
  }
  Serial.println("[ML5] First upload after 1800s (30m), then every 300s (5m); ADC scaled 200..900");
  Serial.printf("[MODEL] Trees=%u; Sheets=%s; Telegram=%s\n",
    (unsigned)(sizeof(mqmodel::roots) / sizeof(mqmodel::roots[0])),
    sheetsActive ? "ON" : "OFF",
    ENABLE_TELEGRAM_ALERT && telegramQueue && sheetsActive ? "ON" : "OFF");
  Serial.printf("[MODEL] READY version=%u source=%s windows=%u/%u threshold=%.6f bytes=%u\n",
      mqmodel::kVersion, mqmodel::kSimulation ? "SIMULATION" : "CSV",
      mqmodel::kTrainingWindows, mqmodel::kEligibleWindows, mqmodel::kThreshold,
      (unsigned)mqmodel::kModelBytes);
  localStartUs = esp_timer_get_time();
  fastStartMs = millis();
  if (xTaskCreatePinnedToCore(buzzerTask, "buzzer", 2048, nullptr, 2, nullptr, 1) != pdPASS) {
    lcdRow(0, "BUZZER TASK ERR");
    Serial.println("[FAST] Buzzer task failed to start");
    for (;;) delay(1000);
  }
  if (xTaskCreatePinnedToCore(adcSamplerTask, "adc_1hz", 4096, nullptr, 3, nullptr, 1) != pdPASS) {
    lcdRow(0, "ADC task error"); for (;;) delay(1000);
  }
}

void loop() {
  static uint32_t modeDownMs = 0, lastMute = 0, lastDisplay = 0, lastStatus = 0;
  static uint32_t muteDownMs = 0;
  static uint32_t lastCalibrationError = 0;
  static bool wasModeDown = false, modeHoldUsed = false;
  static bool wasMuteDown = false, muteHoldUsed = false;
  static bool sawCalibrationError = false;
  static bool havePending = false;
  static AdcPacket pending{};
  static mqfast::State previousFastState = mqfast::State::Warming;
  const uint32_t ms = millis();
  const bool modeDown = digitalRead(MODE) == LOW, muteDown = digitalRead(MUTE) == LOW;

  if (modeDown && !wasModeDown) {
    modeDownMs = ms;
    modeHoldUsed = false;
  }
  if (modeDown && !modeHoldUsed && ms - modeDownMs >= MODE_HOLD_MS) {
    modeHoldUsed = true;
    if (fastState.load() != mqfast::State::Warming) fastCalibrationRequest.store(true);
  }
  if (!modeDown && wasModeDown && !modeHoldUsed && ms - modeDownMs >= 40) page = (page + 1) % 2;

  if (muteDown && !wasMuteDown) {
    muteDownMs = ms;
    muteHoldUsed = false;
  }
  if (muteDown && !muteHoldUsed && ms - muteDownMs >= LCD_RECOVER_HOLD_MS) {
    muteHoldUsed = true;
    Serial.println("[LCD] Manual recovery (MUTE held)");
    recoverLcd();
  }
  if (!muteDown && wasMuteDown && !muteHoldUsed &&
      ms - muteDownMs >= 40 && ms - lastMute > 200) {
    if (ms - muteDownMs >= LCD_RECOVER_HOLD_MS) {
      Serial.println("[LCD] Manual recovery (MUTE released)");
      recoverLcd();
    } else {
      muted.store(!muted.load());
      lastMute = ms;
    }
  }
  wasModeDown = modeDown;
  wasMuteDown = muteDown;

  const auto state = fastState.load();
  if (state != previousFastState) {
    if (state == mqfast::State::Calibrating) Serial.println("[FAST] CAL starting: keep normal conditions");
    if (state == mqfast::State::NeedsCalibration) Serial.println("[FAST] HOLD MODE 2S to calibrate");
    if (state == mqfast::State::Alert) {
      Serial.printf("[FAST] ALERT median=%u\n", fastMedian.load());
      String msg = "CANH BAO NHANH BAT THUONG!\n";
      msg += "Thiet bi: " + String(DEVICE_ID) + " (" + String(ENVIRONMENT) + ")\n";
      msg += "ADC (200-900): " + String(adc) + " | Median 12-bit: " + String(fastMedian.load());
      queueTelegramAlert(msg);
    }
    if (state == mqfast::State::Ready && previousFastState == mqfast::State::Alert)
      Serial.println("[FAST] CLEAR");
    if (state == mqfast::State::Ready && previousFastState == mqfast::State::Warming)
      Serial.println("[FAST] READY with saved range");
    previousFastState = state;
  }
  const uint32_t newRange = fastPendingRange.exchange(0);
  if (newRange) {
    const auto limits = mqfast::Range::fromPacked(newRange);
    const bool saved = fastStorageReady && fastPreferences.putUInt(fastRangeKey, newRange) == sizeof(newRange);
    Serial.printf("[FAST] READY ADC range %u..%u storage=%s\n",
                  (unsigned)limits.low, (unsigned)limits.high, saved ? "NVS" : "RAM");
  }
  if (fastCalibrationRejected.exchange(false)) {
    sawCalibrationError = true;
    lastCalibrationError = ms;
    Serial.println("[FAST] CAL rejected: ADC too close to an end of its range");
  }

  unsigned processed = 0;
  while (processed < 32) {
    if (!havePending) {
      if (xQueueReceive(adcQueue, &pending, 0) != pdTRUE) break;
      havePending = true;
    }
    if (!consumePacket(pending)) break;
    havePending = false;
    ++processed;
  }

  updateStatusLeds();
  serviceLcd();
  if (ms - lastDisplay >= LCD_REFRESH_MS) {
    lastDisplay = ms;
    const auto displayState = fastState.load();
    const bool anyAlert = (displayState == mqfast::State::Alert) || mlAlertActive.load();
    if (anyAlert) {
      lcdRow(0, " BAT THUONG");
      if (displayState == mqfast::State::Alert)
        lcdRow(1, "M5:" + String(fastMedian.load()) + (muted.load() ? " MUTE" : ""));
      else
        lcdRow(1, "ML ALERT" + String(muted.load() ? " MUTE" : ""));
    } else if (displayState == mqfast::State::Calibrating) {
      lcdRow(0, "CAL NORMAL ADC");
      lcdRow(1, String(fastCalibrationCount.load()) + "/" + String(mqfast::kCalibrationSamples));
    } else if (sawCalibrationError && ms - lastCalibrationError < 5000) {
      lcdRow(0, "CAL FAIL");
      lcdRow(1, "CHECK ADC RANGE");
    } else if (page == 0) {
      lcdRow(0, "ADC:" + String(adc) + " N:" + String(rollingSampleCount()));
      if (displayState == mqfast::State::Warming) lcdRow(1, "MQ135 WARMUP");
      else if (displayState == mqfast::State::NeedsCalibration) lcdRow(1, "HOLD MODE 2S");
      else lcdRow(1, "FAST OK ML:" + String(rollingResult));
    } else if (flashError) {
      lcdRow(0, "FLASH RETRY");
      lcdRow(1, "FAST LOCAL ON");
    } else if (sheetsActive && !measurementEpoch()) {
      lcdRow(0, "Wait WiFi / NTP");
      lcdRow(1, "FAST LOCAL");
    } else {
      if (sheetsActive) lcdRow(0, String(WiFi.status() == WL_CONNECTED ? "WiFi OK " : "Offline ") + sent.load());
      else lcdRow(0, mqmodel::kSimulation ? "LOCAL DEMO" : "LOCAL MODEL");
      lcdRow(1, "Mean:" + String(current.mean, 1) + (muted.load() ? " MUTE" : ""));
    }
  }
  if (ms - lastStatus >= 10000) {
    lastStatus = ms;
    Serial.printf("[HEALTH] N=%u queue=%u missing=%lu dropped=%lu late=%lu "
       "dup=%lu clockBack=%lu WiFi=%d uptime=%lu s\n",
       current.count, (unsigned)uxQueueMessagesWaiting(adcQueue),
       (unsigned long)missedSeconds, (unsigned long)queueDrops.load(),
       (unsigned long)samplerLate.load(),
       (unsigned long)duplicateEpochDrops.load(),
       (unsigned long)backwardClockDrops.load(),
       (int)WiFi.status(), (unsigned long)(ms / 1000));
  }
  delay(5);
}