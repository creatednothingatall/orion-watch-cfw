#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_system.h>
#include <sys/time.h>
#include <time.h>
#include <cmath>
#include <cstdlib>
#include <vector>

// Confirmed Orion Watch display, battery, RTC & radio pins (schematic v1.0)
static constexpr int TFT_BL_PIN   = 36; // Active-low backlight
static constexpr int TFT_RST_PIN  = 17;
static constexpr int TFT_DC_PIN   = 18;
static constexpr int TFT_MOSI     = 19;
static constexpr int TFT_SCK      = 20;
static constexpr int BAT_ADC_PIN  = 12;
static constexpr int I2C_SDA_PIN  = 8;
static constexpr int I2C_SCL_PIN  = 9;
static constexpr uint8_t PCF8563_ADDR = 0x51;

// Confirmed Orion Watch button, power & haptic pins (schematic v1.0)
static constexpr int BTN_BACK_PIN   = 14; // SW4: Back / Power (active-HIGH)
static constexpr int BTN_PWR_OFF    = 21; // POWEROFF latch
static constexpr int VIBRO_PIN      = 37; // Vibration motor drive
static constexpr int LEVER_RIGHT    = 38; // Jog wheel direction 1 (active-HIGH)
static constexpr int LEVER_PUSH     = 39; // Jog wheel click (active-HIGH)
static constexpr int LEVER_LEFT     = 40; // Jog wheel direction 2 (active-HIGH)

// Nordic UART Service UUIDs
#define SERVICE_UUID           "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID_RX "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID_TX "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

static const char *const DEVICE_NAME = "CircuitMess Orion Watch";

// Pip-Boy 3000 RGB565 palette
static constexpr uint16_t PB_BG      = 0x0000;
static constexpr uint16_t PB_BRIGHT  = 0x07E0;
static constexpr uint16_t PB_MID     = 0x0540;
static constexpr uint16_t PB_DIM     = 0x0200;
static constexpr uint16_t PB_AMBER   = 0xFD20;
static constexpr uint16_t PB_WARN    = 0xF800;

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  TFT_DC_PIN, GFX_NOT_DEFINED, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED
);
Arduino_GFX *gfx = new Arduino_ST7735(
  bus, TFT_RST_PIN, 1, true, 128, 128, 0, 32, 0, 32
);

Preferences prefs;

enum UiMode {
  MODE_WATCH = 0,
  MODE_MENU,
  MODE_TIME,
  MODE_SYS,
  MODE_RF_MENU,
  MODE_RF_RUN,
  MODE_ALERTS,
  MODE_OPTIONS
};

static UiMode uiMode = MODE_WATCH;
static int menuCursor = 0;
static int rfCursor   = 0;
static int optCursor  = 0;

static const char *const MENU_ITEMS[] = {
  "STAT FACE",
  "TIME SYNC",
  "SYS INFO",
  "RF TOOLS",
  "ALERTS",
  "OPTIONS"
};
static constexpr int MENU_COUNT = sizeof(MENU_ITEMS) / sizeof(MENU_ITEMS[0]);

static const char *const RF_ITEMS[] = {
  "WIFI SCAN",
  "BLE SCAN",
  "RSSI RADAR",
  "RF SUMMARY"
};
static constexpr int RF_COUNT = sizeof(RF_ITEMS) / sizeof(RF_ITEMS[0]);

static const uint8_t BRIGHT_PCTS[] = {25, 50, 75, 100};
static constexpr int BRIGHT_COUNT = sizeof(BRIGHT_PCTS) / sizeof(BRIGHT_PCTS[0]);

static const uint32_t AUTO_OFF_MS[] = {0, 15000, 30000, 60000};
static const char *const AUTO_OFF_LABELS[] = {"OFF", "15S", "30S", "60S"};
static constexpr int AUTO_OFF_COUNT = sizeof(AUTO_OFF_MS) / sizeof(AUTO_OFF_MS[0]);

struct ScanEntry {
  String label;
  int rssi;
};
static std::vector<ScanEntry> scanResults;
static String rfStatus = "READY";
static int lastWifiCount = 0;
static int lastBleCount  = 0;

struct AlertEntry {
  String title;
  String body;
};
static AlertEntry alerts[3] = {
  {"NO ALERTS", "Waiting for BLE"},
  {"", ""},
  {"", ""}
};
static int alertCount = 0;

static NimBLEServer *pServer = nullptr;
static NimBLECharacteristic *pTxCharacteristic = nullptr;
static volatile bool bleConnected = false;
static bool bleInitialized = false;
static bool timeSynced = false;
static bool rtcOk = false;
static bool dstOffsetOneHour = false;

static bool vibEnabled = true;
static int brightnessIdx = 3;
static int autoOffIdx = 2;
static bool screenSleeping = false;
static uint32_t lastActivityMs = 0;

static String rxBuffer = "";
static bool uiDirty = true;
static uint32_t lastTickMs = 0;
static uint32_t lastRadarMs = 0;
static float radarAngle = 0.0f;

static UiMode cachedMode = (UiMode)-1;
static int cachedMin = -1;
static int cachedHour = -1;
static int cachedDay = -1;
static bool cachedSynced = false;
static bool cachedBle = false;
static float cachedVolts = -1.0f;

static uint32_t vibroOffMs = 0;

struct BtnState {
  int pin;
  bool lastRaw;
  bool stable;
  uint32_t lastChangeMs;
  uint32_t pressedAtMs;
};

static BtnState btnLeft  = {LEVER_LEFT,  false, false, 0, 0};
static BtnState btnRight = {LEVER_RIGHT, false, false, 0, 0};
static BtnState btnPush  = {LEVER_PUSH,  false, false, 0, 0};
static BtnState btnBack  = {BTN_BACK_PIN, false, false, 0, 0};

static uint8_t bin2bcd(int val) {
  return (uint8_t)(((val / 10) << 4) | (val % 10));
}

static int bcd2bin(uint8_t val) {
  return (int)(((val >> 4) * 10) + (val & 0x0F));
}

static time_t utcTmToEpoch(struct tm &tmUtc) {
  char *prevTz = getenv("TZ");
  String savedTz = prevTz ? String(prevTz) : "";
  setenv("TZ", "UTC0", 1);
  tzset();
  time_t res = mktime(&tmUtc);
  if (prevTz) {
    setenv("TZ", savedTz.c_str(), 1);
  } else {
    unsetenv("TZ");
  }
  tzset();
  return res;
}

static bool writeRtcEpoch(time_t epochSec) {
  struct tm tmBuf{};
  gmtime_r(&epochSec, &tmBuf);
  int year = tmBuf.tm_year + 1900;
  if (year < 2000) year = 2000;

  Wire.beginTransmission(PCF8563_ADDR);
  Wire.write(0x02);
  Wire.write(bin2bcd(tmBuf.tm_sec) & 0x7F);
  Wire.write(bin2bcd(tmBuf.tm_min) & 0x7F);
  Wire.write(bin2bcd(tmBuf.tm_hour) & 0x3F);
  Wire.write(bin2bcd(tmBuf.tm_mday) & 0x3F);
  Wire.write(tmBuf.tm_wday & 0x07);
  Wire.write(bin2bcd(tmBuf.tm_mon + 1) & 0x1F);
  Wire.write(bin2bcd(year % 100));
  bool ok = (Wire.endTransmission() == 0);
  if (ok) rtcOk = true;
  return ok;
}

static bool readRtcToSystemTime() {
  Wire.beginTransmission(PCF8563_ADDR);
  Wire.write(0x02);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(PCF8563_ADDR, (uint8_t)7) != 7) return false;

  uint8_t secRaw = Wire.read();
  if (secRaw & 0x80) return false;

  struct tm tmBuf{};
  tmBuf.tm_sec  = bcd2bin(secRaw & 0x7F);
  tmBuf.tm_min  = bcd2bin(Wire.read() & 0x7F);
  tmBuf.tm_hour = bcd2bin(Wire.read() & 0x3F);
  tmBuf.tm_mday = bcd2bin(Wire.read() & 0x3F);
  tmBuf.tm_wday = bcd2bin(Wire.read() & 0x07);
  tmBuf.tm_mon  = bcd2bin(Wire.read() & 0x1F) - 1;
  tmBuf.tm_year = bcd2bin(Wire.read()) + 100;

  time_t utcEpoch = utcTmToEpoch(tmBuf);
  if (utcEpoch < 1700000000) return false;

  timeval tv{.tv_sec = utcEpoch, .tv_usec = 0};
  settimeofday(&tv, nullptr);
  timeSynced = true;
  rtcOk = true;
  return true;
}

static void savePrefs() {
  prefs.begin("dionos", false);
  prefs.putBool("vib", vibEnabled);
  prefs.putInt("bri", brightnessIdx);
  prefs.putInt("aoff", autoOffIdx);
  prefs.putBool("dst", dstOffsetOneHour);
  prefs.end();
}

static void loadPrefs() {
  prefs.begin("dionos", true);
  vibEnabled       = prefs.getBool("vib", true);
  brightnessIdx    = prefs.getInt("bri", 3);
  autoOffIdx       = prefs.getInt("aoff", 2);
  dstOffsetOneHour = prefs.getBool("dst", false);
  prefs.end();

  if (brightnessIdx < 0 || brightnessIdx >= BRIGHT_COUNT) brightnessIdx = 3;
  if (autoOffIdx < 0 || autoOffIdx >= AUTO_OFF_COUNT) autoOffIdx = 2;
}

static void pulseVibro(uint16_t ms = 35) {
  if (!vibEnabled || ms == 0) return;
  digitalWrite(VIBRO_PIN, HIGH);
  vibroOffMs = millis() + ms;
}

static void applyBacklightSolid(bool on) {
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, on ? LOW : HIGH);
  screenSleeping = !on;
}

static void wakeAndTouch(uint32_t now) {
  lastActivityMs = now;
  if (screenSleeping) {
    applyBacklightSolid(true);
    uiDirty = true;
  }
}

static void shutdownHardware() {
  pulseVibro(120);
  delay(140);
  digitalWrite(VIBRO_PIN, LOW);
  applyBacklightSolid(false);
  digitalWrite(BTN_PWR_OFF, HIGH);
  delay(500);
}

static float readBatteryVolts() {
  return (analogReadMilliVolts(BAT_ADC_PIN) / 1000.0f) * 2.0f;
}

static int batteryPercent(float v) {
  int pct = (int)((v - 3.30f) / (4.20f - 3.30f) * 100.0f);
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

static void drawCenteredText(int y, uint8_t size, uint16_t color, const String &txt) {
  gfx->setTextSize(size);
  gfx->setTextColor(color, PB_BG);
  int16_t x1, y1;
  uint16_t w, h;
  gfx->getTextBounds(txt.c_str(), 0, y, &x1, &y1, &w, &h);
  int cx = (128 - (int)w) / 2;
  if (cx < 4) cx = 4;
  gfx->setCursor(cx, y);
  gfx->print(txt);
}

static void drawPipFrame(const char *title) {
  gfx->fillScreen(PB_BG);
  gfx->drawRoundRect(1, 1, 126, 126, 5, PB_BRIGHT);
  gfx->drawRoundRect(3, 3, 122, 122, 4, PB_MID);
  gfx->fillRect(5, 5, 118, 14, PB_DIM);
  gfx->drawFastHLine(4, 19, 120, PB_BRIGHT);
  drawCenteredText(8, 1, PB_AMBER, title);

  for (int y = 22; y < 122; y += 4) {
    gfx->drawFastHLine(6, y, 116, 0x0120);
  }
}

static void drawBatteryHud(int y, float vbat) {
  int pct = batteryPercent(vbat);
  int segs = (pct + 19) / 20;
  if (pct > 0 && segs == 0) segs = 1;

  gfx->fillRect(8, y - 4, 112, 28, PB_BG);

  const int startX = 16;
  const int segW   = 16;
  const int gap    = 3;
  gfx->drawRect(startX - 2, y - 2, (segW + gap) * 5 + 1, 11, PB_MID);
  gfx->fillRect(startX + (segW + gap) * 5 - 1, y + 1, 3, 5, PB_MID);

  for (int i = 0; i < 5; i++) {
    uint16_t col = PB_DIM;
    if (i < segs) {
      col = (pct <= 20) ? PB_WARN : (pct <= 40 ? PB_AMBER : PB_BRIGHT);
    }
    gfx->fillRect(startX + i * (segW + gap), y, segW - 2, 7, col);
  }

  char hudBuf[24];
  snprintf(hudBuf, sizeof(hudBuf), "BAT %d%%  %.2fV", pct, vbat);
  drawCenteredText(y + 14, 1, (pct <= 20) ? PB_WARN : PB_AMBER, hudBuf);
}

static void applyEpochTime(time_t epochSec) {
  if (epochSec < 1700000000) return;
  if (dstOffsetOneHour) epochSec += 3600;
  timeval tv{.tv_sec = epochSec, .tv_usec = 0};
  settimeofday(&tv, nullptr);
  bool savedRtc = writeRtcEpoch(epochSec);
  timeSynced = true;
  rfStatus = savedRtc ? "RTC+BLE SYNCED" : "BLE SYNC (NO RTC)";
  uiDirty = true;
}

static void sendBleTx(const char *msg) {
  if (!bleConnected || pTxCharacteristic == nullptr) return;
  pTxCharacteristic->setValue(reinterpret_cast<const uint8_t *>(msg), strlen(msg));
  pTxCharacteristic->notify();
}

static void pushAlert(const String &title, const String &body) {
  alerts[2] = alerts[1];
  alerts[1] = alerts[0];
  alerts[0] = {title.length() ? title : "ALERT", body};
  if (alertCount < 3) alertCount++;
  pulseVibro(90);
}

static void runWifiScan() {
  scanResults.clear();
  rfStatus = "SCANNING 2.4G...";
  uiDirty = true;
  if (bleInitialized) NimBLEDevice::getAdvertising()->stop();

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true);
  lastWifiCount = (n > 0) ? n : 0;
  for (int i = 0; i < n && i < 12; i++) {
    String ssid = WiFi.SSID(i);
    if (ssid.length() == 0) ssid = "<HIDDEN>";
    scanResults.push_back({ssid.substring(0, 12), WiFi.RSSI(i)});
  }
  WiFi.scanDelete();
  WiFi.mode(WIFI_OFF);

  if (bleInitialized) NimBLEDevice::getAdvertising()->start();
  rfStatus = String("FOUND: ") + lastWifiCount + " APS";
  pulseVibro(45);
  uiDirty = true;
}

static void runBleScan() {
  scanResults.clear();
  rfStatus = "BLE SWEEP...";
  uiDirty = true;
  if (!bleInitialized) return;

  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  NimBLEScanResults results = scan->getResults(2500, false);

  int count = results.getCount();
  lastBleCount = count;
  for (int i = 0; i < count && i < 12; i++) {
    const NimBLEAdvertisedDevice *dev = results.getDevice(i);
    String name = dev->getName().c_str();
    if (name.length() == 0) name = dev->getAddress().toString().c_str();
    scanResults.push_back({name.substring(0, 12), dev->getRSSI()});
  }
  scan->clearResults();
  rfStatus = String("BLE: ") + count + " DEVS";
  pulseVibro(45);
  uiDirty = true;
}

static void drawRadarCanvas() {
  const int cx = 64;
  const int cy = 66;
  const int maxR = 36;

  gfx->fillRect(14, 24, 100, 82, PB_BG);
  gfx->drawCircle(cx, cy, 12, PB_DIM);
  gfx->drawCircle(cx, cy, 24, PB_DIM);
  gfx->drawCircle(cx, cy, maxR, PB_MID);
  gfx->drawFastHLine(cx - maxR, cy, maxR * 2, PB_DIM);
  gfx->drawFastVLine(cx, cy - maxR, maxR * 2, PB_DIM);

  for (size_t i = 0; i < scanResults.size(); i++) {
    float norm = (float)(scanResults[i].rssi + 100) / 65.0f;
    if (norm < 0.15f) norm = 0.15f;
    if (norm > 1.0f) norm = 1.0f;
    float r = (1.0f - norm) * (maxR - 4);
    float ang = (float)i * 0.5236f + 0.25f;
    int bx = cx + (int)(cosf(ang) * r);
    int by = cy + (int)(sinf(ang) * r);
    uint16_t blipCol = (scanResults[i].rssi > -60) ? PB_AMBER : PB_BRIGHT;
    gfx->fillCircle(bx, by, 2, blipCol);
  }

  int sx = cx + (int)(cosf(radarAngle) * maxR);
  int sy = cy + (int)(sinf(radarAngle) * maxR);
  gfx->drawLine(cx, cy, sx, sy, PB_BRIGHT);
  gfx->fillCircle(cx, cy, 2, PB_AMBER);

  for (int x = 16; x < 112; x += 2) {
    int wy = 113 + (int)(sinf((float)x * 0.25f + radarAngle * 3.0f) * 3.0f);
    gfx->drawPixel(x, wy, PB_MID);
  }

  radarAngle += 0.35f;
  if (radarAngle > 6.28318f) radarAngle -= 6.28318f;
}

static String extractJsonField(const String &json, const char *key) {
  String pat = String("\"") + key + "\":\"";
  int s = json.indexOf(pat);
  if (s < 0) return "";
  s += pat.length();
  int e = json.indexOf("\"", s);
  if (e < 0) return "";
  return json.substring(s, e);
}

static void handleBlePacket(const String &raw) {
  String line = raw;
  line.trim();
  if (line.length() == 0) return;

  wakeAndTouch(millis());

  if (line.equalsIgnoreCase("hello")) {
    sendBleTx("hello;");
    return;
  }

  int tIdx = line.indexOf("setTime(");
  if (tIdx >= 0) {
    int eIdx = line.indexOf(")", tIdx);
    if (eIdx > tIdx) {
      applyEpochTime((time_t)line.substring(tIdx + 8, eIdx).toDouble());
      return;
    }
  }

  bool allDigits = line.length() >= 10 && line.length() <= 13;
  for (size_t i = 0; allDigits && i < line.length(); i++) {
    if (!isDigit(line[i])) allDigits = false;
  }
  if (allDigits) {
    unsigned long long v = strtoull(line.c_str(), nullptr, 10);
    if (v > 100000000000ULL) v /= 1000ULL;
    applyEpochTime((time_t)v);
    return;
  }

  if (line.indexOf("notify") >= 0 || line.indexOf("\"title\"") >= 0 || line.indexOf("\"body\"") >= 0) {
    String title = extractJsonField(line, "title");
    String body  = extractJsonField(line, "body");
    if (title.length() > 0 || body.length() > 0) {
      pushAlert(title, body);
      uiMode = MODE_ALERTS;
      uiDirty = true;
    }
  }
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &) override { bleConnected = true; uiDirty
