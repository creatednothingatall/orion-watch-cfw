#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_sntp.h>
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

// Adjust once you have a full-charge ADC12 reading
static constexpr float BAT_DIVIDER = 2.0f;

// Confirmed Orion Watch button, power & haptic pins (schematic v1.0)
static constexpr int BTN_BACK_PIN   = 14; // SW4: Back / Power (active-HIGH)
static constexpr int BTN_PWR_OFF    = 21; // Disabled for safety
static constexpr int VIBRO_PIN      = 37; // Vibration motor drive
static constexpr int LEVER_RIGHT    = 38; // Jog wheel direction 1 (active-HIGH)
static constexpr int LEVER_PUSH     = 39; // Jog wheel click (active-HIGH)
static constexpr int LEVER_LEFT     = 40; // Jog wheel direction 2 (active-HIGH)

// Nordic UART Service UUIDs
#define SERVICE_UUID           "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID_RX "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID_TX "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

static const char *const DEVICE_NAME = "CircuitMess Orion Watch";
static const char *const UK_TZ       = "GMT0BST,M3.5.0/1,M10.5.0";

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
  MODE_WIFI_PICK,
  MODE_WIFI_PASS,
  MODE_SYS,
  MODE_RF_MENU,
  MODE_RF_RUN,
  MODE_ALERTS,
  MODE_OPTIONS,
  MODE_CLOCKS,
  MODE_TIMER,
  MODE_STOPWATCH,
  MODE_ALARM
};

static UiMode uiMode = MODE_WATCH;
static int menuCursor = 0;
static int clockCursor = 0;
static int rfCursor   = 0;
static int optCursor  = 0;
static int wifiPickCursor = 0;

static const char *const MENU_ITEMS[] = {
  "STAT FACE",
  "CLOCKS",
  "TIME SYNC",
  "SYS INFO",
  "RF TOOLS",
  "ALERTS",
  "OPTIONS"
};
static constexpr int MENU_COUNT = sizeof(MENU_ITEMS) / sizeof(MENU_ITEMS[0]);

static const char *const CLOCK_ITEMS[] = {
  "TIMER",
  "STOPWATCH",
  "ALARM"
};
static constexpr int CLOCK_COUNT = sizeof(CLOCK_ITEMS) / sizeof(CLOCK_ITEMS[0]);

static const char *const RF_ITEMS[] = {
  "WIFI SCAN",
  "BLE SCAN",
  "RSSI RADAR",
  "RF SUMMARY"
};
static constexpr int RF_COUNT = sizeof(RF_ITEMS) / sizeof(RF_ITEMS[0]);

static constexpr int OPT_COUNT = 6;

static const uint8_t BRIGHT_PCTS[] = {25, 50, 75, 100};
static constexpr int BRIGHT_COUNT = sizeof(BRIGHT_PCTS) / sizeof(BRIGHT_PCTS[0]);

static const uint32_t AUTO_OFF_MS[] = {0, 15000, 30000, 60000};
static const char *const AUTO_OFF_LABELS[] = {"OFF", "15S", "30S", "60S"};
static constexpr int AUTO_OFF_COUNT = sizeof(AUTO_OFF_MS) / sizeof(AUTO_OFF_MS[0]);

static const char PASS_CHARS[] =
  "abcdefghijklmnopqrstuvwxyz"
  "ABCDEFGHIJKLMNOPQRSTUVWXYZ"
  "0123456789"
  "!@#$%^&*()-_=+.,?/:; ";
static constexpr int PASS_CHAR_COUNT = (int)(sizeof(PASS_CHARS) - 1);
static constexpr int PASS_OPT_DEL = PASS_CHAR_COUNT;
static constexpr int PASS_OPT_OK  = PASS_CHAR_COUNT + 1;
static constexpr int PASS_OPT_TOTAL = PASS_CHAR_COUNT + 2;

static int passCursor = 0;
static String selectedSsid = "";
static String enteredPass  = "";

static String savedSsid = "";
static String savedPass = "";
static bool autoNtpOnBoot = true;

// Timer state
static int timerSetMin = 5;
static bool timerRunning = false;
static uint32_t timerRemainMs = 5UL * 60UL * 1000UL;
static uint32_t timerLastMs = 0;

// Stopwatch state
static bool swRunning = false;
static uint32_t swElapsedMs = 0;
static uint32_t swLapMs = 0;
static uint32_t swLastMs = 0;

// Alarm state
static bool alarmEnabled = false;
static int alarmHour = 7;
static int alarmMin  = 0;
static int alarmFiredDay = -1;

// Active ringing alert for timer/alarm
static bool ringingActive = false;
static bool ringingDrawn = false;
static String ringingLabel = "";
static uint32_t ringingPulseEndMs = 0;
static uint32_t nextRingPulseMs = 0;

struct ScanEntry {
  String label;
  String fullSsid;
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
static int prevSweepX = -1;
static int prevSweepY = -1;
static float prevWaveAngle = 0.0f;
static bool radarHasPrev = false;

static UiMode cachedMode = (UiMode)-1;
static int cachedMin = -1;
static int cachedHour = -1;
static int cachedDay = -1;
static bool cachedSynced = false;
static bool cachedBle = false;
static float cachedVolts = -1.0f;

// Partial redraw caches
static int cachedListCursor = -1;
static int cachedListStateKey = -1;
static String cachedPassTail = "";
static int cachedPassCursor = -1;
static String cachedClockBig = "";
static String cachedClockSub = "";

static uint32_t vibroOffMs = 0;

struct BtnState {
  int pin;
  bool lastRaw;
  bool stable;
  uint32_t lastChangeMs;
  uint32_t pressedAtMs;
  uint32_t lastRepeatMs;
};

static BtnState btnLeft  = {LEVER_LEFT,  false, false, 0, 0, 0};
static BtnState btnRight = {LEVER_RIGHT, false, false, 0, 0, 0};
static BtnState btnPush  = {LEVER_PUSH,  false, false, 0, 0, 0};
static BtnState btnBack  = {BTN_BACK_PIN, false, false, 0, 0, 0};

static uint8_t bin2bcd(int val) {
  return (uint8_t)(((val / 10) << 4) | (val % 10));
}

static int bcd2bin(uint8_t val) {
  return (int)(((val >> 4) * 10) + (val & 0x0F));
}

static void applyUkTimezone() {
  setenv("TZ", UK_TZ, 1);
  tzset();
}

static int daysFromCivil(int y, int m, int d) {
  y -= m <= 2 ? 1 : 0;
  int era = (y >= 0 ? y : y - 399) / 400;
  unsigned yoe = (unsigned)(y - era * 400);
  unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + (unsigned)d - 1;
  unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + (int)doe - 719468;
}

static time_t utcPartsToEpoch(int year, int mon1to12, int mday, int hour, int min, int sec) {
  long long days = daysFromCivil(year, mon1to12, mday);
  return (time_t)(days * 86400LL + hour * 3600LL + min * 60LL + sec);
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

  int sec  = bcd2bin(secRaw & 0x7F);
  int min  = bcd2bin(Wire.read() & 0x7F);
  int hour = bcd2bin(Wire.read() & 0x3F);
  int mday = bcd2bin(Wire.read() & 0x3F);
  (void)Wire.read();
  int mon  = bcd2bin(Wire.read() & 0x1F);
  int year = bcd2bin(Wire.read()) + 2000;

  time_t utcEpoch = utcPartsToEpoch(year, mon, mday, hour, min, sec);
  if (utcEpoch < 1700000000) return false;

  timeval tv{.tv_sec = utcEpoch, .tv_usec = 0};
  settimeofday(&tv, nullptr);
  applyUkTimezone();
  timeSynced = true;
  rtcOk = true;
  return true;
}

static void savePrefs() {
  prefs.begin("dionos", false);
  prefs.putBool("vib", vibEnabled);
  prefs.putInt("bri", brightnessIdx);
  prefs.putInt("aoff", autoOffIdx);
  prefs.putString("ssid", savedSsid);
  prefs.putString("pass", savedPass);
  prefs.putBool("antp", autoNtpOnBoot);
  prefs.putBool("alm_en", alarmEnabled);
  prefs.putInt("alm_h", alarmHour);
  prefs.putInt("alm_m", alarmMin);
  prefs.putInt("tmr_m", timerSetMin);
  prefs.end();
}

static void loadPrefs() {
  prefs.begin("dionos", true);
  vibEnabled    = prefs.getBool("vib", true);
  brightnessIdx = prefs.getInt("bri", 3);
  autoOffIdx    = prefs.getInt("aoff", 2);
  savedSsid     = prefs.getString("ssid", "");
  savedPass     = prefs.getString("pass", "");
  autoNtpOnBoot = prefs.getBool("antp", true);
  alarmEnabled  = prefs.getBool("alm_en", false);
  alarmHour     = prefs.getInt("alm_h", 7);
  alarmMin      = prefs.getInt("alm_m", 0);
  timerSetMin   = prefs.getInt("tmr_m", 5);
  prefs.end();

  if (brightnessIdx < 0 || brightnessIdx >= BRIGHT_COUNT) brightnessIdx = 3;
  if (autoOffIdx < 0 || autoOffIdx >= AUTO_OFF_COUNT) autoOffIdx = 2;
  if (alarmHour < 0 || alarmHour > 23) alarmHour = 7;
  if (alarmMin < 0 || alarmMin > 59) alarmMin = 0;
  if (timerSetMin < 1 || timerSetMin > 180) timerSetMin = 5;
  timerRemainMs = (uint32_t)timerSetMin * 60UL * 1000UL;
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

static bool wakeAndTouch(uint32_t now) {
  lastActivityMs = now;
  if (screenSleeping) {
    applyBacklightSolid(true);
    uiDirty = true;
    return true;
  }
  return false;
}

static void shutdownHardware() {
  pulseVibro(80);
  delay(100);
  digitalWrite(VIBRO_PIN, LOW);
  applyBacklightSolid(false);
  uiMode = MODE_WATCH;
  uiDirty = true;
}

static uint32_t readBatteryMv() {
  return analogReadMilliVolts(BAT_ADC_PIN);
}

static float readBatteryVolts() {
  return (readBatteryMv() / 1000.0f) * BAT_DIVIDER;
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

static void drawMenuRow(int y, int h, uint16_t col, const String &text, bool selected) {
  uint16_t bg = selected ? PB_DIM : PB_BG;
  gfx->fillRect(10, y - 2, 108, h, bg);
  gfx->setTextSize(1);
  gfx->setTextColor(col, bg);
  int16_t x1, y1;
  uint16_t w, th;
  gfx->getTextBounds(text.c_str(), 0, y, &x1, &y1, &w, &th);
  int cx = (128 - (int)w) / 2;
  if (cx < 12) cx = 12;
  gfx->setCursor(cx, y);
  gfx->print(text);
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
  timeval tv{.tv_sec = epochSec, .tv_usec = 0};
  settimeofday(&tv, nullptr);
  applyUkTimezone();
  bool savedRtc = writeRtcEpoch(epochSec);
  timeSynced = true;
  rfStatus = savedRtc ? "RTC+BLE SYNCED" : "BLE SYNC (NO RTC)";
  uiDirty = true;
}

static void trimClockHours(int deltaHours) {
  time_t nowSec = time(nullptr);
  if (nowSec < 1700000000) return;
  nowSec += (time_t)(deltaHours * 3600);
  timeval tv{.tv_sec = nowSec, .tv_usec = 0};
  settimeofday(&tv, nullptr);
  applyUkTimezone();
  bool savedRtc = writeRtcEpoch(nowSec);
  rfStatus = savedRtc ? (deltaHours < 0 ? "TRIM -1H RTC" : "TRIM +1H RTC") : "TRIMMED";
  uiDirty = true;
}

static bool syncNtpOverWifi(const String &ssid, const String &pass, bool showScreen) {
  if (ssid.length() == 0) {
    rfStatus = "NO WIFI SAVED";
    return false;
  }

  if (showScreen) {
    drawPipFrame("WIFI NTP SYNC");
    drawCenteredText(40, 1, PB_AMBER, ssid.substring(0, 16));
    drawCenteredText(62, 1, PB_BRIGHT, "CONNECTING...");
  }

  if (bleInitialized) NimBLEDevice::getAdvertising()->stop();

  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  delay(100);
  WiFi.begin(ssid.c_str(), pass.c_str());

  uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < 12000) {
    delay(250);
  }

  bool ok = false;
  if (WiFi.status() == WL_CONNECTED) {
    if (showScreen) {
      drawCenteredText(82, 1, PB_BRIGHT, "SYNCING NTP...");
    }

    esp_sntp_stop();
    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_setservername(1, "time.cloudflare.com");
    esp_sntp_setservername(2, "uk.pool.ntp.org");
    esp_sntp_set_sync_mode(SNTP_SYNC_MODE_IMMED);
    esp_sntp_init();
    applyUkTimezone();

    uint32_t ntpStart = millis();
    while ((millis() - ntpStart) < 12000) {
      if (esp_sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED) {
        time_t nowEpoch = time(nullptr);
        if (nowEpoch >= 1735689600) {
          bool savedRtc = writeRtcEpoch(nowEpoch);
          timeSynced = true;
          rfStatus = savedRtc ? "NTP+RTC SYNCED" : "NTP OK (NO RTC)";
          ok = true;
          break;
        }
      }
      delay(250);
    }
    esp_sntp_stop();
    if (!ok) rfStatus = "NTP TIMEOUT";
  } else {
    rfStatus = "WIFI CONN FAIL";
  }

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  if (bleInitialized) NimBLEDevice::getAdvertising()->start();

  if (showScreen) {
    drawPipFrame("WIFI NTP SYNC");
    drawCenteredText(54, 1, ok ? PB_BRIGHT : PB_WARN, rfStatus);
    pulseVibro(ok ? 60 : 120);
    delay(900);
  }
  uiDirty = true;
  return ok;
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
    if (ssid.length() == 0) continue;
    scanResults.push_back({ssid.substring(0, 12), ssid, WiFi.RSSI(i)});
  }
  WiFi.scanDelete();
  WiFi.mode(WIFI_OFF);

  if (bleInitialized) NimBLEDevice::getAdvertising()->start();
  rfStatus = String("FOUND: ") + (int)scanResults.size() + " APS";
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
    scanResults.push_back({name.substring(0, 12), name, dev->getRSSI()});
  }
  scan->clearResults();
  rfStatus = String("BLE: ") + count + " DEVS";
  pulseVibro(45);
  uiDirty = true;
}

static void drawRadarStatic() {
  const int cx = 64;
  const int cy = 66;
  const int maxR = 36;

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
}

static void drawRadarCanvas() {
  const int cx = 64;
  const int cy = 66;
  const int maxR = 36;

  if (radarHasPrev) {
    gfx->drawLine(cx, cy, prevSweepX, prevSweepY, PB_BG);
    for (int x = 16; x < 112; x += 2) {
      int wy = 113 + (int)(sinf((float)x * 0.25f + prevWaveAngle * 3.0f) * 3.0f);
      gfx->drawPixel(x, wy, PB_BG);
    }
    gfx->drawCircle(cx, cy, 12, PB_DIM);
    gfx->drawCircle(cx, cy, 24, PB_DIM);
    gfx->drawCircle(cx, cy, maxR, PB_MID);
    gfx->drawFastHLine(cx - maxR, cy, maxR * 2, PB_DIM);
    gfx->drawFastVLine(cx, cy - maxR, maxR * 2, PB_DIM);
  }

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

  prevSweepX = sx;
  prevSweepY = sy;
  prevWaveAngle = radarAngle;
  radarHasPrev = true;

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
  void onConnect(NimBLEServer *, NimBLEConnInfo &) override {
    bleConnected = true;
    uiDirty = true;
  }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override {
    bleConnected = false;
    uiDirty = true;
  }
};

class RxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *pChar, NimBLEConnInfo &) override {
    NimBLEAttValue val = pChar->getValue();
    if (val.size() == 0) return;
    String chunk(reinterpret_cast<const char *>(val.data()), val.size());
    if (chunk.indexOf("notify") >= 0 || chunk.indexOf("setTime(") >= 0) handleBlePacket(chunk);
    for (size_t i = 0; i < chunk.length(); i++) {
      char c = chunk[i];
      if (c == ';' || c == '\n' || c == '\r') {
        if (rxBuffer.length() > 0) {
          handleBlePacket(rxBuffer);
          rxBuffer = "";
        }
      } else {
        rxBuffer += c;
        if (rxBuffer.length() > 512) rxBuffer = "";
      }
    }
  }
};

static void setupBle() {
  NimBLEDevice::init(DEVICE_NAME);
  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());
  NimBLEService *svc = pServer->createService(SERVICE_UUID);
  pTxCharacteristic = svc->createCharacteristic(CHARACTERISTIC_UUID_TX, NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic *rx = svc->createCharacteristic(
    CHARACTERISTIC_UUID_RX,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  rx->setCallbacks(new RxCallbacks());

  NimBLEAdvertisementData adv;
  adv.setName(DEVICE_NAME);
  adv.addServiceUUID(NimBLEUUID(SERVICE_UUID));
  NimBLEAdvertising *advertising = NimBLEDevice::getAdvertising();
  advertising->setAdvertisementData(adv);
  advertising->start();
  bleInitialized = true;
}

static void playBootAnimation() {
  applyBacklightSolid(true);
  gfx->fillScreen(PB_BG);
  gfx->drawRoundRect(2, 2, 124, 124, 6, PB_BRIGHT);
  drawCenteredText(20, 2, PB_BRIGHT, "DIONOS");
  drawCenteredText(42, 1, PB_AMBER, "ROBCO-ORION v2.6.6");
  gfx->drawRect(11, 74, 106, 12, PB_MID);

  // ~6s smooth progress + ~1s hold = ~7 seconds total
  for (int i = 0; i <= 100; i++) {
    int barW = (104 * i) / 100;
    gfx->fillRect(12, 75, barW, 10, PB_BRIGHT);
    if (i % 5 == 0 || i == 100) {
      char buf[16];
      snprintf(buf, sizeof(buf), "BOOT %d%%", i);
      gfx->fillRect(10, 94, 108, 12, PB_BG);
      drawCenteredText(94, 1, PB_MID, buf);
    }
    delay(60);
  }
  pulseVibro(50);
  delay(940);
}

static void startRingingBuzz(uint32_t now, const char *label) {
  ringingActive = true;
  ringingDrawn = false;
  ringingLabel = label;
  ringingPulseEndMs = now + 7000UL;
  nextRingPulseMs = now;
  wakeAndTouch(now);
  uiDirty = true;
}

static void stopRingingBuzz() {
  ringingActive = false;
  ringingDrawn = false;
  ringingPulseEndMs = 0;
  digitalWrite(VIBRO_PIN, LOW);
  vibroOffMs = 0;
  uiDirty = true;
}

static void updateClocksAndAlarms(uint32_t now) {
  if (timerRunning) {
    uint32_t delta = now - timerLastMs;
    timerLastMs = now;
    if (delta >= timerRemainMs) {
      timerRemainMs = 0;
      timerRunning = false;
      pushAlert("TIMER", "Countdown complete");
      startRingingBuzz(now, "TIMER DONE");
    } else {
      timerRemainMs -= delta;
    }
  } else {
    timerLastMs = now;
  }

  if (swRunning) {
    swElapsedMs += (now - swLastMs);
    swLastMs = now;
  } else {
    swLastMs = now;
  }

  if (timeSynced && alarmEnabled) {
    time_t nowSec = time(nullptr);
    struct tm *t = localtime(&nowSec);
    if (t->tm_year >= 120) {
      int yday = t->tm_yday;
      if (t->tm_hour == alarmHour && t->tm_min == alarmMin && alarmFiredDay != yday) {
        alarmFiredDay = yday;
        pushAlert("ALARM", "Wake buzz");
        startRingingBuzz(now, "ALARM");
      }
    }
  }

  if (ringingActive) {
    if ((int32_t)(now - ringingPulseEndMs) >= 0) {
      stopRingingBuzz();
    } else if (vibEnabled && (int32_t)(now - nextRingPulseMs) >= 0) {
      digitalWrite(VIBRO_PIN, HIGH);
      vibroOffMs = now + 220;
      nextRingPulseMs = now + 500;
    }
  }
}

static void renderUi(uint32_t now) {
  if (screenSleeping) return;

  time_t nowSec = time(nullptr);
  struct tm *t = localtime(&nowSec);
  uint32_t batMv = readBatteryMv();
  float vbat = readBatteryVolts();

  if (ringingActive) {
    if (!ringingDrawn) {
      drawPipFrame(ringingLabel.c_str());
      drawCenteredText(48, 2, PB_WARN, "BUZZ!");
      drawCenteredText(80, 1, PB_BRIGHT, "CLK/BACK: STOP");
      ringingDrawn = true;
      cachedMode = (UiMode)-1;
    }
    return;
  }

  if (uiMode == MODE_RF_RUN && rfCursor == 2) {
    if (uiDirty || cachedMode != uiMode) {
      drawPipFrame("RSSI RADAR");
      drawRadarStatic();
      radarHasPrev = false;
      cachedMode = uiMode;
      uiDirty = false;
    }
    if (now - lastRadarMs >= 90) {
      drawRadarCanvas();
      lastRadarMs = now;
    }
    return;
  }

  if (uiMode == MODE_TIMER || uiMode == MODE_STOPWATCH) {
    bool entering = (cachedMode != uiMode);
    if (entering) {
      drawPipFrame(uiMode == MODE_TIMER ? "TIMER" : "STOPWATCH");
      cachedClockBig = "";
      cachedClockSub = "";
      drawCenteredText(109, 1, PB_MID, uiMode == MODE_TIMER ? "BACK:RESET/EXIT" : "BACK:CLOCKS");
    }

    uint32_t ms = (uiMode == MODE_TIMER) ? timerRemainMs : swElapsedMs;
    uint32_t totalSec = ms / 1000UL;
    uint32_t mins = totalSec / 60UL;
    uint32_t secs = totalSec % 60UL;
    uint32_t tenths = (ms % 1000UL) / 100UL;

    char bigBuf[16];
    snprintf(bigBuf, sizeof(bigBuf), "%02lu:%02lu.%lu",
             (unsigned long)mins, (unsigned long)secs, (unsigned long)tenths);
    String bigStr = bigBuf;

    if (entering || bigStr != cachedClockBig) {
      drawCenteredText(42, 2, PB_BRIGHT, bigStr);
      cachedClockBig = bigStr;
    }

    char subBuf[28];
    if (uiMode == MODE_TIMER) {
      snprintf(subBuf, sizeof(subBuf), "SET:%dM  %s", timerSetMin, timerRunning ? "RUN" : "PAUSE");
    } else {
      snprintf(subBuf, sizeof(subBuf), "LAP %02lu:%02lu.%lu",
               (unsigned long)((swLapMs / 1000UL) / 60UL),
               (unsigned long)((swLapMs / 1000UL) % 60UL),
               (unsigned long)((swLapMs % 1000UL) / 100UL));
    }
    String subStr = subBuf;

    if (entering || subStr != cachedClockSub) {
      gfx->fillRect(8, 72, 112, 30, PB_BG);
      drawCenteredText(74, 1, PB_AMBER, subStr);
      if (uiMode == MODE_TIMER) {
        drawCenteredText(94, 1, PB_MID, timerRunning ? "CLK:PAUSE" : "L/R:MIN CLK:GO");
      } else {
        drawCenteredText(94, 1, PB_MID, swRunning ? "CLK:LAP/STOP" : "CLK:GO L/R:CLR");
      }
      cachedClockSub = subStr;
    }

    cachedMode = uiMode;
    uiDirty = false;
    return;
  }

  if (uiMode == MODE_WIFI_PASS) {
    bool entering = (cachedMode != uiMode);
    if (entering) {
      drawPipFrame("PASS ENTRY");
      drawCenteredText(24, 1, PB_MID, selectedSsid.substring(0, 16));
      gfx->drawRect(8, 38, 112, 16, PB_MID);
      drawCenteredText(94, 1, PB_BRIGHT, "HOLD L/R:FAST SCRL");
      drawCenteredText(109, 1, PB_MID, "CLK:ADD  BACK:EX");
      cachedPassTail = "__INIT__";
      cachedPassCursor = -1;
    }

    String tail = enteredPass;
    if (tail.length() > 16) tail = tail.substring(tail.length() - 16);
    if (entering || tail != cachedPassTail) {
      gfx->fillRect(9, 39, 110, 14, PB_BG);
      drawCenteredText(42, 1, PB_BRIGHT, tail.length() ? tail : "<EMPTY>");
      cachedPassTail = tail;
    }

    if (entering || passCursor != cachedPassCursor) {
      String tok;
      if (passCursor == PASS_OPT_DEL) tok = "[DEL]";
      else if (passCursor == PASS_OPT_OK) tok = "[OK / SAVE]";
      else if (PASS_CHARS[passCursor] == ' ') tok = "[SPACE]";
      else tok = String("[ ") + PASS_CHARS[passCursor] + " ]";

      gfx->fillRect(8, 64, 112, 22, PB_BG);
      drawCenteredText(68, 2, PB_AMBER, tok);
      cachedPassCursor = passCursor;
    }

    cachedMode = uiMode;
    uiDirty = false;
    return;
  }

  if (uiMode == MODE_MENU) {
    bool entering = (cachedMode != MODE_MENU);
    if (entering) {
      drawPipFrame("MENU");
      for (int i = 0; i < MENU_COUNT; i++) {
        int y = 23 + i * 14;
        bool sel = (i == menuCursor);
        drawMenuRow(y, 12, sel ? PB_AMBER : PB_BRIGHT,
                    sel ? (String("> ") + MENU_ITEMS[i] + " <") : String(MENU_ITEMS[i]), sel);
      }
      cachedListCursor = menuCursor;
    } else if (menuCursor != cachedListCursor) {
      int prev = cachedListCursor;
      if (prev >= 0 && prev < MENU_COUNT) {
        drawMenuRow(23 + prev * 14, 12, PB_BRIGHT, String(MENU_ITEMS[prev]), false);
      }
      drawMenuRow(23 + menuCursor * 14, 12, PB_AMBER,
                  String("> ") + MENU_ITEMS[menuCursor] + " <", true);
      cachedListCursor = menuCursor;
    }
    cachedMode = uiMode;
    uiDirty = false;
    return;
  }

  if (uiMode == MODE_CLOCKS) {
    bool entering = (cachedMode != MODE_CLOCKS);
    if (entering) {
      drawPipFrame("CLOCKS");
      for (int i = 0; i < CLOCK_COUNT; i++) {
        int y = 36 + i * 22;
        bool sel = (i == clockCursor);
        drawMenuRow(y, 14, sel ? PB_AMBER : PB_BRIGHT,
                    sel ? (String("> ") + CLOCK_ITEMS[i] + " <") : String(CLOCK_ITEMS[i]), sel);
      }
      cachedListCursor = clockCursor;
    } else if (clockCursor != cachedListCursor) {
      int prev = cachedListCursor;
      if (prev >= 0 && prev < CLOCK_COUNT) {
        drawMenuRow(36 + prev * 22, 14, PB_BRIGHT, String(CLOCK_ITEMS[prev]), false);
      }
      drawMenuRow(36 + clockCursor * 22, 14, PB_AMBER,
                  String("> ") + CLOCK_ITEMS[clockCursor] + " <", true);
      cachedListCursor = clockCursor;
    }
    cachedMode = uiMode;
    uiDirty = false;
    return;
  }

  if (uiMode == MODE_RF_MENU) {
    bool entering = (cachedMode != MODE_RF_MENU);
    if (entering) {
      drawPipFrame("RF TOOLS");
      for (int i = 0; i < RF_COUNT; i++) {
        int y = 30 + i * 19;
        bool sel = (i == rfCursor);
        drawMenuRow(y, 14, sel ? PB_AMBER : PB_BRIGHT,
                    sel ? (String("[") + RF_ITEMS[i] + "]") : String(RF_ITEMS[i]), sel);
      }
      cachedListCursor = rfCursor;
    } else if (rfCursor != cachedListCursor) {
      int prev = cachedListCursor;
      if (prev >= 0 && prev < RF_COUNT) {
        drawMenuRow(30 + prev * 19, 14, PB_BRIGHT, String(RF_ITEMS[prev]), false);
      }
      drawMenuRow(30 + rfCursor * 19, 14, PB_AMBER,
                  String("[") + RF_ITEMS[rfCursor] + "]", true);
      cachedListCursor = rfCursor;
    }
    cachedMode = uiMode;
    uiDirty = false;
    return;
  }

  if (uiMode == MODE_OPTIONS) {
    int stateKey = (autoNtpOnBoot ? 1 : 0) | (vibEnabled ? 2 : 0) | (autoOffIdx << 4);
    bool entering = (cachedMode != MODE_OPTIONS);
    String lines[OPT_COUNT] = {
      "WIFI SETUP",
      autoNtpOnBoot ? "AUTO NTP: ON" : "AUTO NTP: OFF",
      String("VIB: ") + (vibEnabled ? "ON" : "OFF"),
      String("SLEEP: ") + AUTO_OFF_LABELS[autoOffIdx],
      "REBOOT WATCH",
      "SLEEP NOW"
    };
    if (entering) {
      drawPipFrame("OPTIONS");
      for (int i = 0; i < OPT_COUNT; i++) {
        int y = 24 + i * 16;
        bool sel = (i == optCursor);
        uint16_t col = (i == 5) ? PB_WARN : (sel ? PB_AMBER : PB_BRIGHT);
        drawMenuRow(y, 13, col, sel ? (String("> ") + lines[i] + " <") : lines[i], sel);
      }
      cachedListCursor = optCursor;
      cachedListStateKey = stateKey;
    } else if (stateKey != cachedListStateKey) {
      for (int i = 0; i < OPT_COUNT; i++) {
        int y = 24 + i * 16;
        bool sel = (i == optCursor);
        uint16_t col = (i == 5) ? PB_WARN : (sel ? PB_AMBER : PB_BRIGHT);
        drawMenuRow(y, 13, col, sel ? (String("> ") + lines[i] + " <") : lines[i], sel);
      }
      cachedListCursor = optCursor;
      cachedListStateKey = stateKey;
    } else if (optCursor != cachedListCursor) {
      int prev = cachedListCursor;
      if (prev >= 0 && prev < OPT_COUNT) {
        uint16_t pcol = (prev == 5) ? PB_WARN : PB_BRIGHT;
        drawMenuRow(24 + prev * 16, 13, pcol, lines[prev], false);
      }
      uint16_t ncol = (optCursor == 5) ? PB_WARN : PB_AMBER;
      drawMenuRow(24 + optCursor * 16, 13, ncol, String("> ") + lines[optCursor] + " <", true);
      cachedListCursor = optCursor;
    }
    cachedMode = uiMode;
    uiDirty = false;
    return;
  }

  if (uiMode == MODE_WATCH) {
    bool frameChanged = uiDirty || (cachedMode != MODE_WATCH);
    bool voltsChanged = (cachedVolts < 0.0f) || (fabsf(vbat - cachedVolts) >= 0.05f);
    bool timeChanged  = (t->tm_min != cachedMin) || (t->tm_hour != cachedHour) || (t->tm_mday != cachedDay);
    bool stateChanged = (timeSynced != cachedSynced) || (bleConnected != cachedBle);

    if (!frameChanged && !voltsChanged && !timeChanged && !stateChanged) return;

    if (frameChanged) {
      drawPipFrame("DIONOS");
    }

    if (frameChanged || timeChanged) {
      gfx->fillRect(8, 25, 112, 29, PB_BG);
      char timeBuf[8];
      snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d", t->tm_hour, t->tm_min);
      drawCenteredText(28, 3, PB_BRIGHT, timeBuf);

      gfx->fillRect(8, 57, 112, 12, PB_BG);
      static const char *const DAYS[] = {"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"};
      char dateBuf[24];
      snprintf(dateBuf, sizeof(dateBuf), "%s %02d/%02d/%04d",
               DAYS[t->tm_wday % 7], t->tm_mday, t->tm_mon + 1, t->tm_year + 1900);
      drawCenteredText(59, 1, PB_MID, dateBuf);
    }

    if (frameChanged || voltsChanged) {
      drawBatteryHud(75, vbat);
    }

    if (frameChanged || stateChanged) {
      gfx->fillRect(6, 109, 116, 12, PB_BG);
      const char *srcTag = timeSynced ? (rtcOk ? "RTC" : "NTP") : "LOC";
      char footBuf[24];
      snprintf(footBuf, sizeof(footBuf), "%s %s%s CLK:MENU",
               srcTag, bleConnected ? "LINK" : "SCAN", (timerRunning || alarmEnabled) ? "*" : "");
      drawCenteredText(111, 1, PB_MID, footBuf);
    }

    cachedMode = MODE_WATCH;
    cachedMin = t->tm_min;
    cachedHour = t->tm_hour;
    cachedDay = t->tm_mday;
    cachedSynced = timeSynced;
    cachedBle = bleConnected;
    cachedVolts = vbat;
    uiDirty = false;
    return;
  }

  if (!uiDirty && cachedMode == uiMode) return;

  if (uiMode == MODE_ALARM) {
    drawPipFrame("ALARM");
    char buf[16];
    snprintf(buf, sizeof(buf), "%02d:%02d", alarmHour, alarmMin);
    drawCenteredText(38, 3, PB_BRIGHT, buf);
    drawCenteredText(76, 1, alarmEnabled ? PB_AMBER : PB_MID, alarmEnabled ? "STATE: ON" : "STATE: OFF");
    drawCenteredText(94, 1, PB_MID, "L:-15M  R:+15M");
    drawCenteredText(109, 1, PB_MID, "CLK:TOGGLE BACK:EX");
  } else if (uiMode == MODE_TIME) {
    drawPipFrame("TIME SYNC");
    String ssidDisp = savedSsid.length() ? savedSsid.substring(0, 14) : "<NONE>";
    drawCenteredText(25, 1, PB_BRIGHT, String("WIFI:") + ssidDisp);
    drawCenteredText(40, 1, PB_AMBER, rfStatus);
    drawCenteredText(55, 1, PB_MID, autoNtpOnBoot ? "AUTO BOOT: ON" : "AUTO BOOT: OFF");
    drawCenteredText(72, 1, PB_BRIGHT, "CLK:SYNC  L:-1H R:+1H");
    drawCenteredText(90, 1, PB_MID, "OPTIONS->WIFI SCAN");
    drawCenteredText(106, 1, PB_MID, "BACK: STAT");
  } else if (uiMode == MODE_WIFI_PICK) {
    drawPipFrame("SELECT WIFI");
    if (scanResults.empty()) {
      drawCenteredText(56, 1, PB_WARN, "NO NETWORKS FOUND");
      drawCenteredText(98, 1, PB_MID, "BACK: RETURN");
    } else {
      int total = (int)scanResults.size();
      int start = wifiPickCursor - 2;
      if (start < 0) start = 0;
      if (start > total - 5) start = max(0, total - 5);
      int end = min(total, start + 5);
      int row = 0;
      for (int i = start; i < end; i++, row++) {
        int y = 26 + row * 16;
        String line = scanResults[i].label + " " + String(scanResults[i].rssi);
        if (i == wifiPickCursor) {
          gfx->fillRect(8, y - 2, 112, 13, PB_DIM);
          drawCenteredText(y, 1, PB_AMBER, String(">") + line);
        } else {
          drawCenteredText(y, 1, PB_BRIGHT, line);
        }
      }
      drawCenteredText(110, 1, PB_MID, "CLK:PASS  BACK:EX");
    }
  } else if (uiMode == MODE_SYS) {
    drawPipFrame("SYS INFO");
    char b1[24], b2[24], b3[24], b4[24];
    snprintf(b1, sizeof(b1), "BAT: %d%% %.2fV", batteryPercent(vbat), vbat);
    snprintf(b2, sizeof(b2), "ADC12: %lu mV", (unsigned long)batMv);
    snprintf(b3, sizeof(b3), "HEAP: %lu KB", (unsigned long)(ESP.getFreeHeap() / 1024));
    snprintf(b4, sizeof(b4), "RTC:%s DIV:%.1f", rtcOk ? "OK" : "NO", BAT_DIVIDER);
    drawCenteredText(27, 1, PB_AMBER, b1);
    drawCenteredText(45, 1, PB_BRIGHT, b2);
    drawCenteredText(63, 1, PB_MID, b3);
    drawCenteredText(81, 1, PB_BRIGHT, b4);
    drawCenteredText(106, 1, PB_MID, "BACK: STAT");
  } else if (uiMode == MODE_RF_RUN) {
    drawPipFrame(RF_ITEMS[rfCursor]);
    drawCenteredText(25, 1, PB_AMBER, rfStatus);
    if (rfCursor == 3) {
      char s1[24], s2[24];
      snprintf(s1, sizeof(s1), "LAST WIFI: %d", lastWifiCount);
      snprintf(s2, sizeof(s2), "LAST BLE : %d", lastBleCount);
      drawCenteredText(48, 1, PB_BRIGHT, s1);
      drawCenteredText(66, 1, PB_MID, s2);
      drawCenteredText(86, 1, PB_BRIGHT, "CLK: BLE SCAN");
    } else if (scanResults.empty()) {
      drawCenteredText(58, 1, PB_MID, "CLICK TO EXECUTE");
    } else {
      size_t shown = scanResults.size() > 5 ? 5 : scanResults.size();
      for (size_t i = 0; i < shown; i++) {
        String line = scanResults[i].label + " " + String(scanResults[i].rssi);
        drawCenteredText(42 + (int)i * 13, 1, PB_BRIGHT, line);
      }
    }
    drawCenteredText(112, 1, PB_MID, "BACK: RETURN");
  } else if (uiMode == MODE_ALERTS) {
    drawPipFrame("ALERT LOG");
    for (int i = 0; i < 3; i++) {
      int y = 28 + i * 26;
      drawCenteredText(y, 1, (i == 0) ? PB_AMBER : PB_MID, alerts[i].title.substring(0, 18));
      drawCenteredText(y + 11, 1, PB_BRIGHT, alerts[i].body.substring(0, 18));
    }
  }

  cachedMode = uiMode;
  uiDirty = false;
}

static bool pollBtnEdge(BtnState &b, uint32_t now) {
  bool raw = (digitalRead(b.pin) == HIGH);
  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.lastChangeMs = now;
  }
  if ((now - b.lastChangeMs) >= 60 && raw != b.stable) {
    b.stable = raw;
    if (b.stable) {
      b.pressedAtMs = now;
      b.lastRepeatMs = now;
      return true;
    }
  }
  return false;
}

static bool pollBtnRepeat(BtnState &b, uint32_t now, bool &isRepeat) {
  if (pollBtnEdge(b, now)) {
    isRepeat = false;
    return true;
  }
  if (!b.stable) return false;

  uint32_t heldMs = now - b.pressedAtMs;
  if (heldMs < 350) return false;

  uint32_t intervalMs = 220;
  if (heldMs > 2200)      intervalMs = 45;
  else if (heldMs > 1500) intervalMs = 75;
  else if (heldMs > 900)  intervalMs = 120;

  if ((now - b.lastRepeatMs) >= intervalMs) {
    b.lastRepeatMs = now;
    isRepeat = true;
    return true;
  }
  return false;
}

static void adjustAlarmMinutes(int deltaMin) {
  int total = alarmHour * 60 + alarmMin + deltaMin;
  total %= 1440;
  if (total < 0) total += 1440;
  alarmHour = total / 60;
  alarmMin = total % 60;
  alarmFiredDay = -1;
  savePrefs();
}

void setup() {
  pinMode(VIBRO_PIN, OUTPUT);
  digitalWrite(VIBRO_PIN, LOW);

  pinMode(LEVER_LEFT,  INPUT_PULLDOWN);
  pinMode(LEVER_RIGHT, INPUT_PULLDOWN);
  pinMode(LEVER_PUSH,  INPUT_PULLDOWN);
  pinMode(BTN_BACK_PIN, INPUT_PULLDOWN);

  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(BAT_ADC_PIN, ADC_11db);

  loadPrefs();
  applyUkTimezone();
  applyBacklightSolid(false);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  readRtcToSystemTime();

  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(120);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(240);

  bus->begin(8000000);
  gfx->begin(8000000);
  gfx->displayOn();
  gfx->invertDisplay(true);

  playBootAnimation();
  setupBle();

  if (autoNtpOnBoot && savedSsid.length() > 0) {
    syncNtpOverWifi(savedSsid, savedPass, true);
  }

  uint32_t now = millis();
  lastActivityMs = now;
  timerLastMs = now;
  swLastMs = now;
  uiDirty = true;
  renderUi(now);
}

void loop() {
  uint32_t now = millis();

  if (vibroOffMs != 0 && (int32_t)(now - vibroOffMs) >= 0) {
    digitalWrite(VIBRO_PIN, LOW);
    vibroOffMs = 0;
  }

  updateClocksAndAlarms(now);

  uint32_t timeout = AUTO_OFF_MS[autoOffIdx];
  if (!ringingActive && !screenSleeping && timeout > 0 && (now - lastActivityMs >= timeout)) {
    applyBacklightSolid(false);
  }

  bool isRep = false;
  if (pollBtnRepeat(btnLeft, now, isRep)) {
    bool wasSleeping = wakeAndTouch(now);
    if (ringingActive) {
      stopRingingBuzz();
    } else if (!wasSleeping) {
      if (!isRep) pulseVibro(20);
      if (uiMode == MODE_MENU) menuCursor = (menuCursor + 1) % MENU_COUNT;
      else if (uiMode == MODE_CLOCKS) clockCursor = (clockCursor + 1) % CLOCK_COUNT;
      else if (uiMode == MODE_TIMER && !timerRunning) {
        timerSetMin = max(1, timerSetMin - (isRep ? 5 : 1));
        timerRemainMs = (uint32_t)timerSetMin * 60UL * 1000UL;
        savePrefs();
      } else if (uiMode == MODE_STOPWATCH && !swRunning) {
        swElapsedMs = 0;
        swLapMs = 0;
      } else if (uiMode == MODE_ALARM) {
        adjustAlarmMinutes(isRep ? -60 : -15);
      } else if (uiMode == MODE_RF_MENU) rfCursor = (rfCursor + 1) % RF_COUNT;
      else if (uiMode == MODE_OPTIONS) optCursor = (optCursor + 1) % OPT_COUNT;
      else if (uiMode == MODE_TIME) trimClockHours(-1);
      else if (uiMode == MODE_WIFI_PICK && !scanResults.empty()) {
        wifiPickCursor = (wifiPickCursor + 1) % (int)scanResults.size();
      } else if (uiMode == MODE_WIFI_PASS) {
        passCursor = (passCursor + PASS_OPT_TOTAL - 1) % PASS_OPT_TOTAL;
      } else if (!isRep && uiMode != MODE_TIMER && uiMode != MODE_STOPWATCH) {
        uiMode = MODE_MENU;
      }
      uiDirty = true;
    }
  }

  if (pollBtnRepeat(btnRight, now, isRep)) {
    bool wasSleeping = wakeAndTouch(now);
    if (ringingActive) {
      stopRingingBuzz();
    } else if (!wasSleeping) {
      if (!isRep) pulseVibro(20);
      if (uiMode == MODE_MENU) menuCursor = (menuCursor + MENU_COUNT - 1) % MENU_COUNT;
      else if (uiMode == MODE_CLOCKS) clockCursor = (clockCursor + CLOCK_COUNT - 1) % CLOCK_COUNT;
      else if (uiMode == MODE_TIMER && !timerRunning) {
        timerSetMin = min(180, timerSetMin + (isRep ? 5 : 1));
        timerRemainMs = (uint32_t)timerSetMin * 60UL * 1000UL;
        savePrefs();
      } else if (uiMode == MODE_STOPWATCH && !swRunning) {
        swElapsedMs = 0;
        swLapMs = 0;
      } else if (uiMode == MODE_ALARM) {
        adjustAlarmMinutes(isRep ? 60 : 15);
      } else if (uiMode == MODE_RF_MENU) rfCursor = (rfCursor + RF_COUNT - 1) % RF_COUNT;
      else if (uiMode == MODE_OPTIONS) optCursor = (optCursor + OPT_COUNT - 1) % OPT_COUNT;
      else if (uiMode == MODE_TIME) trimClockHours(1);
      else if (uiMode == MODE_WIFI_PICK && !scanResults.empty()) {
        wifiPickCursor = (wifiPickCursor + (int)scanResults.size() - 1) % (int)scanResults.size();
      } else if (uiMode == MODE_WIFI_PASS) {
        passCursor = (passCursor + 1) % PASS_OPT_TOTAL;
      } else if (!isRep && uiMode != MODE_TIMER && uiMode != MODE_STOPWATCH) {
        uiMode = MODE_RF_MENU;
      }
      uiDirty = true;
    }
  }

  if (pollBtnEdge(btnPush, now)) {
    bool wasSleeping = wakeAndTouch(now);
    if (ringingActive) {
      stopRingingBuzz();
    } else if (!wasSleeping) {
      pulseVibro(30);
      if (uiMode == MODE_WATCH) {
        uiMode = MODE_MENU;
      } else if (uiMode == MODE_MENU) {
        if (menuCursor == 0) uiMode = MODE_WATCH;
        else if (menuCursor == 1) uiMode = MODE_CLOCKS;
        else if (menuCursor == 2) uiMode = MODE_TIME;
        else if (menuCursor == 3) uiMode = MODE_SYS;
        else if (menuCursor == 4) uiMode = MODE_RF_MENU;
        else if (menuCursor == 5) uiMode = MODE_ALERTS;
        else if (menuCursor == 6) uiMode = MODE_OPTIONS;
      } else if (uiMode == MODE_CLOCKS) {
        if (clockCursor == 0) uiMode = MODE_TIMER;
        else if (clockCursor == 1) uiMode = MODE_STOPWATCH;
        else uiMode = MODE_ALARM;
      } else if (uiMode == MODE_TIMER) {
        if (timerRemainMs == 0) timerRemainMs = (uint32_t)timerSetMin * 60UL * 1000UL;
        timerRunning = !timerRunning;
        timerLastMs = now;
      } else if (uiMode == MODE_STOPWATCH) {
        if (!swRunning) {
          swRunning = true;
          swLastMs = now;
        } else {
          swLapMs = swElapsedMs;
          swRunning = false;
        }
      } else if (uiMode == MODE_ALARM) {
        alarmEnabled = !alarmEnabled;
        alarmFiredDay = -1;
        savePrefs();
      } else if (uiMode == MODE_TIME) {
        if (savedSsid.length() > 0) {
          syncNtpOverWifi(savedSsid, savedPass, true);
        } else {
          drawPipFrame("SCANNING WIFI");
          drawCenteredText(56, 1, PB_BRIGHT, "PLEASE WAIT...");
          runWifiScan();
          wifiPickCursor = 0;
          uiMode = MODE_WIFI_PICK;
        }
      } else if (uiMode == MODE_WIFI_PICK && !scanResults.empty()) {
        selectedSsid = scanResults[wifiPickCursor].fullSsid;
        enteredPass = "";
        passCursor = 0;
        uiMode = MODE_WIFI_PASS;
      } else if (uiMode == MODE_WIFI_PASS) {
        if (passCursor == PASS_OPT_DEL) {
          if (enteredPass.length() > 0) enteredPass.remove(enteredPass.length() - 1);
        } else if (passCursor == PASS_OPT_OK) {
          savedSsid = selectedSsid;
          savedPass = enteredPass;
          savePrefs();
          syncNtpOverWifi(savedSsid, savedPass, true);
          uiMode = MODE_TIME;
        } else {
          enteredPass += PASS_CHARS[passCursor];
        }
      } else if (uiMode == MODE_RF_MENU) {
        uiMode = MODE_RF_RUN;
        if (rfCursor == 0) { scanResults.clear(); runWifiScan(); }
        else if (rfCursor == 1) { scanResults.clear(); runBleScan(); }
        else if (rfCursor == 2 && scanResults.empty()) runBleScan();
        else if (rfCursor == 3) rfStatus = "LAST COUNTS";
      } else if (uiMode == MODE_RF_RUN) {
        if (rfCursor == 0) { scanResults.clear(); runWifiScan(); }
        else if (rfCursor == 1 || rfCursor == 2 || rfCursor == 3) { scanResults.clear(); runBleScan(); }
      } else if (uiMode == MODE_OPTIONS) {
        if (optCursor == 0) {
          drawPipFrame("SCANNING WIFI");
          drawCenteredText(56, 1, PB_BRIGHT, "PLEASE WAIT...");
          runWifiScan();
          wifiPickCursor = 0;
          uiMode = MODE_WIFI_PICK;
        } else if (optCursor == 1) {
          autoNtpOnBoot = !autoNtpOnBoot;
          savePrefs();
        } else if (optCursor == 2) {
          vibEnabled = !vibEnabled;
          savePrefs();
          pulseVibro(45);
        } else if (optCursor == 3) {
          autoOffIdx = (autoOffIdx + 1) % AUTO_OFF_COUNT;
          savePrefs();
        } else if (optCursor == 4) {
          pulseVibro(60);
          delay(80);
          ESP.restart();
        } else if (optCursor == 5) {
          shutdownHardware();
        }
      }
      uiDirty = true;
    }
  }

  if (pollBtnEdge(btnBack, now)) {
    bool wasSleeping = wakeAndTouch(now);
    if (ringingActive) {
      stopRingingBuzz();
    } else if (!wasSleeping) {
      pulseVibro(20);
      if (uiMode == MODE_TIMER && !timerRunning && timerRemainMs != (uint32_t)timerSetMin * 60UL * 1000UL) {
        timerRemainMs = (uint32_t)timerSetMin * 60UL * 1000UL;
      } else if (uiMode == MODE_TIMER || uiMode == MODE_STOPWATCH || uiMode == MODE_ALARM) {
        uiMode = MODE_CLOCKS;
      } else if (uiMode == MODE_CLOCKS) uiMode = MODE_MENU;
      else if (uiMode == MODE_WIFI_PASS) uiMode = MODE_WIFI_PICK;
      else if (uiMode == MODE_WIFI_PICK) uiMode = MODE_OPTIONS;
      else if (uiMode == MODE_RF_RUN) uiMode = MODE_RF_MENU;
      else if (uiMode != MODE_WATCH) uiMode = MODE_WATCH;
      else uiMode = MODE_MENU;
      uiDirty = true;
    }
  }

  if (btnBack.stable && (now - btnBack.pressedAtMs >= 1500)) {
    shutdownHardware();
  }

  if (now - lastTickMs >= 90) {
    renderUi(now);
    lastTickMs = now;
  }
  delay(10);
}
