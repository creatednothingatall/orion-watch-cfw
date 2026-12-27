#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <NimBLEDevice.h>
#include <WiFi.h>
#include <esp_system.h>
#include <sys/time.h>
#include <time.h>
#include <vector>

// Confirmed Orion Watch display & battery pins (schematic v1.0)
static constexpr int TFT_BL_PIN   = 36; // Active-low backlight
static constexpr int TFT_RST_PIN  = 17;
static constexpr int TFT_DC_PIN   = 18;
static constexpr int TFT_MOSI     = 19;
static constexpr int TFT_SCK      = 20;
static constexpr int BAT_ADC_PIN  = 12;

// Confirmed Orion Watch button & power pins (schematic v1.0)
static constexpr int BTN_BACK_PIN   = 14; // SW4: Back / Power (active-HIGH)
static constexpr int BTN_PWR_OFF    = 21; // POWEROFF latch
static constexpr int LEVER_RIGHT    = 38; // Jog wheel direction 1 (active-HIGH)
static constexpr int LEVER_PUSH     = 39; // Jog wheel click (active-HIGH)
static constexpr int LEVER_LEFT     = 40; // Jog wheel direction 2 (active-HIGH)

// Nordic UART Service UUIDs
#define SERVICE_UUID           "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID_RX "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID_TX "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

// Wi-Fi credentials (leave empty to use BLE/manual fallback)
static const char *WIFI_SSID = "";
static const char *WIFI_PASS = "";
static const char *NTP_TZ    = "GMT0BST,M3.5.0/1,M10.5.0";

// Pip-Boy 3000 RGB565 palette
static constexpr uint16_t PB_BG      = 0x0000;
static constexpr uint16_t PB_BRIGHT  = 0x07E0; // Phosphor green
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

enum UiMode {
  MODE_WATCH = 0,
  MODE_MENU,
  MODE_RADIO,
  MODE_HACKS,
  MODE_HACK_RUN,
  MODE_ALERT
};

static UiMode uiMode = MODE_WATCH;
static int menuCursor = 0;
static int hackCursor = 0;
static int spoofIdx = 0;

static const char *const MENU_ITEMS[] = {
  "STAT FACE",
  "WIFI NTP",
  "RADIO INFO",
  "HACKS LAB",
  "ALERTS"
};
static constexpr int MENU_COUNT = sizeof(MENU_ITEMS) / sizeof(MENU_ITEMS[0]);

static const char *const HACK_ITEMS[] = {
  "WIFI SCAN",
  "BLE SCAN",
  "SPOOF ID",
  "RSSI RADAR"
};
static constexpr int HACK_COUNT = sizeof(HACK_ITEMS) / sizeof(HACK_ITEMS[0]);

static const char *const SPOOF_NAMES[] = {
  "ORION-DEV",
  "VAULT-3000",
  "GHOST-AP",
  "PIP-PROBE"
};
static constexpr int SPOOF_COUNT = sizeof(SPOOF_NAMES) / sizeof(SPOOF_NAMES[0]);

struct ScanEntry {
  String label;
  int rssi;
};
static std::vector<ScanEntry> scanResults;
static String hackStatus = "READY";

static NimBLEServer *pServer = nullptr;
static NimBLECharacteristic *pTxCharacteristic = nullptr;
static volatile bool bleConnected = false;
static bool bleInitialized = false;
static bool timeSynced = false;
static bool backlightOn = true;

static String rxBuffer = "";
static String lastAlertTitle = "NO ALERTS";
static String lastAlertBody  = "Waiting for packet";

static bool uiDirty = true;
static uint32_t lastTickMs = 0;
static int cachedMin = -1;
static int cachedSec = -1;
static float cachedVolts = -1.0f;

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

  // Subtle CRT horizontal scanlines
  for (int y = 22; y < 122; y += 4) {
    gfx->drawFastHLine(6, y, 116, 0x0120);
  }
}

static void setBacklight(bool on) {
  backlightOn = on;
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, on ? LOW : HIGH);
  uiDirty = true;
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

static void drawBatteryBar(int y, float v) {
  int pct = batteryPercent(v);
  int segs = (pct + 19) / 20; // 0..5 bars
  int startX = 16;
  int segW = 16;
  int gap = 3;

  gfx->drawRect(startX - 2, y - 2, (segW + gap) * 5 + 1, 12, PB_MID);
  gfx->fillRect(startX + (segW + gap) * 5 - 1, y + 1, 3, 6, PB_MID);

  for (int i = 0; i < 5; i++) {
    uint16_t col = PB_DIM;
    if (i < segs) {
      col = (pct <= 20) ? PB_WARN : (pct <= 40 ? PB_AMBER : PB_BRIGHT);
    }
    gfx->fillRect(startX + i * (segW + gap), y, segW - 2, 8, col);
  }
}

static void applyEpochTime(time_t epochSec) {
  if (epochSec < 1700000000) return;
  timeval tv{.tv_sec = epochSec, .tv_usec = 0};
  settimeofday(&tv, nullptr);
  timeSynced = true;
  uiDirty = true;
}

static void syncNtpOverWifi() {
  hackStatus = "WIFI SYNC...";
  uiDirty = true;

  if (strlen(WIFI_SSID) == 0) {
    hackStatus = "NO SSID SET";
    uiDirty = true;
    return;
  }

  // Pause BLE advertising to avoid 2.4GHz contention during Wi-Fi sync
  if (bleInitialized) {
    NimBLEDevice::getAdvertising()->stop();
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  uint32_t start = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - start < 10000)) {
    delay(200);
  }

  if (WiFi.status() == WL_CONNECTED) {
    configTzTime(NTP_TZ, "pool.ntp.org", "time.nist.gov");
    struct tm timeinfo{};
    if (getLocalTime(&timeinfo, 8000)) {
      timeSynced = true;
      hackStatus = "NTP LOCKED";
    } else {
      hackStatus = "NTP TIMEOUT";
    }
  } else {
    hackStatus = "WIFI FAIL";
  }

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);

  if (bleInitialized) {
    NimBLEDevice::getAdvertising()->start();
  }
  uiDirty = true;
}

static void runWifiScan() {
  scanResults.clear();
  hackStatus = "SCANNING 2.4G...";
  uiDirty = true;

  if (bleInitialized) {
    NimBLEDevice::getAdvertising()->stop();
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true);
  for (int i = 0; i < n && i < 5; i++) {
    String ssid = WiFi.SSID(i);
    if (ssid.length() == 0) ssid = "<HIDDEN>";
    scanResults.push_back({ssid.substring(0, 12), WiFi.RSSI(i)});
  }
  WiFi.scanDelete();
  WiFi.mode(WIFI_OFF);

  if (bleInitialized) {
    NimBLEDevice::getAdvertising()->start();
  }
  hackStatus = String("FOUND: ") + n + " APS";
  uiDirty = true;
}

static void runBleScan() {
  scanResults.clear();
  hackStatus = "BLE SWEEP...";
  uiDirty = true;

  if (!bleInitialized) return;
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  NimBLEScanResults results = scan->getResults(2500, false);

  int count = results.getCount();
  for (int i = 0; i < count && i < 5; i++) {
    const NimBLEAdvertisedDevice *dev = results.getDevice(i);
    String name = dev->getName().c_str();
    if (name.length() == 0) name = dev->getAddress().toString().c_str();
    scanResults.push_back({name.substring(0, 12), dev->getRSSI()});
  }
  scan->clearResults();
  hackStatus = String("BLE: ") + count + " DEVS";
  uiDirty = true;
}

static void applySpoofIdentity() {
  const char *alias = SPOOF_NAMES[spoofIdx];
  if (bleInitialized) {
    NimBLEDevice::getAdvertising()->stop();
    NimBLEDevice::setDeviceName(alias);
    NimBLEAdvertisementData adv;
    adv.setName(alias);
    adv.addServiceUUID(NimBLEUUID(SERVICE_UUID));
    NimBLEDevice::getAdvertising()->setAdvertisementData(adv);
    NimBLEDevice::getAdvertising()->start();
  }
  hackStatus = String("ID: ") + alias;
  uiDirty = true;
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

  if (line.equalsIgnoreCase("hello") && bleConnected && pTxCharacteristic) {
    const char *reply = "hello;";
    pTxCharacteristic->setValue(reinterpret_cast<const uint8_t *>(reply), strlen(reply));
    pTxCharacteristic->notify();
    return;
  }

  int tIdx = line.indexOf("setTime(");
  if (tIdx >= 0) {
    int eIdx = line.indexOf(")", tIdx);
    if (eIdx > tIdx) {
      applyEpochTime((time_t)line.substring(tIdx + 8, eIdx).toDouble());
    }
  }

  if (line.indexOf("notify") >= 0 || line.indexOf("\"title\"") >= 0 || line.indexOf("\"body\"") >= 0) {
    String title = extractJsonField(line, "title");
    String body  = extractJsonField(line, "body");
    if (title.length() > 0 || body.length() > 0) {
      lastAlertTitle = title.length() ? title : "ALERT";
      lastAlertBody  = body;
      uiMode = MODE_ALERT;
      uiDirty = true;
    }
  }
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &) override { bleConnected = true; uiDirty = true; }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override { bleConnected = false; uiDirty = true; }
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
        if (rxBuffer.length() > 0) { handleBlePacket(rxBuffer); rxBuffer = ""; }
      } else {
        rxBuffer += c;
        if (rxBuffer.length() > 512) rxBuffer = "";
      }
    }
  }
};

static void setupBle() {
  NimBLEDevice::init(SPOOF_NAMES[spoofIdx]);
  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());
  NimBLEService *svc = pServer->createService(SERVICE_UUID);
  pTxCharacteristic = svc->createCharacteristic(CHARACTERISTIC_UUID_TX, NIMBLE_PROPERTY::NOTIFY);
  NimBLECharacteristic *rx = svc->createCharacteristic(CHARACTERISTIC_UUID_RX, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  rx->setCallbacks(new RxCallbacks());
  svc->start();

  NimBLEAdvertisementData adv;
  adv.setName(SPOOF_NAMES[spoofIdx]);
  adv.addServiceUUID(NimBLEUUID(SERVICE_UUID));
  NimBLEAdvertising *advertising = NimBLEDevice::getAdvertising();
  advertising->setAdvertisementData(adv);
  advertising->start();
  bleInitialized = true;
}

static void playBootAnimation() {
  setBacklight(false);
  gfx->fillScreen(PB_BG);
  gfx->drawRoundRect(2, 2, 124, 124, 6, PB_BRIGHT);
  drawCenteredText(22, 2, PB_BRIGHT, "DIONOS");
  drawCenteredText(44, 1, PB_AMBER, "ROBCO-ORION 3000");

  for (int i = 0; i <= 100; i += 10) {
    int barW = (104 * i) / 100;
    gfx->drawRect(11, 74, 106, 12, PB_MID);
    gfx->fillRect(12, 75, barW, 10, PB_BRIGHT);
    char buf[16];
    snprintf(buf, sizeof(buf), "BOOT %d%%", i);
    gfx->fillRect(10, 94, 108, 12, PB_BG);
    drawCenteredText(94, 1, PB_MID, buf);
    delay(65);
  }
  setBacklight(true);
  delay(350);
}

static void renderUi() {
  time_t nowSec = time(nullptr);
  struct tm *t = localtime(&nowSec);
  float vbat = readBatteryVolts();

  if (uiMode == MODE_WATCH) {
    if (!uiDirty && t->tm_min == cachedMin && t->tm_sec == cachedSec && fabsf(vbat - cachedVolts) < 0.05f) {
      return;
    }
    drawPipFrame("DIONOS STAT");

    char timeBuf[8];
    snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d", t->tm_hour, t->tm_min);
    drawCenteredText(30, 3, PB_BRIGHT, timeBuf);

    static const char *const DAYS[] = {"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"};
    char dateBuf[24];
    snprintf(dateBuf, sizeof(dateBuf), "%s %02d/%02d/%04d",
             DAYS[t->tm_wday % 7], t->tm_mday, t->tm_mon + 1, t->tm_year + 1900);
    drawCenteredText(62, 1, PB_MID, dateBuf);

    drawBatteryBar(78, vbat);

    char batBuf[24];
    snprintf(batBuf, sizeof(batBuf), "%.2fV %d%% %s", vbat, batteryPercent(vbat), timeSynced ? "NTP" : "LOC");
    drawCenteredText(94, 1, PB_AMBER, batBuf);

    drawCenteredText(111, 1, PB_MID, bleConnected ? "BLE:LINKED  CLK:MENU" : "BLE:SCAN    CLK:MENU");

    cachedMin = t->tm_min;
    cachedSec = t->tm_sec;
    cachedVolts = vbat;
    uiDirty = false;
    return;
  }

  if (!uiDirty) return;

  if (uiMode == MODE_MENU) {
    drawPipFrame("PIP MENU");
    for (int i = 0; i < MENU_COUNT; i++) {
      int y = 28 + i * 17;
      if (i == menuCursor) {
        gfx->fillRect(10, y - 2, 108, 13, PB_DIM);
        drawCenteredText(y, 1, PB_AMBER, String("> ") + MENU_ITEMS[i] + " <");
      } else {
        drawCenteredText(y, 1, PB_BRIGHT, MENU_ITEMS[i]);
      }
    }
  } else if (uiMode == MODE_RADIO) {
    drawPipFrame("WIFI / NTP");
    drawCenteredText(32, 1, PB_BRIGHT, strlen(WIFI_SSID) ? WIFI_SSID : "SSID NOT SET");
    drawCenteredText(50, 1, PB_AMBER, hackStatus);
    drawCenteredText(70, 1, PB_MID, timeSynced ? "CLOCK: SYNCED" : "CLOCK: UNSYNCED");
    drawCenteredText(96, 1, PB_BRIGHT, "CLICK: SYNC NTP");
  } else if (uiMode == MODE_HACKS) {
    drawPipFrame("HACKS LAB");
    for (int i = 0; i < HACK_COUNT; i++) {
      int y = 30 + i * 19;
      if (i == hackCursor) {
        gfx->fillRect(10, y - 2, 108, 14, PB_DIM);
        drawCenteredText(y, 1, PB_WARN, String("[") + HACK_ITEMS[i] + "]");
      } else {
        drawCenteredText(y, 1, PB_BRIGHT, HACK_ITEMS[i]);
      }
    }
  } else if (uiMode == MODE_HACK_RUN) {
    drawPipFrame(HACK_ITEMS[hackCursor]);
    drawCenteredText(26, 1, PB_AMBER, hackStatus);
    if (scanResults.empty()) {
      drawCenteredText(58, 1, PB_MID, "CLICK TO EXECUTE");
    } else {
      for (size_t i = 0; i < scanResults.size(); i++) {
        String line = scanResults[i].label + " " + String(scanResults[i].rssi);
        drawCenteredText(42 + (int)i * 14, 1, PB_BRIGHT, line);
      }
    }
    drawCenteredText(112, 1, PB_MID, "BACK: RETURN");
  } else if (uiMode == MODE_ALERT) {
    drawPipFrame("ALERT LOG");
    drawCenteredText(36, 1, PB_AMBER, lastAlertTitle.substring(0, 18));
    drawCenteredText(58, 1, PB_BRIGHT, lastAlertBody.substring(0, 18));
    drawCenteredText(112, 1, PB_MID, "BACK: STAT");
  }

  uiDirty = false;
}

static bool pollBtnEdge(BtnState &b, uint32_t now) {
  bool raw = (digitalRead(b.pin) == HIGH);
  if (raw != b.lastRaw) {
    b.lastRaw = raw;
    b.lastChangeMs = now;
  }
  if ((now - b.lastChangeMs) >= 25 && raw != b.stable) {
    b.stable = raw;
    if (b.stable) {
      b.pressedAtMs = now;
      return true;
    }
  }
  return false;
}

void setup() {
  pinMode(BTN_PWR_OFF, OUTPUT);
  digitalWrite(BTN_PWR_OFF, LOW);

  pinMode(LEVER_LEFT,  INPUT_PULLDOWN);
  pinMode(LEVER_RIGHT, INPUT_PULLDOWN);
  pinMode(LEVER_PUSH,  INPUT_PULLDOWN);
  pinMode(BTN_BACK_PIN, INPUT_PULLDOWN);

  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(BAT_ADC_PIN, ADC_11db);

  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(120);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(240);

  bus->begin(12000000);
  gfx->begin(12000000);
  gfx->displayOn();
  gfx->invertDisplay(true);

  playBootAnimation();
  setupBle();
  uiDirty = true;
  renderUi();
}

void loop() {
  uint32_t now = millis();

  if (pollBtnEdge(btnLeft, now)) {
    if (uiMode == MODE_MENU) {
      menuCursor = (menuCursor + MENU_COUNT - 1) % MENU_COUNT;
    } else if (uiMode == MODE_HACKS) {
      hackCursor = (hackCursor + HACK_COUNT - 1) % HACK_COUNT;
    } else if (uiMode == MODE_HACK_RUN && hackCursor == 2) {
      spoofIdx = (spoofIdx + SPOOF_COUNT - 1) % SPOOF_COUNT;
      applySpoofIdentity();
    } else {
      uiMode = MODE_MENU;
    }
    uiDirty = true;
  }

  if (pollBtnEdge(btnRight, now)) {
    if (uiMode == MODE_MENU) {
      menuCursor = (menuCursor + 1) % MENU_COUNT;
    } else if (uiMode == MODE_HACKS) {
      hackCursor = (hackCursor + 1) % HACK_COUNT;
    } else if (uiMode == MODE_HACK_RUN && hackCursor == 2) {
      spoofIdx = (spoofIdx + 1) % SPOOF_COUNT;
      applySpoofIdentity();
    } else {
      uiMode = MODE_HACKS;
    }
    uiDirty = true;
  }

  if (pollBtnEdge(btnPush, now)) {
    if (uiMode == MODE_WATCH) {
      uiMode = MODE_MENU;
    } else if (uiMode == MODE_MENU) {
      if (menuCursor == 0) uiMode = MODE_WATCH;
      else if (menuCursor == 1) uiMode = MODE_RADIO;
      else if (menuCursor == 2) { hackStatus = bleConnected ? "BLE LINKED" : "BLE ADV"; uiMode = MODE_RADIO; }
      else if (menuCursor == 3) uiMode = MODE_HACKS;
      else if (menuCursor == 4) uiMode = MODE_ALERT;
    } else if (uiMode == MODE_RADIO) {
      syncNtpOverWifi();
    } else if (uiMode == MODE_HACKS) {
      uiMode = MODE_HACK_RUN;
      scanResults.clear();
      if (hackCursor == 0) runWifiScan();
      else if (hackCursor == 1) runBleScan();
      else if (hackCursor == 2) applySpoofIdentity();
      else if (hackCursor == 3) runBleScan();
    } else if (uiMode == MODE_HACK_RUN) {
      if (hackCursor == 0) runWifiScan();
      else if (hackCursor == 1 || hackCursor == 3) runBleScan();
      else if (hackCursor == 2) applySpoofIdentity();
    }
    uiDirty = true;
  }

  if (pollBtnEdge(btnBack, now)) {
    if (uiMode == MODE_HACK_RUN) uiMode = MODE_HACKS;
    else if (uiMode != MODE_WATCH) uiMode = MODE_WATCH;
    else setBacklight(!backlightOn);
    uiDirty = true;
  }

  if (btnBack.stable && (now - btnBack.pressedAtMs >= 1500)) {
    setBacklight(false);
    digitalWrite(BTN_PWR_OFF, HIGH);
    delay(500);
  }

  if (now - lastTickMs >= 250) {
    renderUi();
    lastTickMs = now;
  }
  delay(10);
}
