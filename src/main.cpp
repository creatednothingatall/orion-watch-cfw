#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <NimBLEDevice.h>
#include <esp_system.h>
#include <sys/time.h>
#include <time.h>

// Confirmed Orion Watch display & battery pins (from schematic v1.0)
static constexpr int TFT_BL_PIN   = 36; // Active-low backlight
static constexpr int TFT_RST_PIN  = 17;
static constexpr int TFT_DC_PIN   = 18;
static constexpr int TFT_MOSI     = 19;
static constexpr int TFT_SCK      = 20;
static constexpr int BAT_ADC_PIN  = 12;

// Confirmed Orion Watch button & power pins (from schematic v1.0)
static constexpr int BTN_BACK_PIN   = 14; // SW4: Back / Power (active-HIGH)
static constexpr int BTN_PWR_OFF    = 21; // POWEROFF latch
static constexpr int LEVER_RIGHT    = 38; // Jog wheel direction 1 (active-HIGH)
static constexpr int LEVER_PUSH     = 39; // Jog wheel click (active-HIGH)
static constexpr int LEVER_LEFT     = 40; // Jog wheel direction 2 (active-HIGH)

// Nordic UART Service UUIDs confirmed on stock Orion Watch
#define SERVICE_UUID           "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID_RX "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID_TX "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

// Pip-Boy RGB565 palette
static constexpr uint16_t PIP_BG    = 0x0000;
static constexpr uint16_t PIP_GREEN = 0x07E0;
static constexpr uint16_t PIP_DIM   = 0x0320;
static constexpr uint16_t PIP_AMBER = 0xFD20;

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  TFT_DC_PIN, GFX_NOT_DEFINED, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED
);
Arduino_GFX *gfx = new Arduino_ST7735(
  bus, TFT_RST_PIN, 1, true, 128, 128, 0, 32, 0, 32
);

static NimBLEServer *pServer = nullptr;
static NimBLECharacteristic *pTxCharacteristic = nullptr;
static volatile bool bleConnected = false;
static bool oldBleConnected = false;
static bool timeSynced = false;
static bool backlightOn = true;

static String rxBuffer = "";
static String lastNotifTitle = "NO ALERTS";
static String lastNotifBody  = "";
static String lastBtnName    = "NONE";

static uint8_t screenIdx = 0;
static uint32_t lastVoltsMs = 0;
static bool chromeDirty = true;
static bool contentDirty = true;

// Cached UI state to prevent flicker
static int cachedScreen = -1;
static int cachedMin = -1;
static int cachedHour = -1;
static bool cachedSynced = false;
static bool cachedBle = false;
static bool cachedBl = true;
static String cachedBtn = "";
static String cachedTitle = "";
static String cachedBody = "";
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

static void setBacklight(bool on) {
  backlightOn = on;
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, on ? LOW : HIGH);
  contentDirty = true;
}

static float readBatteryVolts() {
  return (analogReadMilliVolts(BAT_ADC_PIN) / 1000.0f) * 2.0f;
}

static String extractJsonField(const String &json, const char *key) {
  String pat = String("\"") + key + "\":\"";
  int start = json.indexOf(pat);
  if (start < 0) return "";
  start += pat.length();
  int end = json.indexOf("\"", start);
  if (end < 0) return "";
  return json.substring(start, end);
}

static void applyEpochTime(time_t epochSec) {
  if (epochSec < 1700000000) return;
  timeval tv{};
  tv.tv_sec = epochSec;
  tv.tv_usec = 0;
  settimeofday(&tv, nullptr);
  timeSynced = true;
  contentDirty = true;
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
    int endIdx = line.indexOf(")", tIdx);
    if (endIdx > tIdx) {
      applyEpochTime((time_t)line.substring(tIdx + 8, endIdx).toDouble());
    }
  }

  if (line.indexOf("notify") >= 0 || line.indexOf("\"title\"") >= 0 || line.indexOf("\"body\"") >= 0) {
    String title = extractJsonField(line, "title");
    String body  = extractJsonField(line, "body");
    if (title.length() > 0 || body.length() > 0) {
      lastNotifTitle = title.length() ? title : "ALERT";
      lastNotifBody  = body;
      screenIdx = 2;
      chromeDirty = true;
      contentDirty = true;
    }
  }
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *server, NimBLEConnInfo &connInfo) override {
    (void)server;
    (void)connInfo;
    bleConnected = true;
    contentDirty = true;
  }
  void onDisconnect(NimBLEServer *server, NimBLEConnInfo &connInfo, int reason) override {
    (void)server;
    (void)connInfo;
    (void)reason;
    bleConnected = false;
    contentDirty = true;
  }
};

class RxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *pCharacteristic, NimBLEConnInfo &connInfo) override {
    (void)connInfo;
    NimBLEAttValue val = pCharacteristic->getValue();
    if (val.size() == 0) return;

    String chunk(reinterpret_cast<const char *>(val.data()), val.size());
    if (chunk.indexOf("notify") >= 0 || chunk.indexOf("setTime(") >= 0) {
      handleBlePacket(chunk);
    }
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
  NimBLEDevice::init("CircuitMess Orion Watch");
  NimBLEDevice::setDeviceName("CircuitMess Orion Watch");

  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  NimBLEService *pService = pServer->createService(SERVICE_UUID);
  pTxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_TX,
    NIMBLE_PROPERTY::NOTIFY
  );

  NimBLECharacteristic *pRxCharacteristic = pService->createCharacteristic(
    CHARACTERISTIC_UUID_RX,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  pRxCharacteristic->setCallbacks(new RxCallbacks());

  pService->start();

  NimBLEAdvertisementData advData;
  advData.setName("CircuitMess Orion Watch");

  NimBLEAdvertisementData scanRespData;
  scanRespData.setName("CircuitMess Orion Watch");
  scanRespData.addServiceUUID(NimBLEUUID(SERVICE_UUID));

  NimBLEAdvertising *pAdvertising = NimBLEDevice::getAdvertising();
  pAdvertising->setAdvertisementData(advData);
  pAdvertising->setScanResponseData(scanRespData);
  pAdvertising->start();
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

static void drawPage(uint32_t now) {
  time_t nowSec = time(nullptr);
  struct tm *t = localtime(&nowSec);

  if (cachedVolts < 0.0f || (now - lastVoltsMs >= 30000)) {
    float v = readBatteryVolts();
    if (fabsf(v - cachedVolts) >= 0.05f || cachedVolts < 0.0f) {
      cachedVolts = v;
      contentDirty = true;
    }
    lastVoltsMs = now;
  }

  bool bleNow = bleConnected;
  if ((int)screenIdx != cachedScreen ||
      t->tm_min != cachedMin ||
      t->tm_hour != cachedHour ||
      timeSynced != cachedSynced ||
      bleNow != cachedBle ||
      backlightOn != cachedBl ||
      lastBtnName != cachedBtn ||
      lastNotifTitle != cachedTitle ||
      lastNotifBody != cachedBody) {
    contentDirty = true;
  }

  if (!chromeDirty && !contentDirty) return;

  if (chromeDirty) {
    gfx->fillScreen(PIP_BG);
    gfx->drawRect(1, 1, 126, 126, PIP_GREEN);
    gfx->drawFastHLine(1, 18, 126, PIP_GREEN);
    gfx->drawFastHLine(1, 108, 126, PIP_DIM);

    gfx->setTextSize(1);
    gfx->setTextColor(PIP_DIM, PIP_BG);
    gfx->setCursor(6, 114);
    gfx->print("JOG:PAGE CLK:BL BK:P1");
    chromeDirty = false;
  }

  // Header (only touched when dirty)
  gfx->fillRect(5, 5, 118, 11, PIP_BG);
  gfx->setTextSize(1);
  gfx->setTextColor(PIP_AMBER, PIP_BG);
  gfx->setCursor(6, 6);
  gfx->printf("P%u %s %.2fV", (unsigned)(screenIdx + 1), bleNow ? "BLE" : "---", cachedVolts);

  // Body (only wiped on actual change)
  gfx->fillRect(5, 22, 118, 83, PIP_BG);
  if (screenIdx == 0) {
    gfx->setTextSize(3);
    gfx->setTextColor(PIP_GREEN, PIP_BG);
    gfx->setCursor(8, 34);
    gfx->printf("%02d:%02d", t->tm_hour, t->tm_min);

    gfx->setTextSize(1);
    gfx->setTextColor(PIP_DIM, PIP_BG);
    gfx->setCursor(8, 72);
    gfx->printf("%02d/%02d/%04d %s",
                t->tm_mday, t->tm_mon + 1, t->tm_year + 1900,
                timeSynced ? "SYNC" : "WAIT");
  } else if (screenIdx == 1) {
    gfx->setTextSize(1);
    gfx->setTextColor(PIP_GREEN, PIP_BG);
    gfx->setCursor(8, 30);
    gfx->printf("BLE : %s", bleNow ? "LINKED" : "PAIRING");
    gfx->setCursor(8, 46);
    gfx->printf("HEAP: %lu KB", (unsigned long)(ESP.getFreeHeap() / 1024));
    gfx->setCursor(8, 62);
    gfx->printf("BTN : %s", lastBtnName.c_str());
    gfx->setCursor(8, 78);
    gfx->printf("BL  : %s", backlightOn ? "ON" : "OFF");
  } else {
    gfx->setTextSize(1);
    gfx->setTextColor(PIP_AMBER, PIP_BG);
    gfx->setCursor(6, 28);
    gfx->print(lastNotifTitle.substring(0, 18));
    gfx->setTextColor(PIP_GREEN, PIP_BG);
    gfx->setCursor(6, 46);
    gfx->print(lastNotifBody.substring(0, 18));
    if (lastNotifBody.length() > 18) {
      gfx->setCursor(6, 60);
      gfx->print(lastNotifBody.substring(18, 36));
    }
    if (lastNotifBody.length() > 36) {
      gfx->setCursor(6, 74);
      gfx->print(lastNotifBody.substring(36, 54));
    }
  }

  cachedScreen = (int)screenIdx;
  cachedMin = t->tm_min;
  cachedHour = t->tm_hour;
  cachedSynced = timeSynced;
  cachedBle = bleNow;
  cachedBl = backlightOn;
  cachedBtn = lastBtnName;
  cachedTitle = lastNotifTitle;
  cachedBody = lastNotifBody;
  contentDirty = false;
}

void setup() {
  pinMode(BTN_PWR_OFF, OUTPUT);
  digitalWrite(BTN_PWR_OFF, LOW);

  setBacklight(false);
  Serial.begin(115200);
  analogReadResolution(12);
  analogSetPinAttenuation(BAT_ADC_PIN, ADC_11db);

  pinMode(LEVER_LEFT,  INPUT_PULLDOWN);
  pinMode(LEVER_RIGHT, INPUT_PULLDOWN);
  pinMode(LEVER_PUSH,  INPUT_PULLDOWN);
  pinMode(BTN_BACK_PIN, INPUT_PULLDOWN);

  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(120);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(240);

  bus->begin(12000000);
  gfx->begin(12000000);
  gfx->displayOn();
  gfx->invertDisplay(true);

  setupBle();
  drawPage(millis());
  setBacklight(true);
}

void loop() {
  uint32_t now = millis();

  if (!bleConnected && oldBleConnected) {
    delay(300);
    NimBLEDevice::startAdvertising();
    oldBleConnected = false;
    contentDirty = true;
  }
  if (bleConnected && !oldBleConnected) {
    oldBleConnected = true;
    contentDirty = true;
  }

  if (pollBtnEdge(btnLeft, now)) {
    lastBtnName = "LEFT/UP";
    screenIdx = (screenIdx + 2) % 3;
    chromeDirty = true;
    contentDirty = true;
  }

  if (pollBtnEdge(btnRight, now)) {
    lastBtnName = "RIGHT/DN";
    screenIdx = (screenIdx + 1) % 3;
    chromeDirty = true;
    contentDirty = true;
  }

  if (pollBtnEdge(btnPush, now)) {
    lastBtnName = "CLICK";
    setBacklight(!backlightOn);
  }

  if (pollBtnEdge(btnBack, now)) {
    lastBtnName = "BACK";
    screenIdx = 0;
    chromeDirty = true;
    contentDirty = true;
  }

  if (btnBack.stable && (now - btnBack.pressedAtMs >= 1500)) {
    setBacklight(false);
    digitalWrite(BTN_PWR_OFF, HIGH);
    delay(500);
  }

  drawPage(now);
  delay(15);
}
