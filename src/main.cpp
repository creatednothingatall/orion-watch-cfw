#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <NimBLEDevice.h>
#include <esp_system.h>
#include <sys/time.h>
#include <time.h>

// Working Orion Watch display baseline (IO25 intentionally untouched)
static constexpr int TFT_BL_PIN   = 36; // Active-low backlight
static constexpr int TFT_RST_PIN  = 17;
static constexpr int TFT_DC_PIN   = 18;
static constexpr int TFT_MOSI     = 19;
static constexpr int TFT_SCK      = 20;
static constexpr int BAT_ADC_PIN  = 12;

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

static bool probeActive = false;
static uint8_t probeIdx = 0;
static uint32_t lastProbeMs = 0;
static const char *const PROBE_REPLIES[] = {
  "hello;",
  "hello\n",
  "ok;",
  "ver:1.0.0;",
  "ver:2.0.0;",
  "fw:1.0.0;",
  "1;",
  "ready;"
};
static constexpr size_t PROBE_COUNT = sizeof(PROBE_REPLIES) / sizeof(PROBE_REPLIES[0]);

static String rxBuffer = "";
static String lastRxText = "NONE";
static String lastRxHex  = "";
static String lastTxSent = "NONE";
static uint32_t rxCount  = 0;
static String lastNotifTitle = "NO ALERTS";
static String lastNotifBody  = "";
static uint32_t notifAlertUntil = 0;

static uint8_t screenIdx = 0;
static uint32_t lastPageMs = 0;
static uint32_t lastDrawMs = 0;
static bool chromeDirty = true;

static void setBacklight(bool on) {
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, on ? LOW : HIGH);
}

static float readBatteryVolts() {
  return (analogReadMilliVolts(BAT_ADC_PIN) / 1000.0f) * 2.0f;
}

static String bytesToHex(const uint8_t *data, size_t len) {
  static const char *hex = "0123456789ABCDEF";
  String out;
  out.reserve(len * 2);
  for (size_t i = 0; i < len; i++) {
    out += hex[(data[i] >> 4) & 0x0F];
    out += hex[data[i] & 0x0F];
  }
  return out;
}

static String bytesToAsciiPreview(const uint8_t *data, size_t len) {
  String out;
  out.reserve(len);
  for (size_t i = 0; i < len && out.length() < 16; i++) {
    char c = static_cast<char>(data[i]);
    out += (c >= 32 && c <= 126) ? c : '.';
  }
  return out;
}

static void sendBleTx(const char *msg) {
  if (!bleConnected || pTxCharacteristic == nullptr) return;
  pTxCharacteristic->setValue(reinterpret_cast<const uint8_t *>(msg), strlen(msg));
  pTxCharacteristic->notify();
  lastTxSent = msg;
  Serial.printf("BLE TX: %s\n", msg);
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
  Serial.printf("BLE TIME SYNCED: %lu\n", (unsigned long)epochSec);
}

static void triggerNotification(const String &title, const String &body) {
  lastNotifTitle = title.length() ? title : "ALERT";
  lastNotifBody  = body;
  notifAlertUntil = millis() + 8000;
  screenIdx = 2;
  chromeDirty = true;
  lastPageMs = millis();
}

static void handleBlePacket(const String &raw) {
  String line = raw;
  line.trim();
  if (line.length() == 0) return;

  Serial.printf("BLE CMD: %s\n", line.c_str());

  if (line.equalsIgnoreCase("hello")) {
    probeActive = true;
    probeIdx = 0;
    lastProbeMs = millis() - 1500;
    return;
  }

  // Stop probing as soon as the app sends something other than hello;
  if (rxCount > 1) {
    probeActive = false;
  }

  int tIdx = line.indexOf("setTime(");
  if (tIdx >= 0) {
    int endIdx = line.indexOf(")", tIdx);
    if (endIdx > tIdx) {
      double epoch = line.substring(tIdx + 8, endIdx).toDouble();
      applyEpochTime((time_t)epoch);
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
  }

  if (line.indexOf("notify") >= 0 || line.indexOf("\"title\"") >= 0 || line.indexOf("\"body\"") >= 0) {
    String title = extractJsonField(line, "title");
    String body  = extractJsonField(line, "body");
    if (title.length() == 0) title = extractJsonField(line, "src");
    if (title.length() > 0 || body.length() > 0) {
      triggerNotification(title, body);
      return;
    }
  }

  if (line.startsWith("notif") || line.startsWith("alert") || line.startsWith("msg")) {
    int sep = line.indexOf(':');
    if (sep < 0) sep = line.indexOf('|');
    String rest = (sep >= 0) ? line.substring(sep + 1) : line;
    int bar = rest.indexOf('|');
    if (bar >= 0) {
      triggerNotification(rest.substring(0, bar), rest.substring(bar + 1));
    } else {
      triggerNotification("ALERT", rest);
    }
  }
}

class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *server, NimBLEConnInfo &connInfo) override {
    (void)server;
    (void)connInfo;
    bleConnected = true;
    rxCount = 0;
    rxBuffer = "";
    lastRxText = "NONE";
    lastRxHex = "";
    lastTxSent = "NONE";
    probeActive = false;
    Serial.println("BLE CONNECTED");
  }
  void onDisconnect(NimBLEServer *server, NimBLEConnInfo &connInfo, int reason) override {
    (void)server;
    (void)connInfo;
    (void)reason;
    bleConnected = false;
    probeActive = false;
    Serial.println("BLE DISCONNECTED");
  }
};

class RxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *pCharacteristic, NimBLEConnInfo &connInfo) override {
    (void)connInfo;
    NimBLEAttValue val = pCharacteristic->getValue();
    if (val.size() == 0) return;

    rxCount++;
    lastRxHex  = bytesToHex(val.data(), val.size());
    lastRxText = bytesToAsciiPreview(val.data(), val.size());
    Serial.printf("BLE HEX #%lu (%u): %s\n", (unsigned long)rxCount, (unsigned)val.size(), lastRxHex.c_str());

    String chunk(reinterpret_cast<const char *>(val.data()), val.size());
    Serial.printf("BLE CHUNK (%u): %s\n", (unsigned)chunk.length(), chunk.c_str());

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

  pServer->start();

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

static void drawPage() {
  if (chromeDirty) {
    gfx->fillScreen(PIP_BG);
    gfx->drawRect(1, 1, 126, 126, PIP_GREEN);
    gfx->drawFastHLine(1, 18, 126, PIP_GREEN);
    gfx->drawFastHLine(1, 108, 126, PIP_DIM);
    chromeDirty = false;
  }

  float vbat = readBatteryVolts();
  time_t nowSec = time(nullptr);
  struct tm *t = localtime(&nowSec);

  gfx->setTextSize(1);
  gfx->setTextColor(PIP_AMBER, PIP_BG);
  gfx->setCursor(6, 6);
  gfx->printf("P%u %s %.2fV", (unsigned)(screenIdx + 1), bleConnected ? "BLE" : "---", vbat);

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
    gfx->setCursor(8, 26);
    gfx->printf("RX# : %lu", (unsigned long)rxCount);
    gfx->setCursor(8, 40);
    gfx->printf("TX  : %s", lastTxSent.substring(0, 12).c_str());
    gfx->setCursor(8, 56);
    gfx->printf("TXT : %s", lastRxText.substring(0, 12).c_str());
    gfx->setCursor(8, 72);
    gfx->printf("HEX : %s", lastRxHex.length() ? lastRxHex.substring(0, 12).c_str() : "NONE");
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

  gfx->setTextSize(1);
  gfx->setTextColor(PIP_DIM, PIP_BG);
  gfx->setCursor(6, 114);
  gfx->print(bleConnected ? "DIONOS BLE ONLINE" : "SCAN IN CM CONNECT");
}

void setup() {
  setBacklight(false);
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

  setupBle();
  drawPage();
  setBacklight(true);
}

void loop() {
  uint32_t now = millis();

  if (bleConnected && probeActive && probeIdx < PROBE_COUNT && (now - lastProbeMs >= 1500)) {
    sendBleTx(PROBE_REPLIES[probeIdx]);
    probeIdx++;
    lastProbeMs = now;
  }

  if (!bleConnected && oldBleConnected) {
    delay(300);
    NimBLEDevice::startAdvertising();
    oldBleConnected = false;
  }
  if (bleConnected && !oldBleConnected) {
    oldBleConnected = true;
  }

  if ((int32_t)(now - notifAlertUntil) >= 0 && (now - lastPageMs >= 8000)) {
    screenIdx = (screenIdx + 1) % 3;
    chromeDirty = true;
    lastPageMs = now;
    drawPage();
  } else if (now - lastDrawMs >= 1000) {
    drawPage();
    lastDrawMs = now;
  }

  delay(25);
}
