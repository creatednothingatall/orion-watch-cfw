// DIONOS - Orion Watch CFW v3.0.4 (full build + GitHub HTTPUpdate pull OTA)
#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <NetworkClientSecure.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <Update.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <esp_pm.h>
#include <esp_sleep.h>
#include <esp_sntp.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <lwip/etharp.h>
#include <lwip/netif.h>
#include <mbedtls/md.h>
#include <qrcode.h>
#include <sys/time.h>
#include <time.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

// ---- Pins (Orion Watch schematic v1.0) ----
static constexpr int TFT_BL = 36, TFT_RST = 17, TFT_DC = 18;
static constexpr int TFT_MOSI = 19, TFT_SCK = 20;
static constexpr int BAT_ADC = 12, USB_DETECT = 13, BTN_BACK = 14;
static constexpr int I2C_SDA = 8, I2C_SCL = 9;
static constexpr int POWEROFF = 21;
static constexpr int CHRG_IN = 37;
static constexpr int VIBRO = 41;
static constexpr int LEVER_R = 38, LEVER_PUSH = 39, LEVER_L = 40;
static constexpr uint8_t RTC_ADDR = 0x51;

#define SVC_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define RX_UUID  "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define TX_UUID  "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
static const char *DEVICE_NAME = "CircuitMess Orion Watch";
static const char *UK_TZ = "GMT0BST,M3.5.0/1,M10.5.0";
// Replace <USER> and <REPO> with your public GitHub Releases firmware.bin URL
static const char *OTA_URL =
  "https://github.com/<USER>/<REPO>/releases/latest/download/firmware.bin";

// Palette (RGB565)
static constexpr uint16_t BG     = 0x0000;
static constexpr uint16_t BRIGHT = 0x07E0;
static constexpr uint16_t MID    = 0x04A0;
static constexpr uint16_t DIM    = 0x01C0;
static constexpr uint16_t PANEL  = 0x0140;
static constexpr uint16_t CARD   = 0x0220;
static constexpr uint16_t AMBER  = 0xFD20;
static constexpr uint16_t CYAN   = 0x07FF;
static constexpr uint16_t WARN   = 0xF800;
static constexpr uint16_t TRAIL1 = 0x03E0, TRAIL2 = 0x0220, TRAIL3 = 0x0120;

static Arduino_DataBus *bus = new Arduino_ESP32SPI(TFT_DC, GFX_NOT_DEFINED, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED);
static Arduino_GFX *tft = new Arduino_ST7735(bus, TFT_RST, 1, true, 128, 128, 0, 32, 0, 32);
static Arduino_Canvas *canvas = new Arduino_Canvas(128, 128, tft);
static Arduino_GFX *gfx = canvas;
static Preferences prefs;

enum Mode {
  M_WATCH, M_MENU, M_TIME, M_WIFI_PICK, M_WIFI_PASS, M_SYS,
  M_RF_MENU, M_RF_RUN, M_ALERTS, M_OPTIONS, M_CLOCKS,
  M_TIMER, M_STOPWATCH, M_ALARM, M_PHONE, M_WIFI_DETAIL, M_REPLY, M_APPS,
  M_CALC, M_SUBNET, M_HEX, M_FLASH, M_QR, M_POMO, M_AGENDA, M_BATGRAPH,
  M_CALL, M_TOTP, M_PASSGEN, M_DICE, M_METRO, M_MORSE, M_MOON, M_NAV,
  M_WIFI_SAVED, M_LEDTEST, M_UNIT, M_RESIST, M_SIMON, M_BREATH
};
static Mode mode = M_WATCH, cachedMode = (Mode)-1;
static bool uiDirty = true, screenSleeping = false, gfxReady = false;
static uint32_t lastActivity = 0, lastTick = 0, vibroOffAt = 0;

// Animation & auto-dismiss state
static uint32_t modeEnterAt = 0;
static float railY = 26.0f;
static float animPhase = 0.0f;
static int alertsPage = 0; // 0 = alerts, 1 = BLE RX Inspector
static uint32_t alertShownAt = 0;
static constexpr uint32_t ALERT_AUTO_DISMISS_MS = 8000;

static const char *MENU[] = {"CLOCKS","MUSIC","APPS","TIME SYNC","SYS INFO","RF TOOLS","ALERTS","FIND PHONE","OPTIONS"};
static const char *CLOCKS[] = {"TIMER","STOPWATCH","ALARM"};
static const char *APPS[] = {
  "CALCULATOR","SUBNET CALC","HEX CONV","FLASHLIGHT","QR WIFI","POMODORO","AGENDA","CAMERA",
  "BATTERY GRAPH","TOTP","PASS GEN","DICE","METRONOME","MORSE","MOON/SUN","NAVIGATION",
  "LED TEST","UNIT CONV","RESISTOR","SIMON","BREATHING"
};
static int appCur = 0;
static const char *RF[] = {
  "WIFI SCAN","BLE SCAN","RSSI RADAR","CHAN GRAPH","GW PORTS","TRACKERS","DEAUTH WATCH",
  "WARDRIVE","HANDSHAKE","GATT EXPLORE","ROGUE AP","ARP WATCH","BANNERS","PROBE SNIFF",
  "BEACON MSG","PING GW","DNS LOOKUP","BLE FINDER","MDNS BROWSE","IBEACON","CHAN BUSY",
  "CAPTIVE?","RF SUMMARY","LAN HOSTS","WAKE ON LAN","AP AUDIT","EVIL TWIN"
};
template <size_t N> static constexpr int countOf(const char *const (&)[N]) { return (int)N; }
static int menuCur = 0, clockCur = 0, rfCur = 0, optCur = 0, wifiCur = 0, rfListCur = 0;
static int cachedCursor = -1;

static const uint32_t AUTO_OFF[] = {0, 15000, 30000, 60000};
static const char *AUTO_OFF_L[] = {"OFF","15S","30S","60S"};
static bool vibOn = true, autoNtp = true;
static int brightIdx = 3, autoOffIdx = 2, vibStr = 1;
static const char *VIB_STR_L[] = {"LOW","MED","HIGH"};
static const char *BRIGHT_L[] = {"LOW","MED","HIGH","MAX"};
static uint32_t rfHoverSince = 0;
static int rfHoverCur = -1, rfDescScroll = -1;
static bool rfDescActive = false, rfJumpDescOnEnter = false;

static const char *RF_DESC[] = {
  "Lists nearby Wi-Fi networks, strongest first, with channel and signal. Click a network for full detail.",
  "Lists nearby Bluetooth devices, strongest first, with signal strength. Unnamed devices show their address.",
  "Radar view of nearby Bluetooth signal strength. Closer devices appear nearer the centre.",
  "Shows how many networks sit on each Wi-Fi channel. Pick a quiet channel, ideally 1, 6 or 11, for your router.",
  "Checks common ports on your own router only, to see which services it exposes on your home network.",
  "Sweeps for AirTag, Tile and SmartTag style trackers nearby. Buzzes if it finds one.",
  "Listens for deauthentication frames that kick devices off Wi-Fi. Lots of them may mean an attack on your network.",
  "Scans and logs new Wi-Fi networks to flash with time, channel and signal, building a survey as you walk.",
  "Listens for WPA handshake frames when a device joins Wi-Fi. Shows what an attacker could collect from your network.",
  "Connects to a Bluetooth device you pick and lists its services and characteristics. Click one to read its value.",
  "Looks for a second access point using your network name with a different hardware address, the evil twin trick.",
  "Joins your Wi-Fi and checks your router hardware address has not changed, which would suggest a man in the middle.",
  "Connects to open ports on your own router and shows the banner each service sends back, fingerprinting what runs there.",
  "Listens for phones asking for networks they remember. Shows the names devices nearby are shouting for.",
  "Broadcasts a message as the watch Bluetooth name. Anyone scanning nearby sees it in their device list.",
  "Times repeated connections to your router and reports fastest, average, slowest and any failures. Walk around to find dead spots.",
  "Looks up the IP address for a hostname you pick, using your Wi-Fi connection and its DNS server.",
  "Pick a Bluetooth device, then follow the signal meter and buzzes to hunt it down. Press BACK to cancel.",
  "Joins your Wi-Fi and lists services devices advertise, like printers, TVs and media players.",
  "Decodes iBeacon Bluetooth advertisements, showing the ID shops and venues broadcast.",
  "Measures how busy channels 1, 6 and 11 actually are, not just how many networks use them.",
  "Joins your Wi-Fi and checks whether a captive portal is intercepting your connection, like hotel Wi-Fi does.",
  "Summary of your last Wi-Fi and Bluetooth scans. Click to run a fresh Bluetooth scan.",
  "Sweeps your local subnet using UDP/ARP to list active LAN hosts and their MAC addresses.",
  "Pick a LAN host and send magic Wake-on-LAN packets on UDP ports 9 and 7.",
  "Audits nearby access points by encryption strength, highlighting OPEN and WEP networks first.",
  "Flags duplicate SSIDs with differing BSSIDs or security profiles, especially on your saved networks."
};

static String savedSsid, savedPass, selectedSsid, enteredPass, rfStatus = "READY";
static String wifiSsids[8], wifiPasses[8];
static int wifiCount = 0, wifiSavedCur = 0;
static const char PASS_CHARS[] =
  "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!@#$%^&*()-_=+.,?/:; ";
static constexpr int PASS_N = (int)sizeof(PASS_CHARS) - 1;
static constexpr int PASS_DEL = PASS_N, PASS_OK = PASS_N + 1, PASS_TOTAL = PASS_N + 2;
static int passCur = 0;

static int timerSetMin = 5;
static bool timerRun = false, swRun = false, alarmOn = false;
static uint32_t timerRemain = 300000, timerLast = 0, swElapsed = 0, swLap = 0, swLast = 0;
static int alarmH = 7, alarmM = 0, alarmFiredDay = -1;
static bool ringing = false, ringingDrawn = false;
static uint32_t ledNotifyUntil = 0;
static String ringingLabel;
static uint32_t ringEndAt = 0, nextRingAt = 0;

struct Scan { String label, full; int rssi = 0, channel = 0; String bssid; int enc = 0; };
static std::vector<Scan> scans;
static int lastWifi = 0, lastBle = 0, chanCount[14] = {0};
static String gatewayStr;
static float radarAngle = 0;
static uint32_t lastRadar = 0;

struct Alert { String title, body; };
static Alert alerts[3] = {{"NO ALERTS","Waiting for BLE"}, {}, {}};
static NimBLECharacteristic *txChar = nullptr;
static volatile bool bleConn = false;
static bool bleInit = false, timeSynced = false, rtcOk = false;
static String rxBuf, lastRx = "<none>", rxHist[3];
static int rxPackets = 0, lastScroll = -1, rxBytes = 0, rxChunks = 0;
static uint32_t alertAt = 0;

// Calibrated from 840 mV resting / 983 mV charging readings + median/wake filter
static float battCal = 4.95f;
static constexpr float USB_ADC_OFFSET_MV = 143.0f;
static float smoothVolts = -1.0f;
static float smoothMv = 840.0f;
static int displayedPct = -1;
static uint32_t lastWakeAt = 0;

static String wxCond = "", wxLoc = "", musTrack = "", musArtist = "";
static int wxTempC = 999, wxHum = -1, wxRain = -1;
static uint32_t wxAt = 0;
static bool musPlaying = false, beaconOn = false, alertReply = false, finderStage = false, gattStage = false;
static volatile int deauthCount = 0, eapolCount = 0, probeFound = 0, chanFrames = 0;
static int wardriveTotal = 0, replyCur = 0, calcCur = 0, subnetStep = 0;
static char probeNames[8][33];
static long alertId = 0, hexVal = 255;
static const char *REPLIES[] = {"OK","YES","NO","ON MY WAY","CALL YOU LATER","DISMISS"};
static String calcExpr = "", calcResult = "";
static const char CALC_KEYS[] = "789/456*123-0.<+C%=";
static int subnetOct[4] = {192,168,1,1}, subnetCidr = 24;
static bool pomoRun = false, pomoBreak = false, metroRun = false, morseQuiz = false;
static uint32_t pomoRemain = 25 * 60000UL, pomoLast = 0, metroNext = 0, breathStart = 0, simonNextAt = 0;
static String agendaTitle = "", agendaWhen = "", callName = "", navInstr = "", navDist = "", navEta = "", genPass = "", gattAddr = "";
static uint8_t batHist[48] = {0};
static int batHistN = 0;
static uint32_t batHistAt = 0;
static String totpSecret = "JBSWY3DPEHPK3PXP";
static int diceVal = 6, coinVal = 0, metroBpm = 90, unitIdx = 0, unitVal = 10;
static int resistBand[4] = {1, 0, 2, 0}, resistSel = 0;
static uint8_t simonSeq[32];
static int simonLen = 0, simonPos = 0, simonPhase = 0, simonShow = 0, simonLit = -1;
static int morseLetter = 0, morseGuess = 0;

static const char *encName(int e);
static void flushGfx();
static void radioOff();
static bool joinWifi();
static void pulseVibro(uint16_t ms);
static void vibroStop();
static void centre(int y, uint8_t size, uint16_t col, const String &txt);
static void frame(const char *title);

// ---------- small helpers ----------
static int wrap(int v, int n) { return (v % n + n) % n; }
static uint8_t bin2bcd(int v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }
static int bcd2bin(uint8_t v) { return ((v >> 4) * 10) + (v & 0x0F); }
static void applyTz() { setenv("TZ", UK_TZ, 1); tzset(); }

static float readMedianBattVolts() {
  uint16_t s[15];
  for (int i = 0; i < 15; i++) {
    s[i] = analogReadMilliVolts(BAT_ADC);
    delayMicroseconds(200);
  }
  std::sort(s, s + 15);
  uint32_t sum = 0;
  for (int i = 5; i < 10; i++) sum += s[i];
  float mv = sum / 5.0f;

  smoothMv = (smoothMv <= 0.0f) ? mv : (smoothMv * 0.90f + mv * 0.10f);
  if (digitalRead(CHRG_IN) == LOW && digitalRead(USB_DETECT) == HIGH) {
    mv = max(0.0f, mv - USB_ADC_OFFSET_MV);
  }
  return (mv / 1000.0f) * battCal;
}
static float battVolts() {
  static uint32_t lastSample = 0;
  uint32_t now = millis();
  if (lastWakeAt && (uint32_t)(now - lastWakeAt) < 1500 && smoothVolts > 0.0f) {
    return smoothVolts;
  }
  if (smoothVolts < 0.0f) {
    smoothVolts = readMedianBattVolts();
    lastSample = now;
    return smoothVolts;
  }
  if ((uint32_t)(now - lastSample) >= 2000) {
    lastSample = now;
    float v = readMedianBattVolts();
    smoothVolts = smoothVolts * 0.90f + v * 0.10f;
  }
  return smoothVolts;
}
static int battPct(float v) {
  static const struct { float v; int p; } C[] = {
    {3.30f,0},{3.50f,10},{3.60f,20},{3.70f,35},{3.80f,50},
    {3.90f,65},{4.00f,80},{4.08f,90},{4.16f,100}
  };
  int raw = 100;
  if (v <= C[0].v) raw = 0;
  else {
    for (int i = 1; i < 9; i++) if (v <= C[i].v) {
      float f = (v - C[i-1].v) / (C[i].v - C[i-1].v);
      raw = (int)(C[i-1].p + f * (C[i].p - C[i-1].p) + 0.5f);
      break;
    }
  }
  if (displayedPct < 0 || abs(raw - displayedPct) >= 3 || raw == 0 || raw == 100) displayedPct = raw;
  return displayedPct;
}

static const int VIB_DUTY[] = {110, 185, 255};
static void vibroWrite(bool on) { ledcWrite(VIBRO, on ? VIB_DUTY[vibStr] : 0); }
static void pulseVibro(uint16_t ms = 35) {
  if (!vibOn || !ms) return;
  if (ms <= 90) {
    vibroWrite(true); delay(ms); vibroWrite(false); vibroOffAt = 0;
  } else {
    vibroWrite(true); vibroOffAt = millis() + ms;
  }
}
static void vibroStop() { vibroWrite(false); vibroOffAt = 0; }
static void setLeds(int level) {
  digitalWrite(6, level >= 1 ? HIGH : LOW);
  digitalWrite(34, level >= 2 ? LOW : HIGH);
  digitalWrite(1, level >= 3 ? LOW : HIGH);
  digitalWrite(4, level >= 4 ? LOW : HIGH);
}
static void setRgb(bool r, bool g, bool b) {
  digitalWrite(1, r ? LOW : HIGH);
  digitalWrite(34, g ? LOW : HIGH);
  digitalWrite(4, b ? LOW : HIGH);
}
static void ledsInit() {
  pinMode(6, OUTPUT); digitalWrite(6, LOW);
  pinMode(34, OUTPUT); digitalWrite(34, HIGH);
  pinMode(1, OUTPUT); digitalWrite(1, HIGH);
  pinMode(4, OUTPUT); digitalWrite(4, HIGH);
}
static void allLedsOff() {
  digitalWrite(6, LOW);
  digitalWrite(34, HIGH); digitalWrite(1, HIGH); digitalWrite(4, HIGH);
  pinMode(33, INPUT); pinMode(45, INPUT);
}
static const int BL_DUTY[] = {205, 150, 80, 0};
static void backlight(bool on) {
  if (on) {
    if (gfxReady) { bus->beginWrite(); bus->writeCommand(0x11); bus->endWrite(); delay(5); tft->displayOn(); }
    ledcAttach(TFT_BL, 5000, 8);
    ledcWrite(TFT_BL, BL_DUTY[brightIdx]);
  } else {
    ledcDetach(TFT_BL);
    pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, HIGH);
    if (gfxReady) { tft->displayOff(); bus->beginWrite(); bus->writeCommand(0x10); bus->endWrite(); }
  }
  screenSleeping = !on;
}
static bool advStoppedForSleep = false, pmOk = false;
static uint32_t sleepSlices = 0;
static bool wakeTouch(uint32_t now) {
  lastActivity = now;
  if (!screenSleeping) return false;
  backlight(true);
  lastWakeAt = now;
  uiDirty = true;
  if (advStoppedForSleep && bleInit && !bleConn) {
    NimBLEDevice::getAdvertising()->start();
    advStoppedForSleep = false;
  }
  return true;
}

static uint32_t fbHash = 0;
static uint32_t canvasHash() {
  uint16_t *fb = canvas->getFramebuffer();
  if (!fb) return 0;
  uint32_t h = 2166136261UL;
  for (int i = 0; i < 128 * 128; i += 2) { h ^= fb[i]; h *= 16777619UL; }
  return h;
}
static void flushGfx() { if (gfxReady) { canvas->flush(); fbHash = canvasHash(); } }
static void flushIfDirty() { if (gfxReady && canvasHash() != fbHash) flushGfx(); }

// ---------- GitHub HTTPUpdate pull OTA ----------
static void runGitHubOta() {
  vibroStop();
  if (strstr(OTA_URL, "<USER>") || strstr(OTA_URL, "<REPO>")) {
    rfStatus = "SET OTA_URL FIRST";
    frame("GITHUB OTA"); centre(52, 1, WARN, "SET OTA_URL"); centre(68, 1, MID, "IN main.cpp"); flushGfx();
    delay(1500); uiDirty = true; return;
  }
  frame("GITHUB OTA"); centre(42, 1, AMBER, "CONNECTING..."); centre(62, 1, MID, "KEEP POWER ON"); flushGfx();
  if (!joinWifi()) { rfStatus = "OTA WIFI FAIL"; uiDirty = true; return; }

  NetworkClientSecure client;
  client.setInsecure();
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  httpUpdate.rebootOnUpdate(true);

  int lastPct = -1;
  httpUpdate.onProgress([&](int cur, int total) {
    int pct = total > 0 ? (cur * 100) / total : 0;
    if (pct == lastPct) return;
    lastPct = pct;
    frame("GITHUB OTA");
    char b[24]; snprintf(b, sizeof(b), "DOWNLOAD %d%%", pct);
    centre(44, 2, CYAN, b);
    gfx->drawRect(14, 74, 100, 12, MID);
    gfx->fillRect(15, 75, constrain(pct, 0, 98), 10, BRIGHT);
    flushGfx();
  });

  frame("GITHUB OTA"); centre(52, 1, CYAN, "FETCHING .BIN..."); flushGfx();
  t_httpUpdate_return ret = httpUpdate.update(client, OTA_URL);
  radioOff();

  frame("GITHUB OTA");
  if (ret == HTTP_UPDATE_FAILED) {
    rfStatus = "OTA ERR " + String(httpUpdate.getLastError());
    centre(48, 1, WARN, "UPDATE FAILED");
    centre(66, 1, MID, httpUpdate.getLastErrorString().substring(0, 20));
    pulseVibro(150);
  } else if (ret == HTTP_UPDATE_NO_UPDATES) {
    rfStatus = "NO OTA UPDATE";
    centre(56, 1, AMBER, "NO UPDATE");
  } else {
    rfStatus = "OTA OK";
    centre(56, 1, BRIGHT, "REBOOTING...");
  }
  flushGfx(); delay(1500); uiDirty = true;
}

// ---------- futuristic drawing primitives ----------
static void centre(int y, uint8_t size, uint16_t col, const String &txt) {
  gfx->setTextSize(size); gfx->setTextColor(col, BG);
  int16_t x1, y1; uint16_t w, h;
  gfx->getTextBounds(txt.c_str(), 0, y, &x1, &y1, &w, &h);
  gfx->setCursor(max(4, (128 - (int)w) / 2), y);
  gfx->print(txt);
}
static void drawHeaderSweep(uint32_t now) {
  uint32_t dt = now - modeEnterAt;
  if (dt < 420) {
    int sx = 5 + (int)((dt * 116) / 420);
    gfx->drawFastVLine(sx, 4, 14, AMBER);
    if (sx + 1 < 123) gfx->drawFastVLine(sx + 1, 4, 14, CYAN);
  }
}
static void frame(const char *title) {
  gfx->fillScreen(BG);
  gfx->drawRoundRect(1, 1, 126, 126, 4, MID);
  gfx->drawFastHLine(10, 1, 22, BRIGHT);
  gfx->drawFastHLine(96, 1, 22, BRIGHT);
  gfx->drawFastHLine(10, 126, 22, BRIGHT);
  gfx->drawFastHLine(96, 126, 22, BRIGHT);
  gfx->fillRect(4, 4, 120, 14, PANEL);
  gfx->fillRect(4, 4, 3, 14, AMBER);
  gfx->fillRect(121, 4, 3, 14, BRIGHT);
  gfx->drawFastHLine(4, 18, 120, BRIGHT);
  centre(7, 1, AMBER, title);
  for (int y = 26; y < 114; y += 8) gfx->drawFastHLine(6, y, 116, 0x0080);
}
static void drawDeckFooter(int idx, int total) {
  gfx->fillRect(4, 114, 120, 10, PANEL);
  gfx->drawFastHLine(4, 114, 120, DIM);
  char b[16];
  snprintf(b, sizeof(b), "%02d/%02d", idx + 1, total);
  gfx->setTextSize(1); gfx->setTextColor(AMBER, PANEL);
  gfx->setCursor(8, 116); gfx->print(b);
  gfx->fillCircle(56, 119, 2, bleConn ? CYAN : DIM);
  int pct = battPct(battVolts());
  snprintf(b, sizeof(b), "%d%%", pct);
  gfx->setTextColor(pct <= 15 ? WARN : BRIGHT, PANEL);
  gfx->setCursor(98, 116); gfx->print(b);
}
static void drawScrollBar(int x, int y, int h, int pos, int total, int vis) {
  if (total <= vis) return;
  gfx->fillRect(x, y, 2, h, DIM);
  int bh = max(8, h * vis / total);
  int maxPos = max(1, total - vis);
  int by = y + (h - bh) * constrain(pos, 0, maxPos) / maxPos;
  gfx->fillRect(x, by, 2, bh, AMBER);
}
static void drawMenuIcon(int kind, int x, int y, uint16_t col) {
  switch (kind) {
    case 0: gfx->drawCircle(x + 3, y + 3, 3, col); gfx->drawPixel(x + 3, y + 1, col); gfx->drawPixel(x + 4, y + 3, col); break;
    case 1: gfx->fillCircle(x + 2, y + 5, 1, col); gfx->drawFastVLine(x + 3, y + 1, 5, col); gfx->drawFastHLine(x + 3, y + 1, 3, col); break;
    case 2: gfx->drawRect(x, y, 3, 3, col); gfx->drawRect(x + 4, y, 3, 3, col); gfx->drawRect(x, y + 4, 3, 3, col); gfx->drawRect(x + 4, y + 4, 3, 3, col); break;
    case 3: gfx->drawCircle(x + 3, y + 3, 3, col); gfx->drawFastHLine(x + 1, y + 3, 5, col); break;
    case 4: gfx->drawRect(x, y + 1, 7, 5, col); gfx->drawFastHLine(x + 2, y + 3, 3, col); break;
    case 5: gfx->drawLine(x, y + 6, x + 3, y + 1, col); gfx->drawLine(x + 3, y + 1, x + 6, y + 6, col); gfx->drawPixel(x + 3, y + 4, col); break;
    case 6: gfx->drawRect(x, y + 1, 7, 5, col); gfx->drawLine(x, y + 1, x + 3, y + 4, col); gfx->drawLine(x + 6, y + 1, x + 3, y + 4, col); break;
    case 7: gfx->drawRect(x + 1, y, 5, 7, col); gfx->drawPixel(x + 3, y + 5, col); break;
    default: gfx->drawCircle(x + 3, y + 3, 2, col); gfx->drawPixel(x + 3, y, col); gfx->drawPixel(x + 3, y + 6, col); gfx->drawPixel(x, y + 3, col); gfx->drawPixel(x + 6, y + 3, col); break;
  }
}
static void drawSciFiDeck(const char *title, const char *const *items, int n, int cursor, int vis, bool withIcons, uint32_t now) {
  int start = constrain(cursor - vis / 2, 0, max(0, n - vis));
  int cardH = (vis <= 3) ? 22 : 12;
  int step  = (vis <= 3) ? 26 : 13;
  int y0    = (vis <= 3) ? 28 : 22;

  float targetY = y0 + (cursor - start) * step;
  if (cachedMode != mode) { railY = targetY; modeEnterAt = now; }
  else railY += (targetY - railY) * 0.52f;
  if (fabsf(targetY - railY) < 0.6f) railY = targetY;

  frame(title);
  drawHeaderSweep(now);

  int ry = (int)roundf(railY);
  gfx->fillRect(7, ry, 111, cardH, CARD);
  gfx->drawFastHLine(7, ry, 108, AMBER);
  gfx->drawFastHLine(7, ry + cardH - 1, 111, MID);
  gfx->fillRect(7, ry, 3, cardH, AMBER);
  gfx->drawLine(114, ry, 118, ry + 4, CYAN);
  gfx->drawFastVLine(118, ry + 4, max(1, cardH - 4), MID);

  for (int i = 0; i < vis && start + i < n; i++) {
    int idx = start + i;
    bool sel = idx == cursor;
    int y = y0 + i * step;
    uint16_t fg = sel ? AMBER : BRIGHT;
    uint16_t bg = sel ? CARD : BG;
    int textY = y + max(1, (cardH - 8) / 2);

    if (!sel && vis > 3) gfx->drawFastHLine(12, y + cardH - 1, 100, 0x0100);

    char nb[4];
    snprintf(nb, sizeof(nb), "%02d", idx + 1);
    gfx->setTextSize(1);
    gfx->setTextColor(sel ? CYAN : DIM, bg);
    gfx->setCursor(13, textY); gfx->print(nb);

    int tx = 29;
    if (withIcons) {
      drawMenuIcon(idx, 28, textY, sel ? CYAN : MID);
      tx = 39;
    }
    gfx->setTextColor(fg, bg);
    gfx->setCursor(tx, textY);
    gfx->print(String(items[idx]).substring(0, withIcons ? 12 : 14));
  }

  drawScrollBar(122, y0, vis * step - 2, start, n, vis);
  drawDeckFooter(cursor, n);
  cachedCursor = cursor; cachedMode = mode; uiDirty = false;
}

static void rainHud(int y, float v, uint32_t now) {
  gfx->fillRect(8, y - 4, 112, 26, BG);
  bool stale = wxAt && now - wxAt > 35UL * 60000UL;
  String c = wxCond; c.toLowerCase();
  bool has = wxTempC != 999;
  uint16_t main = !has ? DIM : stale ? MID : BRIGHT;
  int dropOff = (now / 140) % 6;
  auto cloud = [&](uint16_t col) {
    gfx->fillCircle(30, y + 6, 7, col); gfx->fillCircle(40, y + 3, 9, col);
    gfx->fillCircle(50, y + 6, 7, col); gfx->fillRect(23, y + 6, 34, 7, col);
  };
  if (has && (c.indexOf("clear") >= 0 || c.indexOf("sun") >= 0)) {
    gfx->fillCircle(40, y + 9, 7, AMBER);
    for (int i = 0; i < 8; i++) {
      float a = i * 0.785f + animPhase * 0.25f;
      gfx->drawLine(40 + cosf(a) * 10, y + 9 + sinf(a) * 10, 40 + cosf(a) * 14, y + 9 + sinf(a) * 14, AMBER);
    }
  } else if (has && (c.indexOf("thunder") >= 0 || c.indexOf("storm") >= 0)) {
    cloud(MID); gfx->fillTriangle(42, y + 12, 34, y + 20, 40, y + 20, AMBER); gfx->fillTriangle(40, y + 18, 36, y + 24, 46, y + 16, AMBER);
  } else if (has && c.indexOf("snow") >= 0) {
    cloud(MID);
    for (int i = 0; i < 4; i++) { int x = 27 + i * 9 + ((dropOff + i) % 2), sy = y + 15 + ((dropOff + i * 2) % 6); gfx->drawPixel(x, sy, BRIGHT); gfx->drawPixel(x + 1, sy, MID); }
  } else if (has && (c.indexOf("fog") >= 0 || c.indexOf("mist") >= 0 || c.indexOf("haze") >= 0)) {
    for (int i = 0; i < 3; i++) gfx->drawFastHLine(24 + ((dropOff + i) % 3), y + 4 + i * 6, 32, MID);
  } else {
    cloud(main);
    if (has && (c.indexOf("rain") >= 0 || c.indexOf("drizzle") >= 0 || c.indexOf("shower") >= 0))
      for (int i = 0; i < 4; i++) { int ry = y + 14 + ((dropOff + i * 2) % 6); gfx->drawLine(27 + i * 9, ry, 25 + i * 9, ry + 4, BRIGHT); }
  }
  char b[24];
  if (has) snprintf(b, sizeof(b), "%dC%s", wxTempC, stale ? "?" : "");
  else snprintf(b, sizeof(b), "--C");
  gfx->setTextSize(2); gfx->setTextColor(AMBER, BG); gfx->setCursor(66, y); gfx->print(b);
  (void)v;
  gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(66, y + 17); gfx->print(wxLoc.substring(0, 9));
}

// ---------- vector laser boot intro (~5s, clean S margin) ----------
static void playBootIntro() {
  backlight(true);
  struct Seg { uint8_t x0, y0, x1, y1; };
  static const Seg STROKES[] = {
    {14,51, 14,73}, {14,51, 22,51}, {22,51, 26,56}, {26,56, 26,68}, {26,68, 22,73}, {22,73, 14,73},
    {33,51, 39,51}, {36,51, 36,73}, {33,73, 39,73},
    {49,51, 55,51}, {55,51, 58,55}, {58,55, 58,69}, {58,69, 55,73}, {55,73, 49,73}, {49,73, 46,69}, {46,69, 46,55}, {46,55, 49,51},
    {65,73, 65,51}, {65,51, 77,73}, {77,73, 77,51},
    {87,51, 93,51}, {93,51, 96,55}, {96,55, 96,69}, {96,69, 93,73}, {93,73, 87,73}, {87,73, 84,69}, {84,69, 84,55}, {84,55, 87,51},
    {114,55,111,51}, {111,51,106,51}, {106,51,103,55}, {103,55,103,59}, {103,59,113,63}, {113,63,114,69}, {114,69,111,73}, {111,73,106,73}, {106,73,103,69}
  };
  static const int NUM_SEGS = sizeof(STROKES) / sizeof(STROKES[0]);
  const uint32_t traceMs = 3600, holdMs = 1400, totalMs = traceMs + holdMs;
  const int emitterX = 64, emitterY = 122;
  uint32_t t0 = millis(); bool buzzed = false;

  while (millis() - t0 < totalMs) {
    uint32_t el = millis() - t0;
    gfx->fillScreen(BG);
    for (int y = 20; y < 110; y += 16) gfx->drawFastHLine(6, y, 116, 0x0080);

    if (el < traceMs) {
      float f = (float)el / (float)traceMs * NUM_SEGS;
      int done = (int)f; float frac = f - done;
      for (int i = 0; i < done && i < NUM_SEGS; i++) {
        gfx->drawLine(STROKES[i].x0, STROKES[i].y0, STROKES[i].x1, STROKES[i].y1, MID);
        gfx->drawLine(STROKES[i].x0, STROKES[i].y0 - 1, STROKES[i].x1, STROKES[i].y1 - 1, BRIGHT);
      }
      if (done < NUM_SEGS) {
        const Seg &s = STROKES[done];
        int tx = s.x0 + (int)((s.x1 - s.x0) * frac);
        int ty = s.y0 + (int)((s.y1 - s.y0) * frac);
        gfx->drawLine(s.x0, s.y0, tx, ty, BRIGHT);
        gfx->drawLine(emitterX - 1, emitterY, tx, ty, WARN);
        gfx->drawLine(emitterX, emitterY, tx, ty, AMBER);
        gfx->drawLine(emitterX + 1, emitterY, tx, ty, WARN);
        gfx->fillCircle(tx, ty, 3, AMBER);
        gfx->drawPixel(tx, ty, 0xFFFF);
        gfx->drawPixel(tx + ((el * 7) % 7) - 3, ty + ((el * 5) % 5) - 2, AMBER);
        gfx->drawPixel(tx + ((el * 3) % 9) - 4, ty - ((el * 4) % 6), 0xFFFF);
      }
    } else {
      uint32_t he = el - traceMs;
      uint16_t mainCol = (he < 220) ? 0xFFFF : (he < 550 ? AMBER : BRIGHT);
      for (int i = 0; i < NUM_SEGS; i++) {
        gfx->drawLine(STROKES[i].x0, STROKES[i].y0 + 1, STROKES[i].x1, STROKES[i].y1 + 1, DIM);
        gfx->drawLine(STROKES[i].x0, STROKES[i].y0, STROKES[i].x1, STROKES[i].y1, mainCol);
      }
      if (he > 250) {
        gfx->drawFastHLine(16, 84, 96, MID);
        centre(92, 1, AMBER, "ORION WATCH v3.0.4");
      }
      if (!buzzed) { pulseVibro(45); buzzed = true; }
    }
    flushGfx(); delay(35);
  }
}

// ---------- RTC / time ----------
static int daysFromCivil(int y, int m, int d) {
  y -= m <= 2;
  int era = (y >= 0 ? y : y - 399) / 400;
  unsigned yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  return era * 146097 + (int)(yoe * 365 + yoe / 4 - yoe / 100 + doy) - 719468;
}
static bool writeRtc(time_t epoch) {
  struct tm t; gmtime_r(&epoch, &t);
  Wire.beginTransmission(RTC_ADDR); Wire.write(0x02);
  Wire.write(bin2bcd(t.tm_sec) & 0x7F); Wire.write(bin2bcd(t.tm_min) & 0x7F);
  Wire.write(bin2bcd(t.tm_hour) & 0x3F); Wire.write(bin2bcd(t.tm_mday) & 0x3F);
  Wire.write(t.tm_wday & 0x07); Wire.write(bin2bcd(t.tm_mon + 1) & 0x1F);
  Wire.write(bin2bcd((t.tm_year + 1900) % 100));
  rtcOk = Wire.endTransmission() == 0;
  return rtcOk;
}
static bool readRtc() {
  Wire.beginTransmission(RTC_ADDR); Wire.write(0x02);
  if (Wire.endTransmission(false) || Wire.requestFrom(RTC_ADDR, (uint8_t)7) != 7) return false;
  uint8_t sec = Wire.read();
  if (sec & 0x80) return false;
  int s = bcd2bin(sec & 0x7F), mi = bcd2bin(Wire.read() & 0x7F), h = bcd2bin(Wire.read() & 0x3F);
  int d = bcd2bin(Wire.read() & 0x3F); Wire.read();
  int mo = bcd2bin(Wire.read() & 0x1F), y = bcd2bin(Wire.read()) + 2000;
  time_t e = (time_t)daysFromCivil(y, mo, d) * 86400 + h * 3600 + mi * 60 + s;
  if (e < 1700000000) return false;
  timeval tv{e, 0}; settimeofday(&tv, nullptr); applyTz();
  timeSynced = rtcOk = true;
  return true;
}
static void applyEpoch(time_t e) {
  if (e < 1700000000) return;
  timeval tv{e, 0}; settimeofday(&tv, nullptr); applyTz();
  rfStatus = writeRtc(e) ? "RTC+BLE SYNCED" : "BLE SYNC (NO RTC)";
  timeSynced = true; uiDirty = true;
}

// ---------- prefs ----------
static void savePrefs() {
  prefs.begin("dionos", false);
  prefs.putBool("vib", vibOn); prefs.putInt("bri", brightIdx);
  prefs.putInt("aoff", autoOffIdx); prefs.putString("ssid", savedSsid);
  prefs.putString("pass", savedPass); prefs.putBool("antp", autoNtp);
  prefs.putInt("wcnt", wifiCount);
  for (int i = 0; i < 8; i++) {
    char k[5];
    snprintf(k, 5, "ws%d", i); prefs.putString(k, wifiSsids[i]);
    snprintf(k, 5, "wp%d", i); prefs.putString(k, wifiPasses[i]);
  }
  prefs.putBool("alm_en", alarmOn); prefs.putInt("alm_h", alarmH);
  prefs.putInt("alm_m", alarmM); prefs.putInt("tmr_m", timerSetMin);
  prefs.putFloat("bcal", battCal); prefs.putInt("vstr", vibStr);
  prefs.end();
}
static void loadPrefs() {
  prefs.begin("dionos", true);
  vibOn = prefs.getBool("vib", true); brightIdx = prefs.getInt("bri", 3);
  autoOffIdx = prefs.getInt("aoff", 2); savedSsid = prefs.getString("ssid", "");
  savedPass = prefs.getString("pass", ""); autoNtp = prefs.getBool("antp", true);
  wifiCount = constrain(prefs.getInt("wcnt", 0), 0, 8);
  for (int i = 0; i < 8; i++) {
    char k[5];
    snprintf(k, 5, "ws%d", i); wifiSsids[i] = prefs.getString(k, "");
    snprintf(k, 5, "wp%d", i); wifiPasses[i] = prefs.getString(k, "");
  }
  alarmOn = prefs.getBool("alm_en", false); alarmH = prefs.getInt("alm_h", 7);
  alarmM = prefs.getInt("alm_m", 0); timerSetMin = prefs.getInt("tmr_m", 5);
  battCal = prefs.getFloat("bcal", 4.95f); vibStr = prefs.getInt("vstr", 1);
  prefs.end();
  brightIdx = constrain(brightIdx, 0, 3); vibStr = constrain(vibStr, 0, 2); autoOffIdx = constrain(autoOffIdx, 0, 3);
  alarmH = constrain(alarmH, 0, 23); alarmM = constrain(alarmM, 0, 59);
  timerSetMin = constrain(timerSetMin, 1, 180);
  timerRemain = (uint32_t)timerSetMin * 60000UL;
  if (battCal < 3.5f || battCal > 5.5f) battCal = 4.95f;
  if (!wifiCount && savedSsid.length()) { wifiSsids[0] = savedSsid; wifiPasses[0] = savedPass; wifiCount = 1; }
  if (wifiCount) { savedSsid = wifiSsids[0]; savedPass = wifiPasses[0]; }
}
static void rememberWifi(const String &ssid, const String &pass) {
  int at = -1;
  for (int i = 0; i < wifiCount; i++) if (wifiSsids[i] == ssid) at = i;
  if (at < 0) { at = min(wifiCount, 7); if (wifiCount < 8) wifiCount++; }
  for (int i = at; i > 0; i--) { wifiSsids[i] = wifiSsids[i-1]; wifiPasses[i] = wifiPasses[i-1]; }
  wifiSsids[0] = ssid; wifiPasses[0] = pass;
  savedSsid = ssid; savedPass = pass; savePrefs();
}

// ---------- radio helpers ----------
static void radioOff() {
  WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
  if (bleInit) NimBLEDevice::getAdvertising()->start();
}
static bool joinWifi() {
  vibroStop();
  if (!wifiCount) { rfStatus = "NO WIFI SAVED"; return false; }
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA);
  for (int n = 0; n < wifiCount; n++) {
    rfStatus = "JOIN " + wifiSsids[n].substring(0, 12);
    WiFi.disconnect(true); delay(100);
    WiFi.begin(wifiSsids[n].c_str(), wifiPasses[n].c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 7000) delay(250);
    if (WiFi.status() == WL_CONNECTED) {
      if (n) rememberWifi(wifiSsids[n], wifiPasses[n]);
      return true;
    }
  }
  rfStatus = "WIFI CONN FAIL"; radioOff(); return false;
}
static String wmoToCond(int code) {
  if (code == 0) return "Clear";
  if (code <= 3) return "Cloudy";
  if (code == 45 || code == 48) return "Fog";
  if (code >= 51 && code <= 67) return "Rain";
  if (code >= 71 && code <= 77) return "Snow";
  if (code >= 80 && code <= 82) return "Showers";
  if (code >= 95) return "Storm";
  return "Cloudy";
}
static void fetchWeatherWifi() {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  http.setTimeout(4500);
  const char *url =
    "http://api.open-meteo.com/v1/forecast?latitude=53.70&longitude=-2.33"
    "&current=temperature_2m,relative_humidity_2m,weather_code";
  if (!http.begin(url)) return;
  int code = http.GET();
  if (code == 200) {
    String body = http.getString();
    int ci = body.indexOf("\"current\"");
    if (ci >= 0) {
      String cur = body.substring(ci);
      auto parseNum = [&](const char *key, float &out) -> bool {
        int k = cur.indexOf(key); if (k < 0) return false;
        int colon = cur.indexOf(':', k); if (colon < 0) return false;
        String sub = cur.substring(colon + 1); sub.trim();
        if (sub.startsWith("null")) return false;
        out = sub.toFloat(); return true;
      };
      float tv = 0, hv = 0, wv = 0;
      if (parseNum("\"temperature_2m\"", tv)) {
        wxTempC = (int)lroundf(tv);
        if (parseNum("\"relative_humidity_2m\"", hv)) wxHum = (int)lroundf(hv);
        if (parseNum("\"weather_code\"", wv)) wxCond = wmoToCond((int)lroundf(wv));
        wxLoc = "HASLGDN";
        wxAt = millis();
        rfStatus = String("WX ") + wxTempC + "C OK";
        uiDirty = true;
      }
    }
  } else {
    rfStatus = String("WX HTTP ") + code;
  }
  http.end();
}
static void sortScans() {
  std::sort(scans.begin(), scans.end(), [](const Scan &a, const Scan &b) { return a.rssi > b.rssi; });
  if (!scans.empty()) setLeds(constrain((scans[0].rssi + 90) / 12, 0, 4));
}
static void runWifiScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfStatus = "SCANNING 2.4G...";
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true); lastWifi = max(n, 0);
  for (int i = 0; i < n; i++) {
    String ssid = WiFi.SSID(i); if (!ssid.length()) continue;
    auto it = std::find_if(scans.begin(), scans.end(), [&](const Scan &s) { return s.full == ssid; });
    Scan e{ssid.substring(0, 12), ssid, WiFi.RSSI(i), WiFi.channel(i), WiFi.BSSIDstr(i), (int)WiFi.encryptionType(i)};
    if (it == scans.end()) scans.push_back(e); else if (e.rssi > it->rssi) *it = e;
  }
  WiFi.scanDelete(); radioOff(); sortScans();
  if ((int)scans.size() > 12) scans.resize(12);
  rfStatus = String("FOUND: ") + (int)scans.size() + " APS";
  pulseVibro(45); uiDirty = true;
}
static void runBleScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfStatus = "BLE SWEEP...";
  if (!bleInit) return;
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(true);
  NimBLEScanResults r = scan->getResults(2500, false); lastBle = r.getCount();
  for (int i = 0; i < lastBle; i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i);
    String name = d->getName().c_str(); if (!name.length()) name = d->getAddress().toString().c_str();
    scans.push_back({name.substring(0, 12), name, d->getRSSI(), 0, d->getAddress().toString().c_str(), 0});
  }
  scan->clearResults(); sortScans();
  if ((int)scans.size() > 12) scans.resize(12);
  rfStatus = String("BLE: ") + lastBle + " DEVS";
  pulseVibro(45); uiDirty = true;
}
static void runChannelScan() {
  vibroStop(); scans.clear(); memset(chanCount, 0, sizeof(chanCount)); rfStatus = "CHAN SWEEP...";
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true); lastWifi = max(n, 0);
  for (int i = 0; i < n; i++) { int ch = WiFi.channel(i); if (ch >= 1 && ch <= 13) chanCount[ch]++; }
  WiFi.scanDelete(); radioOff(); rfStatus = String("APS: ") + lastWifi; pulseVibro(45); uiDirty = true;
}
static void runGatewayPorts() {
  vibroStop(); scans.clear(); gatewayStr = ""; rfStatus = "JOINING WIFI..."; uiDirty = true;
  if (!joinWifi()) { uiDirty = true; return; }
  IPAddress gw = WiFi.gatewayIP(); gatewayStr = gw.toString();
  static const int PORTS[] = {53,80,443,22,23,8080,8443,1900,5000,7547};
  static const char *NAMES[] = {"DNS","HTTP","HTTPS","SSH","TELNET","HTTP-ALT","HTTPS-ALT","UPNP","UPNP-ALT","TR069"};
  for (int i = 0; i < 10; i++) { WiFiClient c; if (c.connect(gw, PORTS[i], 350)) { scans.push_back({String(PORTS[i]) + " " + NAMES[i], String(PORTS[i]), 0, 0}); c.stop(); } delay(20); }
  radioOff(); rfStatus = String("OPEN: ") + (int)scans.size() + " PORTS"; pulseVibro(45); uiDirty = true;
}
static void runTrackerScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfStatus = "TRACKER SWEEP...";
  if (!bleInit) return;
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(true);
  NimBLEScanResults r = scan->getResults(4000, false);
  for (int i = 0; i < r.getCount(); i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i);
    String kind = ""; std::string mfr = d->getManufacturerData();
    if (mfr.size() >= 3 && (uint8_t)mfr[0] == 0x4C && (uint8_t)mfr[1] == 0x00 && (uint8_t)mfr[2] == 0x12) kind = "AIRTAG?";
    else if (d->isAdvertisingService(NimBLEUUID((uint16_t)0xFEED))) kind = "TILE";
    else if (d->isAdvertisingService(NimBLEUUID((uint16_t)0xFD5A))) kind = "SMARTTAG";
    else if (d->isAdvertisingService(NimBLEUUID((uint16_t)0xFE2C))) kind = "FINDMY";
    if (!kind.length()) continue;
    String addr = d->getAddress().toString().c_str(); scans.push_back({kind, addr, d->getRSSI(), 0, addr, 0});
  }
  scan->clearResults(); sortScans(); rfStatus = String("TRACKERS: ") + (int)scans.size();
  if (!scans.empty()) pulseVibro(80); uiDirty = true;
}
static void IRAM_ATTR deauthCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  uint8_t fc = ((const wifi_promiscuous_pkt_t *)buf)->payload[0];
  if (fc == 0xC0 || fc == 0xA0) deauthCount++;
}
static void sniffChannels(void (*cb)(void *, wifi_promiscuous_pkt_type_t), int secsEach) {
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  esp_wifi_set_promiscuous(true); esp_wifi_set_promiscuous_rx_cb(cb);
  const int chans[3] = {1, 6, 11};
  for (int i = 0; i < 3; i++) { esp_wifi_set_channel(chans[i], WIFI_SECOND_CHAN_NONE); delay(secsEach * 1000); }
  esp_wifi_set_promiscuous(false); radioOff();
}
static void runDeauthWatch() {
  vibroStop(); scans.clear(); deauthCount = 0; rfStatus = "LISTENING 9S...";
  frame("DEAUTH WATCH"); centre(54, 1, AMBER, "LISTENING..."); centre(72, 1, MID, "CH 1 / 6 / 11"); flushGfx();
  sniffChannels(&deauthCb, 3);
  rfStatus = String("DEAUTH FRAMES: ") + deauthCount; if (deauthCount > 5) pulseVibro(90); uiDirty = true;
}
static void runWardrive() {
  runWifiScan(); prefs.begin("wardrive", false);
  String log = prefs.getString("log", ""); wardriveTotal = prefs.getInt("total", 0);
  char ts[20]; time_t nowSec = time(nullptr); struct tm *t = localtime(&nowSec);
  snprintf(ts, sizeof(ts), "%02d/%02d %02d:%02d", t->tm_mday, t->tm_mon + 1, t->tm_hour, t->tm_min);
  for (auto &e : scans) {
    if (log.indexOf(e.bssid) >= 0) continue;
    log += String(ts) + " " + e.full + " " + e.bssid + " c" + e.channel + " " + e.rssi + "\n"; wardriveTotal++;
  }
  if (log.length() > 1800) log = log.substring(log.length() - 1800);
  prefs.putString("log", log); prefs.putInt("total", wardriveTotal); prefs.end();
  rfStatus = String("LOGGED TOTAL: ") + wardriveTotal; uiDirty = true;
}
static void IRAM_ATTR eapolCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_DATA) return;
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  int len = p->rx_ctrl.sig_len;
  for (int i = 24; i + 1 < len && i < 80; i++) if (p->payload[i] == 0x88 && p->payload[i + 1] == 0x8E) { eapolCount++; return; }
}
static void runHandshake() {
  vibroStop(); scans.clear(); eapolCount = 0;
  frame("HANDSHAKE"); centre(48, 1, AMBER, "LISTENING 12S..."); centre(66, 1, MID, "JOIN A DEVICE TO"); centre(78, 1, MID, "YOUR WIFI NOW"); flushGfx();
  sniffChannels(&eapolCb, 4);
  rfStatus = String("EAPOL FRAMES: ") + eapolCount; if (eapolCount >= 2) pulseVibro(90); uiDirty = true;
}
static void IRAM_ATTR probeCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  if (p->payload[0] != 0x40) return;
  int len = p->rx_ctrl.sig_len; if (len < 26 || p->payload[24] != 0) return;
  int sl = p->payload[25]; if (sl < 1 || sl > 32 || 26 + sl > len) return;
  char name[33]; memcpy(name, p->payload + 26, sl); name[sl] = 0;
  for (int i = 0; i < probeFound; i++) if (strcmp(probeNames[i], name) == 0) return;
  if (probeFound < 8) { strcpy(probeNames[probeFound], name); probeFound++; }
}
static void runProbeSniff() {
  vibroStop(); scans.clear(); probeFound = 0; memset(probeNames, 0, sizeof(probeNames));
  frame("PROBE SNIFF"); centre(56, 1, AMBER, "LISTENING 9S..."); flushGfx();
  sniffChannels(&probeCb, 3);
  for (int i = 0; i < probeFound; i++) scans.push_back({String(probeNames[i]).substring(0, 12), probeNames[i], 0, 0, "", 0});
  rfListCur = 0; rfStatus = String("SSIDS HEARD: ") + probeFound; pulseVibro(45); uiDirty = true;
}
static void runRogueAp() {
  vibroStop(); runWifiScan(); std::vector<Scan> dups;
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true);
  for (int i = 0; i < n; i++) for (int j = i + 1; j < n; j++) {
    if (WiFi.SSID(i) == WiFi.SSID(j) && WiFi.SSID(i).length() && WiFi.BSSIDstr(i) != WiFi.BSSIDstr(j)) {
      bool seen = false; for (auto &d : dups) if (d.bssid == WiFi.BSSIDstr(j)) seen = true;
      if (!seen) dups.push_back({WiFi.SSID(j).substring(0, 12), WiFi.SSID(j), WiFi.RSSI(j), WiFi.channel(j), WiFi.BSSIDstr(j), 0});
    }
  }
  WiFi.scanDelete(); radioOff(); scans = dups; rfListCur = 0;
  rfStatus = dups.empty() ? "NO DUPLICATE SSIDS" : String("DUP SSIDS: ") + (int)dups.size();
  if (!dups.empty()) pulseVibro(90); uiDirty = true;
}
static String gatewayMac() {
  IPAddress gw = WiFi.gatewayIP(); WiFiClient c; c.connect(gw, 80, 800); c.stop(); delay(300);
  for (int i = 0; i < ARP_TABLE_SIZE; i++) {
    ip4_addr_t *ip; netif *nif; eth_addr *mac;
    if (etharp_get_entry(i, &ip, &nif, &mac) && ip &&
        ip4_addr1(ip) == gw[0] && ip4_addr2(ip) == gw[1] && ip4_addr3(ip) == gw[2] && ip4_addr4(ip) == gw[3]) {
      char b[18]; snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", mac->addr[0], mac->addr[1], mac->addr[2], mac->addr[3], mac->addr[4], mac->addr[5]);
      return String(b);
    }
  }
  return "";
}
static void runArpWatch() {
  vibroStop(); scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true;
  if (!joinWifi()) { uiDirty = true; return; }
  String mac = gatewayMac(), gw = WiFi.gatewayIP().toString(); radioOff();
  if (!mac.length()) { rfStatus = "GW MAC NOT FOUND"; uiDirty = true; return; }
  prefs.begin("dionos", false); String saved = prefs.getString("gwmac", "");
  if (!saved.length()) { prefs.putString("gwmac", mac); saved = mac; } prefs.end();
  scans.push_back({"GW " + gw, gw, 0, 0, mac, 0}); scans.push_back({mac.substring(0, 12), mac, 0, 0, mac, 0});
  rfListCur = 0; rfStatus = (saved == mac) ? "GW MAC UNCHANGED" : "GW MAC CHANGED!";
  if (saved != mac) pulseVibro(150); uiDirty = true;
}
static void runBanners() {
  vibroStop(); scans.clear(); gatewayStr = ""; rfStatus = "JOINING WIFI..."; uiDirty = true;
  if (!joinWifi()) { uiDirty = true; return; }
  IPAddress gw = WiFi.gatewayIP(); gatewayStr = gw.toString();
  static const int PORTS[] = {21,22,23,53,80,443,8080,8443,1900,5000,7547};
  for (int i = 0; i < 11; i++) {
    WiFiClient c; if (!c.connect(gw, PORTS[i], 400)) continue;
    if (PORTS[i] == 80 || PORTS[i] == 8080) c.print("HEAD / HTTP/1.0\r\n\r\n");
    String banner; uint32_t t0 = millis();
    while (millis() - t0 < 700) {
      while (c.available() && banner.length() < 60) { char ch = c.read(); if (ch == '\n') { t0 = 0; break; } if (ch >= 32 && ch < 127) banner += ch; }
      if (!t0) break; delay(20);
    }
    c.stop(); if (!banner.length()) banner = "(silent)";
    scans.push_back({String(PORTS[i]) + " " + banner.substring(0, 8), String(PORTS[i]) + ": " + banner, 0, 0, "", 0});
  }
  radioOff(); rfListCur = 0; rfStatus = String("SERVICES: ") + (int)scans.size(); pulseVibro(45); uiDirty = true;
}
static void runGattPick() { gattStage = false; runBleScan(); rfStatus = "PICK DEVICE, CLICK"; }
static void runGattBrowse(const String &addr) {
  vibroStop(); gattAddr = addr; frame("GATT EXPLORE"); centre(56, 1, AMBER, "CONNECTING..."); flushGfx();
  NimBLEClient *cl = NimBLEDevice::createClient();
  if (!cl->connect(NimBLEAddress(addr.c_str(), BLE_ADDR_PUBLIC)) && !cl->connect(NimBLEAddress(addr.c_str(), BLE_ADDR_RANDOM))) {
    rfStatus = "CONNECT FAILED"; NimBLEDevice::deleteClient(cl); uiDirty = true; return;
  }
  scans.clear();
  for (auto *svc : cl->getServices(true)) for (auto *chr : svc->getCharacteristics(true)) {
    String props = String(chr->canRead() ? "R" : "-") + (chr->canWrite() ? "W" : "-") + (chr->canNotify() ? "N" : "-");
    String cu = chr->getUUID().toString().c_str();
    scans.push_back({cu.substring(0, 8) + " " + props, cu, 0, 0, svc->getUUID().toString().c_str(), 0});
    if ((int)scans.size() >= 20) break;
  }
  cl->disconnect(); NimBLEDevice::deleteClient(cl);
  gattStage = true; rfListCur = 0; rfStatus = String("CHARS: ") + (int)scans.size() + " CLK=READ"; pulseVibro(45); uiDirty = true;
}
static void runGattRead() {
  vibroStop(); if (scans.empty() || rfListCur >= (int)scans.size()) return;
  Scan e = scans[rfListCur]; frame("GATT READ"); centre(56, 1, AMBER, "READING..."); flushGfx();
  NimBLEClient *cl = NimBLEDevice::createClient(); String val = "CONNECT FAILED";
  if (cl->connect(NimBLEAddress(gattAddr.c_str(), BLE_ADDR_PUBLIC)) || cl->connect(NimBLEAddress(gattAddr.c_str(), BLE_ADDR_RANDOM))) {
    NimBLERemoteService *svc = cl->getService(NimBLEUUID(e.bssid.c_str()));
    NimBLERemoteCharacteristic *chr = svc ? svc->getCharacteristic(NimBLEUUID(e.full.c_str())) : nullptr;
    if (chr && chr->canRead()) {
      std::string v = chr->readValue(); val = "";
      for (char ch : v) val += (ch >= 32 && ch < 127) ? String(ch) : String(".");
      if (!val.length()) val = "(empty)";
    } else val = "NOT READABLE";
    cl->disconnect();
  }
  NimBLEDevice::deleteClient(cl); rfStatus = val.substring(0, 20); uiDirty = true;
}
static void setAdvName(const char *name, bool withService) {
  if (!bleInit) return; NimBLEAdvertising *adv = NimBLEDevice::getAdvertising(); adv->stop();
  NimBLEAdvertisementData data; data.setName(name); if (withService) data.addServiceUUID(NimBLEUUID(SVC_UUID));
  adv->setAdvertisementData(data); adv->start();
}
static void runBeacon() {
  scans.clear();
  if (!beaconOn) { setAdvName("I'M WATCHING YOU", false); beaconOn = true; rfStatus = "BROADCASTING..."; scans.push_back({"I'M WATCHING", "I'M WATCHING YOU", 0, 0, "", 0}); }
  else { setAdvName(DEVICE_NAME, true); beaconOn = false; rfStatus = "BEACON OFF"; }
  rfListCur = 0; pulseVibro(60); uiDirty = true;
}
static void runPing() {
  scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true; if (!joinWifi()) { uiDirty = true; return; }
  IPAddress gw = WiFi.gatewayIP(); gatewayStr = gw.toString(); int ok = 0; long mn = 99999, mx = 0, sum = 0;
  for (int i = 0; i < 10; i++) { WiFiClient c; uint32_t t0 = millis(); if (c.connect(gw, 80, 1000)) { long dt = millis() - t0; ok++; sum += dt; mn = min(mn, dt); mx = max(mx, dt); c.stop(); } delay(100); }
  radioOff(); char b[32];
  if (ok) snprintf(b, sizeof(b), "MIN%ld AVG%ld MAX%ld", mn, sum / ok, mx); else snprintf(b, sizeof(b), "NO REPLIES");
  scans.push_back({String(b).substring(0, 12), b, 0, 0, "", 0}); scans.push_back({String("LOSS ") + (10 - ok) + "/10", "", 0, 0, "", 0});
  rfListCur = 0; rfStatus = String("PING ") + gatewayStr; pulseVibro(60); uiDirty = true;
}
static const char *DNS_HOSTS[] = {"google.com","bbc.co.uk","github.com","example.com"};
static void runDnsPick() { scans.clear(); for (auto *h : DNS_HOSTS) scans.push_back({String(h).substring(0, 12), h, 0, 0, "", 0}); rfListCur = 0; rfStatus = "PICK HOST, CLICK"; uiDirty = true; }
static void runDnsLookup() {
  if (scans.empty()) { runDnsPick(); return; } String host = scans[rfListCur].full;
  frame("DNS LOOKUP"); centre(56, 1, AMBER, "JOINING WIFI..."); flushGfx();
  if (!joinWifi()) { rfStatus = "WIFI FAIL"; uiDirty = true; return; }
  IPAddress ip; bool ok = WiFi.hostByName(host.c_str(), ip); radioOff(); scans.clear();
  scans.push_back({host.substring(0, 12), host, 0, 0, "", 0});
  scans.push_back({ok ? ip.toString().substring(0, 12) : String("NOT FOUND"), ok ? ip.toString() : String(""), 0, 0, "", 0});
  rfListCur = 0; rfStatus = ok ? "RESOLVED" : "LOOKUP FAILED"; pulseVibro(60); uiDirty = true;
}
static void runFinderPick() { finderStage = false; runBleScan(); rfStatus = "PICK DEVICE, CLICK"; }
static void runFinder(const String &addr, const String &name) {
  finderStage = true;
  for (int round = 0; round < 15; round++) {
    if (digitalRead(BTN_BACK) == HIGH) { rfStatus = "FINDER CANCELLED"; break; }
    NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(false);
    NimBLEScanResults r = scan->getResults(700, false); int best = -999;
    for (int i = 0; i < r.getCount(); i++) {
      const NimBLEAdvertisedDevice *d = r.getDevice(i);
      if (String(d->getAddress().toString().c_str()) == addr) best = max(best, (int)d->getRSSI());
    }
    scan->clearResults(); frame("BLE FINDER"); centre(30, 1, AMBER, name.substring(0, 18));
    if (best == -999) centre(56, 1, WARN, "NOT HEARD");
    else {
      char b[20]; snprintf(b, sizeof(b), "%d dBm", best); centre(50, 2, BRIGHT, b);
      int bars = constrain((best + 95) / 8, 0, 6);
      for (int i = 0; i < 6; i++) gfx->fillRect(25 + i * 14, 92 - i * 4, 10, 8 + i * 4, i < bars ? BRIGHT : DIM);
      if (best > -55) { pulseVibro(50); delay(60); pulseVibro(50); } else if (best > -70) pulseVibro(50);
    }
    centre(112, 1, MID, String("RND ") + (round + 1) + "/15 BACK:STOP"); flushGfx();
  }
  if (rfStatus != "FINDER CANCELLED") rfStatus = "FINDER DONE";
  finderStage = false; uiDirty = true;
}
static double calcEval(const String &e) {
  double acc = 0, cur = 0, frac = 0; char op = '+'; bool dot = false, any = false;
  auto apply = [&]() {
    if (op == '+') acc += cur; else if (op == '-') acc -= cur;
    else if (op == '*') acc *= cur; else if (op == '/') acc = cur ? acc / cur : 0; else if (op == '%') acc = cur ? fmod(acc, cur) : 0;
  };
  for (int i = 0; i <= (int)e.length(); i++) {
    char c = i < (int)e.length() ? e[i] : '+';
    if (isDigit(c)) { any = true; if (dot) { frac /= 10; cur += (c - '0') * frac; } else cur = cur * 10 + (c - '0'); }
    else if (c == '.') { dot = true; frac = 1; } else { if (any || cur) apply(); op = c; cur = 0; dot = false; any = false; }
  }
  return acc;
}
static String macVendor(const String &mac) {
  String p = mac.substring(0, 8); p.toUpperCase();
  struct { const char *pre, *name; } static const V[] = {
    {"00:1A:2B","APPLE"},{"3C:07:54","APPLE"},{"F0:18:98","APPLE"},{"AC:BC:32","APPLE"},
    {"00:12:47","SAMSUNG"},{"5C:3C:27","SAMSUNG"},{"8C:77:12","SAMSUNG"},
    {"B8:27:EB","RASPBERRY"},{"DC:A6:32","RASPBERRY"},{"24:0A:C4","ESPRESSIF"},
    {"30:AE:A4","ESPRESSIF"},{"7C:9E:BD","ESPRESSIF"},{"A4:CF:12","ESPRESSIF"},
    {"F4:F5:D8","GOOGLE"},{"FC:A1:83","AMAZON"},{"B0:BE:76","TP-LINK"},{"00:1F:33","NETGEAR"}
  };
  for (auto &v : V) if (p == v.pre) return v.name; return "";
}
static void runMdns() {
  scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true; if (!joinWifi()) { uiDirty = true; return; }
  MDNS.begin("orion");
  const char *svcs[][2] = {{"http","tcp"},{"https","tcp"},{"googlecast","tcp"},{"airplay","tcp"},{"ipp","tcp"},{"ssh","tcp"},{"smb","tcp"}};
  for (auto &sv : svcs) {
    int n = MDNS.queryService(sv[0], sv[1]);
    for (int i = 0; i < n && (int)scans.size() < 15; i++) {
      String nm = MDNS.hostname(i); scans.push_back({nm.substring(0, 12), nm + " " + sv[0] + " " + MDNS.address(i).toString(), 0, MDNS.port(i), "", 0});
    }
  }
  MDNS.end(); radioOff(); rfListCur = 0; rfStatus = String("SERVICES: ") + (int)scans.size(); pulseVibro(60); uiDirty = true;
}
static void runIbeacon() {
  scans.clear(); rfListCur = 0; if (!bleInit) return;
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(false);
  NimBLEScanResults r = scan->getResults(4000, false);
  for (int i = 0; i < r.getCount(); i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i); std::string m = d->getManufacturerData();
    if (m.size() < 25 || (uint8_t)m[0] != 0x4C || (uint8_t)m[1] != 0x00 || (uint8_t)m[2] != 0x02 || (uint8_t)m[3] != 0x15) continue;
    char uuid[37]; const uint8_t *u = (const uint8_t *)m.data() + 4;
    snprintf(uuid, sizeof(uuid), "%02X%02X%02X%02X-%02X%02X-%02X%02X-%02X%02X-%02X%02X%02X%02X%02X%02X",
             u[0],u[1],u[2],u[3],u[4],u[5],u[6],u[7],u[8],u[9],u[10],u[11],u[12],u[13],u[14],u[15]);
    scans.push_back({String("MAJ") + ((u[16] << 8) | u[17]) + " MIN" + ((u[18] << 8) | u[19]), uuid, d->getRSSI(), 0, "", 0});
  }
  scan->clearResults(); sortScans(); rfStatus = String("IBEACONS: ") + (int)scans.size(); pulseVibro(60); uiDirty = true;
}
static void IRAM_ATTR chanCb(void *, wifi_promiscuous_pkt_type_t) { chanFrames++; }
static void runChanBusy() {
  scans.clear(); memset(chanCount, 0, sizeof(chanCount)); frame("CHAN BUSY"); centre(56, 1, AMBER, "MEASURING 9S..."); flushGfx();
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.disconnect(); esp_wifi_set_promiscuous(true); esp_wifi_set_promiscuous_rx_cb(&chanCb);
  const int chans[3] = {1, 6, 11};
  for (int i = 0; i < 3; i++) { chanFrames = 0; esp_wifi_set_channel(chans[i], WIFI_SECOND_CHAN_NONE); delay(3000); chanCount[chans[i]] = chanFrames; }
  esp_wifi_set_promiscuous(false); radioOff(); rfStatus = "FRAMES PER 3S"; pulseVibro(60); uiDirty = true;
}
static void runCaptive() {
  scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true; if (!joinWifi()) { uiDirty = true; return; }
  WiFiClient c; String resp;
  if (c.connect("neverssl.com", 80, 3000)) {
    c.print("GET / HTTP/1.0\r\nHost: neverssl.com\r\n\r\n"); uint32_t t0 = millis();
    while (millis() - t0 < 3000 && resp.length() < 200) { while (c.available()) resp += (char)c.read(); if (resp.indexOf("\r\n") > 0) break; delay(20); }
    c.stop();
  }
  radioOff(); bool portal = resp.indexOf("200") < 0;
  scans.push_back({portal ? "PORTAL?" : "OPEN NET", resp.substring(0, 40), 0, 0, "", 0});
  rfListCur = 0; rfStatus = portal ? "INTERCEPTED / NO NET" : "NO CAPTIVE PORTAL"; pulseVibro(portal ? 90 : 50); uiDirty = true;
}
static String totpCode() {
  uint8_t key[32]; int klen = 0, buffer = 0, bits = 0;
  for (char ch : totpSecret) {
    int v = (ch >= 'A' && ch <= 'Z') ? ch - 'A' : (ch >= '2' && ch <= '7') ? ch - '2' + 26 : -1;
    if (v < 0) continue; buffer = (buffer << 5) | v; bits += 5;
    if (bits >= 8 && klen < 32) { bits -= 8; key[klen++] = (buffer >> bits) & 0xFF; }
  }
  uint64_t counter = (uint64_t)time(nullptr) / 30; uint8_t msg[8];
  for (int i = 7; i >= 0; i--) { msg[i] = counter & 0xFF; counter >>= 8; }
  uint8_t hash[20], ipad[64], opad[64], inner[20];
  memset(ipad, 0x36, 64); memset(opad, 0x5C, 64);
  for (int i = 0; i < klen && i < 64; i++) { ipad[i] ^= key[i]; opad[i] ^= key[i]; }
  const mbedtls_md_info_t *info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA1);
  uint8_t buf[72]; memcpy(buf, ipad, 64); memcpy(buf + 64, msg, 8); mbedtls_md(info, buf, 72, inner);
  uint8_t buf2[84]; memcpy(buf2, opad, 64); memcpy(buf2 + 64, inner, 20); mbedtls_md(info, buf2, 84, hash);
  int off = hash[19] & 0x0F;
  uint32_t code = ((hash[off] & 0x7F) << 24) | (hash[off + 1] << 16) | (hash[off + 2] << 8) | hash[off + 3];
  char b[8]; snprintf(b, sizeof(b), "%06lu", (unsigned long)(code % 1000000)); return String(b);
}
static bool syncNtp(bool show) {
  vibroStop();
  if (show) { frame("WIFI NTP SYNC"); centre(40, 1, AMBER, savedSsid.substring(0, 16)); centre(62, 1, BRIGHT, "CONNECTING..."); flushGfx(); }
  bool ok = false;
  if (joinWifi()) {
    if (show) { centre(82, 1, BRIGHT, "SYNCING NTP..."); flushGfx(); }
    esp_sntp_stop(); esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org"); esp_sntp_setservername(1, "time.cloudflare.com"); esp_sntp_setservername(2, "uk.pool.ntp.org");
    esp_sntp_set_sync_mode(SNTP_SYNC_MODE_IMMED); esp_sntp_init(); applyTz();
    uint32_t t0 = millis();
    while (millis() - t0 < 12000) {
      if (esp_sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED && time(nullptr) >= 1735689600) {
        rfStatus = writeRtc(time(nullptr)) ? "NTP+RTC SYNCED" : "NTP OK (NO RTC)";
        timeSynced = ok = true; break;
      }
      delay(250);
    }
    esp_sntp_stop();
    if (!ok) rfStatus = "NTP TIMEOUT";
    if (show) { centre(98, 1, CYAN, "FETCH WEATHER..."); flushGfx(); }
    fetchWeatherWifi();
    radioOff();
  }
  if (show) { frame("WIFI NTP SYNC"); centre(54, 1, ok ? BRIGHT : WARN, rfStatus); flushGfx(); pulseVibro(ok ? 60 : 120); delay(900); }
  uiDirty = true; return ok;
}

// ---------- BLE UART ----------
static void pushAlert(const String &title, const String &body) {
  ledNotifyUntil = millis() + 4000;
  alerts[2] = alerts[1]; alerts[1] = alerts[0];
  alerts[0] = {title.length() ? title : "ALERT", body};
  alertAt = millis(); alertShownAt = millis(); lastScroll = -1; alertsPage = 0; pulseVibro(90);
}
static String jsonField(const String &j, const char *key) {
  String pat = String("\"") + key + "\""; int s = j.indexOf(pat); if (s < 0) return "";
  s = j.indexOf(':', s + pat.length()); if (s < 0) return "";
  s = j.indexOf('"', s); if (s < 0) return ""; String out;
  for (int i = s + 1; i < (int)j.length(); i++) {
    char c = j[i]; if (c == '\\' && i + 1 < (int)j.length()) { out += j[++i]; continue; }
    if (c == '"') break; out += c;
  }
  return out;
}
static float jsonNum(const String &j, const char *key, float dflt) {
  String pat = String("\"") + key + "\""; int s = j.indexOf(pat); if (s < 0) return dflt;
  s = j.indexOf(':', s + pat.length()); if (s < 0) return dflt; return j.substring(s + 1).toFloat();
}
static void sendGb(const String &msg) {
  if (!bleConn || !txChar) return; String m = msg + "\r\n";
  for (size_t i = 0; i < m.length(); i += 20) {
    size_t n = min((size_t)20, m.length() - i); txChar->setValue((const uint8_t *)m.c_str() + i, n); txChar->notify();
    if (i + n < m.length()) delay(15);
  }
}
static void handleBle(const String &raw) {
  String line = raw; line.trim();
  if (line.length()) { rxHist[2] = rxHist[1]; rxHist[1] = rxHist[0]; rxHist[0] = line; lastRx = line; rxPackets++; if (mode == M_ALERTS) uiDirty = true; }
  if (!line.length()) return; wakeTouch(millis());
  if (line.equalsIgnoreCase("hello")) { if (bleConn && txChar) { txChar->setValue((const uint8_t *)"hello;", 6); txChar->notify(); } return; }
  int t = line.indexOf("setTime("), e = line.indexOf(')', t);
  if (t >= 0 && e > t) { applyEpoch((time_t)line.substring(t + 8, e).toDouble()); return; }
  bool digits = line.length() >= 10 && line.length() <= 13;
  for (size_t i = 0; digits && i < line.length(); i++) digits = isDigit(line[i]);
  if (digits) { unsigned long long v = strtoull(line.c_str(), nullptr, 10); applyEpoch((time_t)(v > 100000000000ULL ? v / 1000ULL : v)); return; }
  if (line.startsWith("GB(")) line = line.substring(3);
  String type = jsonField(line, "t"), title = jsonField(line, "title"), body = jsonField(line, "body"), src = jsonField(line, "src");
  if (type == "weather") {
    float tk = jsonNum(line, "temp", 0);
    wxTempC = tk > 100 ? (int)lroundf(tk - 273.15f) : (int)lroundf(tk);
    wxHum = (int)jsonNum(line, "hum", -1); wxRain = constrain((int)lroundf(jsonNum(line, "rain", -1)), -1, 100);
    wxAt = millis(); wxCond = jsonField(line, "txt"); wxLoc = jsonField(line, "loc");
    rfStatus = "BLE WX OK"; uiDirty = true; return;
  }
  if (type == "musicinfo") { musTrack = jsonField(line, "track"); musArtist = jsonField(line, "artist"); uiDirty = true; return; }
  if (type == "musicstate") { musPlaying = jsonField(line, "state") == "play"; uiDirty = true; return; }
  if (type == "nav") { navInstr = jsonField(line, "instr"); navDist = jsonField(line, "distance"); navEta = jsonField(line, "eta"); if (navInstr.length()) { mode = M_NAV; pulseVibro(70); } uiDirty = true; return; }
  if (type == "call") {
    String cmd = jsonField(line, "cmd"); callName = jsonField(line, "name"); if (!callName.length()) callName = jsonField(line, "number");
    if (cmd == "incoming") { mode = M_CALL; pulseVibro(90); } else if (cmd == "end" || cmd == "reject") { if (mode == M_CALL) mode = M_WATCH; }
    uiDirty = true; return;
  }
  if (type == "calendar") {
    agendaTitle = jsonField(line, "title"); long ts = (long)jsonNum(line, "timestamp", 0);
    if (ts > 1700000000) { time_t tt = ts; struct tm *lt = localtime(&tt); char b[24]; snprintf(b, sizeof(b), "%02d/%02d %02d:%02d", lt->tm_mday, lt->tm_mon + 1, lt->tm_hour, lt->tm_min); agendaWhen = b; }
    uiDirty = true; return;
  }
  if (type == "find") { pulseVibro(400); return; }
  if (!title.length()) title = src; else if (src.length()) body = src + ": " + body;
  if (title.length() || body.length()) {
    alertId = (long)jsonNum(line, "id", 0);
    alertReply = line.indexOf("\"reply\":true") >= 0 || line.indexOf("\"reply\": true") >= 0;
    pushAlert(title, body); mode = M_ALERTS; alertShownAt = millis(); uiDirty = true;
  }
}
class SrvCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &) override { bleConn = true; uiDirty = true; }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override { bleConn = false; uiDirty = true; }
};
class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue(); rxBytes += v.size(); rxChunks++;
    String chunk((const char *)v.data(), v.size());
    for (char ch : chunk) {
      if (ch == ';' || ch == '\n' || ch == '\r') { if (rxBuf.length()) { handleBle(rxBuf); rxBuf = ""; } }
      else if ((rxBuf += ch).length() > 512) rxBuf = "";
    }
  }
};
static void setupBle() {
  NimBLEDevice::init(DEVICE_NAME); NimBLEDevice::setMTU(247);
  NimBLEServer *srv = NimBLEDevice::createServer(); srv->setCallbacks(new SrvCb());
  NimBLEService *svc = srv->createService(SVC_UUID);
  txChar = svc->createCharacteristic(TX_UUID, NIMBLE_PROPERTY::NOTIFY);
  svc->createCharacteristic(RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR)->setCallbacks(new RxCb());
  NimBLEAdvertisementData adv; adv.setName(DEVICE_NAME); adv.addServiceUUID(NimBLEUUID(SVC_UUID));
  NimBLEDevice::getAdvertising()->setAdvertisementData(adv); NimBLEDevice::getAdvertising()->start(); bleInit = true;
}

// ---------- ringing / clocks ----------
static void startRinging(uint32_t now, const char *label) {
  ringing = true; ringingDrawn = false; ringingLabel = label; ringEndAt = now + 15000; nextRingAt = now;
  wakeTouch(now); vibroWrite(true); vibroOffAt = now + 400; uiDirty = true;
}
static void stopRinging() { ringing = false; vibroWrite(false); vibroOffAt = 0; uiDirty = true; }
static void updateClocks(uint32_t now) {
  if (timerRun) {
    uint32_t d = now - timerLast;
    if (d >= timerRemain) { timerRemain = 0; timerRun = false; pushAlert("TIMER", "Countdown complete"); startRinging(now, "TIMER DONE"); }
    else timerRemain -= d;
  }
  timerLast = now;
  if (swRun) swElapsed += now - swLast; swLast = now;
  if (timeSynced && alarmOn) {
    time_t s = time(nullptr); struct tm *t = localtime(&s);
    if (t->tm_year >= 120 && t->tm_hour == alarmH && t->tm_min == alarmM && alarmFiredDay != t->tm_yday) {
      alarmFiredDay = t->tm_yday; pushAlert("ALARM", "Wake buzz"); startRinging(now, "ALARM");
    }
  }
  if (ringing) {
    if ((int32_t)(now - ringEndAt) >= 0) stopRinging();
    else if ((int32_t)(now - nextRingAt) >= 0) { vibroWrite(true); vibroOffAt = now + 400; nextRingAt = now + 650; }
  }
}

static int wrapText(int y, int maxLines, uint16_t col, String txt) {
  int lines = 0;
  while (txt.length() && lines < maxLines) {
    if ((int)txt.length() <= 20) { centre(y + lines * 11, 1, col, txt); lines++; break; }
    int cut = txt.lastIndexOf(' ', 20); if (cut < 8) cut = 20;
    centre(y + lines * 11, 1, col, txt.substring(0, cut)); txt = txt.substring(cut); txt.trim(); lines++;
  }
  return lines;
}

// ---------- watch face (icons left, battery + % right) ----------
static void statIcons() {
  struct Ico { int kind; uint16_t col; }; Ico list[8]; int n = 0;
  if (bleConn) list[n++] = {0, CYAN};
  if (WiFi.status() == WL_CONNECTED) list[n++] = {1, BRIGHT};
  if (alarmOn) list[n++] = {2, AMBER};
  if (timerRun) list[n++] = {3, AMBER};
  if (vibOn) list[n++] = {4, MID};
  if (digitalRead(CHRG_IN) == LOW) list[n++] = {5, AMBER};
  if (musPlaying) list[n++] = {6, BRIGHT};
  if (autoNtp && wifiCount) list[n++] = {7, MID};
  gfx->fillRect(6, 108, 68, 15, BG);
  int shown = min(n, 5);
  int spacing = (shown > 4) ? 11 : 12;
  int x0 = 40 - (shown * spacing - (spacing - 4)) / 2;
  for (int i = 0; i < shown; i++) {
    int x = x0 + i * spacing, y = 115; uint16_t c = list[i].col;
    switch (list[i].kind) {
      case 0: gfx->drawLine(x, y - 6, x, y + 6, c); gfx->drawLine(x, y - 6, x + 4, y - 3, c); gfx->drawLine(x + 4, y - 3, x - 3, y + 2, c); gfx->drawLine(x, y + 6, x + 4, y + 3, c); gfx->drawLine(x + 4, y + 3, x - 3, y - 2, c); break;
      case 1: gfx->fillCircle(x, y + 4, 1, c); for (int r = 4; r <= 8; r += 4) for (float a = -2.35f; a <= -0.79f; a += 0.18f) gfx->drawPixel(x + cosf(a) * r, y + 4 + sinf(a) * r, c); break;
      case 2: gfx->fillCircle(x, y - 2, 4, c); gfx->fillRect(x - 5, y - 2, 11, 4, c); gfx->fillCircle(x, y + 5, 2, c); break;
      case 3: gfx->drawCircle(x, y, 6, c); gfx->drawLine(x, y, x, y - 4, c); gfx->drawLine(x, y, x + 3, y + 1, c); break;
      case 4: gfx->drawRect(x - 2, y - 5, 5, 11, c); gfx->drawLine(x - 6, y - 3, x - 5, y, c); gfx->drawLine(x - 5, y + 3, x - 6, y + 3, c); break;
      case 5: gfx->fillTriangle(x + 2, y - 7, x - 4, y + 1, x, y + 1, c); gfx->fillTriangle(x, y, x + 4, y, x - 2, y + 7, c); break;
      case 6: gfx->fillCircle(x - 2, y + 4, 3, c); gfx->drawLine(x + 1, y + 4, x + 1, y - 6, c); gfx->drawLine(x + 1, y - 6, x + 5, y - 4, c); break;
      case 7: gfx->drawCircle(x, y, 5, c); gfx->fillTriangle(x + 5, y - 7, x + 2, y - 3, x + 7, y - 3, c); break;
    }
  }
}
static void battCorner(int pct, uint32_t now) {
  bool charging = digitalRead(CHRG_IN) == LOW;
  uint16_t c = charging ? AMBER : pct <= 15 ? WARN : pct <= 30 ? AMBER : BRIGHT;
  gfx->fillRect(74, 108, 49, 15, BG);
  gfx->drawRect(76, 111, 16, 9, c); gfx->fillRect(92, 113, 2, 5, c);
  int w = constrain(pct * 14 / 100, pct > 0 ? 1 : 0, 14);
  if (w) gfx->fillRect(77, 112, w, 7, c);
  if (charging) { int pulseX = 77 + (int)((now / 90) % 14); gfx->drawFastVLine(pulseX, 112, 7, 0xFFFF); }
  char b[8]; snprintf(b, sizeof(b), "%d%%", pct);
  gfx->setTextSize(1); gfx->setTextColor(c, BG); gfx->setCursor(96, 113); gfx->print(b);
}
static void drawWatch(struct tm *t, float vbat, uint32_t now) {
  int pct = battPct(vbat);
  static const char *DAYS[] = {"SUN","MON","TUE","WED","THU","FRI","SAT"};
  char db[24]; snprintf(db, sizeof(db), "%s %02d/%02d/%04d", DAYS[t->tm_wday % 7], t->tm_mday, t->tm_mon + 1, t->tm_year + 1900);
  if (cachedMode != M_WATCH) modeEnterAt = now;
  frame(db); drawHeaderSweep(now);

  gfx->drawFastHLine(10, 23, 8, MID); gfx->drawFastVLine(10, 23, 8, MID);
  gfx->drawFastHLine(110, 23, 8, MID); gfx->drawFastVLine(118, 23, 8, MID);
  gfx->drawFastHLine(10, 54, 8, MID); gfx->drawFastVLine(10, 46, 8, MID);
  gfx->drawFastHLine(110, 54, 8, MID); gfx->drawFastVLine(118, 46, 8, MID);

  bool colonOn = (now % 1000) < 620;
  char buf[16]; snprintf(buf, sizeof(buf), colonOn ? "%02d:%02d" : "%02d %02d", t->tm_hour, t->tm_min);
  centre(28, 3, BRIGHT, buf);

  centre(58, 1, MID, wxCond.length() ? wxCond.substring(0, 18) : String(""));
  rainHud(73, vbat, now);

  gfx->drawFastHLine(8, 99, 112, DIM);
  for (int x = 10; x < 118; x += 2) {
    float w = sinf(x * 0.22f + animPhase * 1.4f) * 2.5f + cosf(x * 0.09f - animPhase * 0.8f) * 1.5f;
    gfx->drawPixel(x, 102 + (int)w, (x % 8 == 0) ? AMBER : MID);
  }
  statIcons(); battCorner(pct, now); cachedMode = M_WATCH; uiDirty = false;
}

// ---------- render ----------
static void drawRadar() {
  const int cx = 64, cy = 66, R = 36;
  gfx->drawCircle(cx, cy, 12, DIM); gfx->drawCircle(cx, cy, 24, DIM); gfx->drawCircle(cx, cy, R, MID);
  gfx->drawFastHLine(cx - R, cy, R * 2, DIM); gfx->drawFastVLine(cx, cy - R, R * 2, DIM);
  for (size_t i = 0; i < scans.size(); i++) {
    float norm = constrain((scans[i].rssi + 100) / 65.0f, 0.15f, 1.0f);
    float r = (1.0f - norm) * (R - 4), ang = i * 0.5236f + 0.25f;
    gfx->fillCircle(cx + cosf(ang) * r, cy + sinf(ang) * r, 2, scans[i].rssi > -60 ? AMBER : BRIGHT);
  }
  const uint16_t trailCols[3] = {TRAIL3, TRAIL2, TRAIL1};
  for (int k = 3; k >= 1; k--) { float ta = radarAngle - k * 0.18f; gfx->drawLine(cx, cy, cx + cosf(ta) * R, cy + sinf(ta) * R, trailCols[3 - k]); }
  gfx->drawLine(cx, cy, cx + cosf(radarAngle) * R, cy + sinf(radarAngle) * R, BRIGHT);
  gfx->fillCircle(cx, cy, 2, AMBER);
  radarAngle = fmodf(radarAngle + 0.28f, 6.28318f);
}

static void render(uint32_t now) {
  if (screenSleeping) return;
  animPhase += 0.28f;
  time_t s = time(nullptr); struct tm *t = localtime(&s);
  float vbat = battVolts();

  if (ringing) {
    if (!ringingDrawn) { frame(ringingLabel.c_str()); centre(48, 2, WARN, "BUZZ!"); centre(80, 1, BRIGHT, "CLK/BACK: STOP"); ringingDrawn = true; cachedMode = (Mode)-1; }
    return;
  }
  if (mode == M_WATCH) { drawWatch(t, vbat, now); return; }

  if (mode == M_MENU)    { drawSciFiDeck("COMMAND", MENU, countOf(MENU), menuCur, 7, true, now); return; }
  if (mode == M_CLOCKS)  { drawSciFiDeck("CLOCKS", CLOCKS, countOf(CLOCKS), clockCur, 3, false, now); return; }
  if (mode == M_APPS)    { drawSciFiDeck("APPS", APPS, countOf(APPS), appCur, 7, false, now); return; }
  if (mode == M_REPLY)   { drawSciFiDeck(alertReply ? "REPLY" : "DISMISS ONLY", REPLIES, countOf(REPLIES), replyCur, 6, false, now); return; }
  if (mode == M_OPTIONS) {
    char calBuf[20]; snprintf(calBuf, sizeof(calBuf), "BAT CAL:%.2f", battCal);
    static String optStrs[11]; static const char *optPtrs[11];
    optStrs[0] = "WIFI SETUP"; optStrs[1] = String("SAVED:") + wifiCount;
    optStrs[2] = String("AUTO NTP:") + (autoNtp ? "ON" : "OFF"); optStrs[3] = String("VIB:") + (vibOn ? "ON" : "OFF");
    optStrs[4] = String("VIB STR:") + VIB_STR_L[vibStr]; optStrs[5] = String("BRIGHT:") + BRIGHT_L[brightIdx];
    optStrs[6] = String("SLEEP:") + AUTO_OFF_L[autoOffIdx]; optStrs[7] = calBuf;
    optStrs[8] = "OTA UPDATE"; optStrs[9] = "REBOOT WATCH"; optStrs[10] = "SLEEP NOW";
    for (int i = 0; i < 11; i++) optPtrs[i] = optStrs[i].c_str();
    drawSciFiDeck("OPTIONS", optPtrs, 11, optCur, 7, false, now); return;
  }
  if (mode == M_RF_MENU) {
    if (cachedMode != M_RF_MENU && rfJumpDescOnEnter) {
      rfHoverCur = rfCur; rfHoverSince = now - 2000; rfDescScroll = -1; rfDescActive = true; rfJumpDescOnEnter = false;
    } else if (rfCur != rfHoverCur) {
      rfHoverCur = rfCur; rfHoverSince = now; rfDescScroll = -1; if (rfDescActive) { cachedMode = (Mode)-1; rfDescActive = false; }
    }
    if (now - rfHoverSince < 2000) { drawSciFiDeck("RF TOOLS", RF, countOf(RF), rfCur, 7, false, now); return; }
    String desc = (rfCur >= 0 && rfCur < countOf(RF_DESC)) ? RF_DESC[rfCur] : "No description.";
    String lines[16]; int n = 0;
    while (desc.length() && n < 16) {
      if ((int)desc.length() <= 19) { lines[n++] = desc; break; }
      int cut = desc.lastIndexOf(' ', 19); if (cut <= 0) cut = 19;
      lines[n++] = desc.substring(0, cut); desc = desc.substring(cut + 1);
    }
    const int VIS = 6; int maxScroll = max(0, n - VIS);
    uint32_t ph = (now - rfHoverSince - 2000) % (1500 + (uint32_t)maxScroll * 900 + 2000);
    int scroll = (ph >= 1500 && maxScroll > 0) ? min(maxScroll, 1 + (int)((ph - 1500) / 900)) : 0;
    rfDescActive = true;
    if (rfDescScroll == -1) { frame(RF[rfCur]); centre(114, 1, MID, "L/R:MOVE CLK:RUN"); }
    if (scroll != rfDescScroll) {
      gfx->fillRect(6, 24, 114, 84, BG); gfx->setTextSize(1); gfx->setTextColor(BRIGHT, BG);
      for (int i = 0; i < VIS && scroll + i < n; i++) { gfx->setCursor(8, 28 + i * 13); gfx->print(lines[scroll + i]); }
      drawScrollBar(122, 26, 78, scroll, n, VIS); rfDescScroll = scroll;
    }
    cachedMode = mode; uiDirty = false; return;
  }

  if (mode == M_ALERTS) {
    if (alertsPage == 1) {
      frame("BLE RX LOG");
      char b[28]; snprintf(b, sizeof(b), "PKTS:%d BYTES:%d", rxPackets, rxBytes);
      centre(26, 1, CYAN, b);
      centre(42, 1, AMBER, lastRx.substring(0, 20));
      centre(56, 1, BRIGHT, rxHist[0].substring(0, 20));
      centre(70, 1, MID, rxHist[1].substring(0, 20));
      centre(84, 1, DIM, rxHist[2].substring(0, 20));
      centre(114, 1, MID, "L/R:ALERTS BACK:EX");
      cachedMode = mode; uiDirty = false; return;
    }
    String lines[24]; int n = 0; String txt = alerts[0].body;
    while (txt.length() && n < 24) {
      if ((int)txt.length() <= 20) { lines[n++] = txt; break; }
      int cut = txt.lastIndexOf(' ', 20); if (cut < 8) cut = 20;
      lines[n++] = txt.substring(0, cut); txt = txt.substring(cut); txt.trim();
    }
    const int VIS = 8; int maxScroll = max(0, n - VIS), scroll = 0;
    if (maxScroll > 0) {
      uint32_t ph = (now - alertAt) % (1500 + (uint32_t)maxScroll * 800 + 2000);
      if (ph >= 1500) scroll = min(maxScroll, 1 + (int)((ph - 1500) / 800));
    }
    if (!uiDirty && cachedMode == mode && scroll == lastScroll) return;
    gfx->fillScreen(BG); gfx->fillRect(0, 0, 128, 16, PANEL); centre(4, 1, AMBER, alerts[0].title.substring(0, 20));
    gfx->drawFastHLine(0, 16, 128, BRIGHT); centre(116, 1, MID, "L/R:RX LOG CLK:RPLY");
    gfx->setTextSize(1); gfx->setTextColor(BRIGHT, BG);
    for (int i = 0; i < VIS && scroll + i < n; i++) { gfx->setCursor(6, 24 + i * 12); gfx->print(lines[scroll + i]); }
    drawScrollBar(124, 20, 92, scroll, n, VIS);
    lastScroll = scroll; cachedMode = mode; uiDirty = false; return;
  }

  if (mode == M_CALL) {
    if (!uiDirty && cachedMode == mode) return;
    frame("INCOMING CALL"); centre(44, 2, AMBER, callName.length() ? callName.substring(0, 10) : "UNKNOWN");
    centre(80, 1, BRIGHT, "CLK: ACCEPT"); centre(96, 1, WARN, "BACK: REJECT"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_RF_RUN && rfCur == 2) {
    if (uiDirty || cachedMode != mode) { frame("RSSI RADAR"); cachedMode = mode; uiDirty = false; }
    if (now - lastRadar >= 90) { gfx->fillRect(24, 26, 80, 82, BG); drawRadar(); lastRadar = now; }
    return;
  }
  if (mode == M_TIMER || mode == M_STOPWATCH) {
    uint32_t ms = mode == M_TIMER ? timerRemain : swElapsed;
    char big[16], sub[28];
    snprintf(big, sizeof(big), "%02lu:%02lu.%lu", (unsigned long)(ms / 60000), (unsigned long)((ms / 1000) % 60), (unsigned long)((ms % 1000) / 100));
    if (mode == M_TIMER) snprintf(sub, sizeof(sub), "SET:%dM  %s", timerSetMin, timerRun ? "RUN" : "PAUSE");
    else snprintf(sub, sizeof(sub), "LAP %02lu:%02lu.%lu", (unsigned long)(swLap / 60000), (unsigned long)((swLap / 1000) % 60), (unsigned long)((swLap % 1000) / 100));
    static String lastBig, lastSub;
    if (cachedMode != mode) { frame(mode == M_TIMER ? "TIMER" : "STOPWATCH"); centre(112, 1, MID, mode == M_TIMER ? "BACK:RESET/EXIT" : "BACK:CLOCKS"); lastBig = lastSub = ""; }
    if (String(big) != lastBig) { centre(42, 2, BRIGHT, big); lastBig = big; }
    if (String(sub) != lastSub) {
      gfx->fillRect(8, 72, 112, 32, BG); centre(74, 1, AMBER, sub);
      centre(94, 1, MID, mode == M_TIMER ? (timerRun ? "CLK:PAUSE" : "L/R:MIN CLK:GO") : (swRun ? "CLK:LAP/STOP" : "CLK:GO L/R:CLR"));
      lastSub = sub;
    }
    cachedMode = mode; uiDirty = false; return;
  }

  if (mode == M_CALC || mode == M_SUBNET || mode == M_HEX || mode == M_FLASH || mode == M_QR ||
      mode == M_POMO || mode == M_AGENDA || mode == M_BATGRAPH || mode == M_TOTP || mode == M_PASSGEN ||
      mode == M_DICE || mode == M_METRO || mode == M_MORSE || mode == M_MOON || mode == M_NAV) {
    if (!uiDirty && cachedMode == mode && mode != M_POMO && mode != M_TOTP) return;
    char b[40]; if (mode == M_FLASH) { gfx->fillScreen(0xFFFF); cachedMode = mode; uiDirty = false; return; }
    frame(APPS[appCur]);
    if (mode == M_CALC) {
      centre(24, 1, BRIGHT, calcExpr.length() ? calcExpr.substring(max(0, (int)calcExpr.length() - 18)) : "0");
      centre(36, 1, AMBER, calcResult.length() ? String("= ") + calcResult : " ");
      for (int i = 0; i < 19; i++) {
        int cx = 8 + (i % 4) * 29, cy = 50 + (i / 4) * 14, cw = (i == 18) ? 56 : 27; bool sel = i == calcCur;
        gfx->fillRect(cx, cy, cw, 12, sel ? CARD : BG); gfx->drawRect(cx, cy, cw, 12, sel ? AMBER : MID);
        gfx->setTextSize(1); gfx->setTextColor(sel ? AMBER : BRIGHT, sel ? CARD : BG); gfx->setCursor(cx + cw / 2 - 3, cy + 2); gfx->print(CALC_KEYS[i]);
      }
    } else if (mode == M_SUBNET) {
      snprintf(b, sizeof(b), "%d.%d.%d.%d/%d", subnetOct[0], subnetOct[1], subnetOct[2], subnetOct[3], subnetCidr); centre(28, 1, AMBER, b);
      centre(40, 1, MID, subnetStep < 4 ? String("EDIT OCTET ") + (subnetStep + 1) : "EDIT CIDR");
      uint32_t ip = (subnetOct[0] << 24) | (subnetOct[1] << 16) | (subnetOct[2] << 8) | subnetOct[3];
      uint32_t mask = subnetCidr ? (0xFFFFFFFFUL << (32 - subnetCidr)) : 0, net = ip & mask, bc = net | ~mask;
      snprintf(b, sizeof(b), "NET %lu.%lu.%lu.%lu", net >> 24 & 255, net >> 16 & 255, net >> 8 & 255, net & 255); centre(58, 1, BRIGHT, b);
      snprintf(b, sizeof(b), "BCAST %lu.%lu.%lu.%lu", bc >> 24 & 255, bc >> 16 & 255, bc >> 8 & 255, bc & 255); centre(72, 1, BRIGHT, b);
      snprintf(b, sizeof(b), "HOSTS %lu", subnetCidr >= 31 ? 0UL : ((1UL << (32 - subnetCidr)) - 2)); centre(86, 1, MID, b);
      centre(108, 1, MID, "L/R:ADJ CLK:NEXT");
    } else if (mode == M_HEX) {
      snprintf(b, sizeof(b), "DEC %ld", hexVal); centre(34, 1, BRIGHT, b); snprintf(b, sizeof(b), "HEX %lX", hexVal); centre(52, 1, AMBER, b);
      String bin; for (int i = 15; i >= 0; i--) bin += (hexVal >> i & 1) ? '1' : '0';
      centre(70, 1, MID, bin); centre(94, 1, MID, "L/R:+/- HOLD:FAST");
    } else if (mode == M_QR) {
      if (savedSsid.length()) {
        String payload = "WIFI:T:WPA;S:" + savedSsid + ";P:" + savedPass + ";;";
        esp_qrcode_config_t cfg = ESP_QRCODE_CONFIG_DEFAULT();
        cfg.display_func = [](esp_qrcode_handle_t qr) {
          int size = esp_qrcode_get_size(qr), scale = max(1, 92 / size), off = (128 - size * scale) / 2;
          gfx->fillRect(off - 4, 24, size * scale + 8, size * scale + 8, 0xFFFF);
          for (int y = 0; y < size; y++) for (int x = 0; x < size; x++) if (esp_qrcode_get_module(qr, x, y)) gfx->fillRect(off + x * scale, 28 + y * scale, scale, scale, BG);
        };
        cfg.max_qrcode_version = 10; cfg.qrcode_ecc_level = ESP_QRCODE_ECC_MED;
        esp_qrcode_generate(&cfg, payload.c_str()); centre(116, 1, MID, savedSsid.substring(0, 18));
      } else centre(56, 1, MID, "NO WIFI SAVED");
    } else if (mode == M_POMO) {
      if (pomoRun && millis() - pomoLast >= 1000) { pomoLast = millis(); if (pomoRemain > 1000) pomoRemain -= 1000; else { pomoBreak = !pomoBreak; pomoRemain = (pomoBreak ? 5 : 25) * 60000UL; pulseVibro(90); } }
      snprintf(b, sizeof(b), "%02lu:%02lu", (unsigned long)(pomoRemain / 60000), (unsigned long)((pomoRemain / 1000) % 60));
      centre(40, 3, pomoBreak ? AMBER : BRIGHT, b); centre(76, 1, MID, pomoBreak ? "BREAK" : "FOCUS"); centre(96, 1, MID, pomoRun ? "CLK:PAUSE" : "CLK:START");
    } else if (mode == M_AGENDA) {
      if (agendaTitle.length()) { centre(40, 1, AMBER, agendaWhen); centre(60, 1, BRIGHT, agendaTitle.substring(0, 20)); }
      else { centre(48, 1, MID, "NO EVENTS YET"); centre(64, 1, MID, "ENABLE CAL SYNC"); centre(76, 1, MID, "IN GADGETBRIDGE"); }
    } else if (mode == M_BATGRAPH) {
      gfx->drawRect(14, 30, 100, 70, MID);
      if (batHistN > 1) for (int i = 1; i < batHistN; i++) gfx->drawLine(14 + (i - 1) * 100 / 47, 100 - batHist[i - 1] * 70 / 100, 14 + i * 100 / 47, 100 - batHist[i] * 70 / 100, BRIGHT);
      else centre(60, 1, MID, "LOGGING...");
      snprintf(b, sizeof(b), "NOW %d%%  PTS %d", battPct(battVolts()), batHistN); centre(110, 1, MID, b);
    } else if (mode == M_TOTP) {
      centre(34, 3, BRIGHT, totpCode()); int remain = 30 - (int)(time(nullptr) % 30);
      gfx->fillRect(14, 72, 100, 8, DIM); gfx->fillRect(14, 72, remain * 100 / 30, 8, AMBER);
      centre(92, 1, MID, "DEMO SECRET"); centre(106, 1, MID, "EDIT IN CODE/PREFS");
    } else if (mode == M_PASSGEN) { centre(44, 1, AMBER, genPass.substring(0, 16)); centre(60, 1, AMBER, genPass.substring(16)); centre(92, 1, MID, "CLK: NEW PASSWORD"); }
    else if (mode == M_DICE) { snprintf(b, sizeof(b), "%d", diceVal); centre(34, 4, BRIGHT, b); centre(82, 1, AMBER, coinVal ? "COIN: HEADS" : "COIN: TAILS"); centre(104, 1, MID, "CLK: ROLL + FLIP"); }
    else if (mode == M_METRO) { snprintf(b, sizeof(b), "%d", metroBpm); centre(36, 3, BRIGHT, b); centre(74, 1, MID, "BPM"); centre(96, 1, MID, metroRun ? "CLK: STOP" : "CLK: START"); }
    else if (mode == M_MORSE) {
      static const char *MORSE[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--","-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."};
      if (morseQuiz) { centre(34, 2, AMBER, "?"); centre(62, 2, BRIGHT, String((char)('A' + morseGuess))); centre(96, 1, MID, "L/R:GUESS CLK:CHECK"); }
      else { centre(30, 3, BRIGHT, String((char)('A' + morseLetter))); centre(68, 2, AMBER, MORSE[morseLetter]); centre(100, 1, MID, "L/R:LETTER CLK:BUZZ"); }
    } else if (mode == M_MOON) {
      double age = fmod((time(nullptr) - 947182440) / 86400.0, 29.53058867); if (age < 0) age += 29.53058867;
      int illum = (int)((1 - cos(2 * PI * age / 29.53058867)) / 2 * 100);
      const char *phase = age < 1.8 ? "NEW" : age < 5.5 ? "WAX CRESCENT" : age < 9.2 ? "FIRST QUARTER" : age < 12.9 ? "WAX GIBBOUS" : age < 16.6 ? "FULL" : age < 20.3 ? "WAN GIBBOUS" : age < 24 ? "LAST QUARTER" : "WAN CRESCENT";
      centre(30, 1, AMBER, phase); snprintf(b, sizeof(b), "ILLUM %d%% AGE %.1fD", illum, age); centre(48, 1, BRIGHT, b);
      time_t tt = time(nullptr); struct tm *lt = localtime(&tt);
      double decl = -23.44 * cos(2 * PI * (lt->tm_yday + 11) / 365.0) * PI / 180, lat = 53.70 * PI / 180;
      double H = acos(constrain(-tan(lat) * tan(decl), -1.0, 1.0)) * 180 / PI / 15.0;
      double noon = 12.0 + 2.33 / 15.0 + (lt->tm_isdst ? 1 : 0), rise = noon - H, set = noon + H;
      snprintf(b, sizeof(b), "RISE %02d:%02d", (int)rise, (int)((rise - (int)rise) * 60)); centre(72, 1, BRIGHT, b);
      snprintf(b, sizeof(b), "SET  %02d:%02d", (int)set, (int)((set - (int)set) * 60)); centre(88, 1, MID, b);
      centre(108, 1, MID, "ROSSENDALE APPROX");
    } else if (mode == M_NAV) {
      if (navInstr.length()) { centre(30, 2, AMBER, navDist.substring(0, 10)); centre(58, 1, BRIGHT, navInstr.substring(0, 20)); centre(74, 1, MID, navInstr.substring(20, 40)); centre(96, 1, MID, "ETA " + navEta); }
      else centre(56, 1, MID, "NO NAV ACTIVE");
    }
    cachedMode = mode; uiDirty = false; return;
  }

  if (mode == M_LEDTEST) {
    static const struct { const char *name; int p[7]; } T[] = {
      {"ALL OFF",{0,1,1,1,-1,-1,-1}},{"RGB RED",{0,1,0,1,-1,-1,-1}},{"RGB GREEN",{0,0,1,1,-1,-1,-1}},
      {"RGB BLUE",{0,1,1,0,-1,-1,-1}},{"BR RED 6H",{1,1,1,1,-1,-1,-1}},{"33 HIGH",{0,1,1,1,1,-1,-1}},
      {"33 LOW",{0,1,1,1,0,-1,-1}},{"45 HIGH",{0,1,1,1,-1,1,-1}},{"45 LOW",{0,1,1,1,-1,0,-1}}
    };
    static const int PINS[7] = {6, 34, 1, 4, 33, 45, 26};
    int idx = (now / 2500) % 9; static int lastIdx = -1;
    if (!uiDirty && cachedMode == mode && idx == lastIdx) return;
    for (int i = 0; i < 7; i++) {
      if (T[idx].p[i] < 0) pinMode(PINS[i], INPUT);
      else { pinMode(PINS[i], OUTPUT); digitalWrite(PINS[i], T[idx].p[i] ? HIGH : LOW); }
    }
    frame("LED TEST"); centre(40, 2, AMBER, T[idx].name);
    char buf[16]; snprintf(buf, sizeof(buf), "STEP %d/9", idx + 1); centre(72, 1, BRIGHT, buf); centre(104, 1, MID, "BACK: APPS");
    lastIdx = idx; cachedMode = mode; uiDirty = false; return;
  }

  if (mode == M_UNIT || mode == M_RESIST || mode == M_SIMON || mode == M_BREATH) {
    if (mode == M_UNIT) {
      static const struct { const char *from, *to; float f, add; } U[] = {
        {"KM","MI",0.6214f,0},{"MI","KM",1.6093f,0},{"M","FT",3.2808f,0},{"CM","IN",0.3937f,0},
        {"KG","LB",2.2046f,0},{"LB","KG",0.4536f,0},{"G","OZ",0.03527f,0},{"C","F",1.8f,32},
        {"F","C",0.5556f,-17.7778f},{"L","GAL UK",0.21997f,0},{"MPH","KMH",1.6093f,0},{"MB","GB",0.0009766f,0}
      };
      frame("UNIT CONV"); char b[32]; snprintf(b, sizeof(b), "%d %s", unitVal, U[unitIdx].from); centre(36, 2, BRIGHT, b);
      float out = unitVal * U[unitIdx].f + U[unitIdx].add;
      if (U[unitIdx].from[0] == 'F') out = (unitVal - 32) * 0.5556f;
      snprintf(b, sizeof(b), "= %.3g %s", out, U[unitIdx].to); centre(66, 2, AMBER, b);
      centre(102, 1, MID, "L/R:VALUE CLK:UNIT"); centre(114, 1, MID, "BACK: APPS");
    } else if (mode == M_RESIST) {
      static const char *COLS[] = {"BLACK","BROWN","RED","ORANGE","YELLOW","GREEN","BLUE","VIOLET","GREY","WHITE"};
      static const uint16_t RGB565[] = {0x0000,0xA145,0xF800,0xFD20,0xFFE0,0x07E0,0x001F,0x801F,0x8410,0xFFFF};
      frame("RESISTOR"); gfx->drawRect(14, 44, 100, 26, MID); gfx->drawLine(2, 57, 14, 57, MID); gfx->drawLine(114, 57, 126, 57, MID);
      for (int i = 0; i < 4; i++) {
        int x = 26 + i * 20, ci = i < 3 ? resistBand[i] : 1;
        gfx->fillRect(x, 45, 10, 24, RGB565[ci]);
        if (i == resistSel) gfx->drawRect(x - 2, 42, 14, 30, AMBER);
      }
      double ohms = (resistBand[0] * 10 + resistBand[1]) * pow(10.0, resistBand[2]); char b[32];
      if (ohms >= 1000000) snprintf(b, sizeof(b), "%.3g Mohm 1%%", ohms / 1000000);
      else if (ohms >= 1000) snprintf(b, sizeof(b), "%.3g kohm 1%%", ohms / 1000);
      else snprintf(b, sizeof(b), "%.3g ohm 1%%", ohms);
      centre(80, 2, AMBER, b); centre(101, 1, MID, String("BAND: ") + COLS[resistBand[resistSel < 3 ? resistSel : 0]]); centre(114, 1, MID, "L/R:COL CLK:BAND");
    } else if (mode == M_SIMON) {
      if (simonPhase == 1 && now >= simonNextAt) {
        if (simonShow < simonLen) { simonLit = simonSeq[simonShow]; setRgb(simonLit == 0, simonLit == 1, simonLit == 2); digitalWrite(6, simonLit == 1 ? HIGH : LOW); simonShow++; simonNextAt = now + 450; }
        else if (simonLit >= 0) { simonLit = -1; allLedsOff(); simonNextAt = now + 250; }
        else { simonPhase = 2; simonPos = 0; }
      }
      frame("SIMON"); static const uint16_t SCOL[] = {WARN, BRIGHT, 0x001F};
      for (int i = 0; i < 3; i++) { int x = 14 + i * 36; if (simonLit == i) gfx->fillCircle(x + 14, 52, 14, SCOL[i]); else gfx->drawCircle(x + 14, 52, 14, SCOL[i]); }
      char b[32];
      if (simonPhase == 0) centre(88, 1, AMBER, "CLICK TO START");
      else if (simonPhase == 1) { snprintf(b, sizeof(b), "WATCH... LVL %d", simonLen); centre(88, 1, AMBER, b); }
      else if (simonPhase == 2) { snprintf(b, sizeof(b), "YOUR TURN %d/%d", simonPos, simonLen); centre(88, 1, BRIGHT, b); }
      else { snprintf(b, sizeof(b), "GAME OVER: %d", simonLen - 1); centre(88, 1, WARN, b); }
      centre(106, 1, MID, "RED=L GRN=CLK BLU=R"); centre(117, 1, MID, "BACK: APPS");
    } else {
      if (!breathStart) breathStart = now;
      uint32_t bt = (now - breathStart) % 16000; int ph = bt / 4000, sec = 4 - (bt % 4000) / 1000;
      static const char *PH[] = {"BREATHE IN","HOLD","BREATHE OUT","HOLD"};
      setRgb(ph == 2, ph == 0, ph == 1 || ph == 2); frame("BREATHING");
      int r = ph == 0 ? 8 + (bt % 4000) * 22 / 4000 : ph == 2 ? 30 - (bt % 4000) * 22 / 4000 : ph == 1 ? 30 : 8;
      gfx->drawCircle(64, 56, r, BRIGHT); gfx->drawCircle(64, 56, r > 2 ? r - 2 : r, MID);
      centre(92, 2, AMBER, PH[ph]); char b[8]; snprintf(b, sizeof(b), "%d", sec); centre(113, 1, MID, b);
    }
    cachedMode = mode; uiDirty = false; return;
  }

  if (!uiDirty && cachedMode == mode) return;
  char b[32];
  switch (mode) {
    case M_ALARM:
      frame("ALARM"); snprintf(b, sizeof(b), "%02d:%02d", alarmH, alarmM); centre(38, 3, BRIGHT, b);
      centre(76, 1, alarmOn ? AMBER : MID, alarmOn ? "STATE: ON" : "STATE: OFF");
      centre(94, 1, MID, "L:-15M  R:+15M"); centre(111, 1, MID, "CLK:TOGGLE BACK:EX"); break;
    case M_TIME:
      frame("TIME SYNC");
      centre(25, 1, BRIGHT, "WIFI:" + (savedSsid.length() ? savedSsid.substring(0, 14) : String("<NONE>")));
      centre(40, 1, AMBER, rfStatus); centre(55, 1, MID, autoNtp ? "AUTO BOOT: ON" : "AUTO BOOT: OFF");
      centre(72, 1, BRIGHT, "CLK:SYNC  L:-1H R:+1H"); centre(88, 1, MID, "OPTIONS->WIFI SCAN");
      snprintf(b, sizeof(b), "ADC %.0fmV CAL %.2f", smoothMv, battCal); centre(101, 1, CYAN, b);
      centre(113, 1, MID, "BACK: DIONOS"); break;
    case M_WIFI_SAVED:
      frame("SAVED WIFI"); if (!wifiCount) centre(52, 1, MID, "NONE SAVED");
      for (int i = 0; i < wifiCount; i++) {
        bool sel = i == wifiSavedCur; int y = 24 + i * 11;
        gfx->fillRect(8, y - 1, 112, 10, sel ? CARD : BG); if (sel) gfx->fillRect(8, y - 1, 3, 10, WARN);
        gfx->setTextSize(1); gfx->setTextColor(sel ? WARN : BRIGHT, sel ? CARD : BG); gfx->setCursor(15, y); gfx->print(wifiSsids[i].substring(0, 18));
      }
      centre(114, 1, MID, "CLK:DELETE BACK:EX"); break;
    case M_WIFI_PICK:
      frame("SELECT WIFI");
      if (scans.empty()) { centre(56, 1, WARN, "NO NETWORKS FOUND"); centre(98, 1, MID, "BACK: RETURN"); }
      else {
        int total = scans.size(), start = constrain(wifiCur - 2, 0, max(0, total - 5));
        for (int i = start, row = 0; i < min(total, start + 5); i++, row++) {
          int y = 26 + row * 16; String line = scans[i].label + " " + scans[i].rssi; bool sel = i == wifiCur;
          gfx->fillRect(8, y - 1, 112, 14, sel ? CARD : BG); if (sel) gfx->fillRect(8, y - 1, 3, 14, AMBER);
          gfx->setTextSize(1); gfx->setTextColor(sel ? AMBER : BRIGHT, sel ? CARD : BG); gfx->setCursor(15, y + 2); gfx->print(line);
        }
        drawScrollBar(122, 26, 78, start, total, 5); centre(113, 1, MID, "CLK:PASS  BACK:EX");
      }
      break;
    case M_WIFI_PASS: {
      frame("PASS ENTRY"); centre(24, 1, MID, selectedSsid.substring(0, 16)); gfx->drawRect(8, 38, 112, 16, MID);
      String tail = enteredPass.length() > 16 ? enteredPass.substring(enteredPass.length() - 16) : enteredPass;
      centre(42, 1, BRIGHT, tail.length() ? tail : "<EMPTY>");
      String tok = passCur == PASS_DEL ? "[DEL]" : passCur == PASS_OK ? "[OK / SAVE]" : PASS_CHARS[passCur] == ' ' ? "[SPACE]" : String("[ ") + PASS_CHARS[passCur] + " ]";
      centre(68, 2, AMBER, tok); centre(94, 1, BRIGHT, "HOLD L/R:FAST SCRL"); centre(109, 1, MID, "CLK:ADD  BACK:EX"); break;
    }
    case M_PHONE:
      frame("MUSIC"); centre(32, 1, bleConn ? CYAN : WARN, bleConn ? "LINKED" : "NO LINK");
      centre(54, 1, musPlaying ? BRIGHT : MID, (musTrack.length() ? musTrack : String("NO MUSIC")).substring(0, 20));
      centre(67, 1, MID, musArtist.substring(0, 20)); centre(86, 1, AMBER, musPlaying ? "PLAYING" : "PAUSED");
      centre(102, 1, MID, "CLK:PLAY L/R:TRK"); centre(114, 1, MID, "HOLD L/R:VOLUME"); break;
    case M_WIFI_DETAIL:
      frame("WIFI DETAIL");
      if (!scans.empty() && rfListCur < (int)scans.size()) {
        Scan &e = scans[rfListCur]; centre(27, 1, AMBER, e.full.substring(0, 20)); centre(42, 1, BRIGHT, e.bssid);
        snprintf(b, sizeof(b), "CH %d  RSSI %d", e.channel, e.rssi); centre(57, 1, BRIGHT, b);
        centre(72, 1, MID, encName(e.enc)); centre(85, 1, MID, macVendor(e.bssid));
        int bars = constrain((e.rssi + 90) / 10, 0, 5);
        for (int i = 0; i < 5; i++) gfx->fillRect(39 + i * 11, 105 - i * 3, 8, 6 + i * 3, i < bars ? BRIGHT : DIM);
      }
      centre(114, 1, MID, "CLK:RESCAN BACK:RET"); break;
    case M_SYS:
      frame("SYS INFO");
      snprintf(b, sizeof(b), "BAT: %d%% %.2fV", battPct(vbat), vbat); centre(25, 1, AMBER, b);
      snprintf(b, sizeof(b), "HEAP: %lu KB", (unsigned long)(ESP.getFreeHeap() / 1024)); centre(40, 1, BRIGHT, b);
      snprintf(b, sizeof(b), "RTC:%s BLE:%s", rtcOk ? "OK" : "NO", bleConn ? "LINK" : "SCAN"); centre(55, 1, MID, b);
      snprintf(b, sizeof(b), "CHG:%s USB:%s", digitalRead(CHRG_IN) == LOW ? "YES" : "NO", digitalRead(USB_DETECT) == HIGH ? "YES" : "NO"); centre(70, 1, BRIGHT, b);
      snprintf(b, sizeof(b), "UP:%luM PM:%s", (unsigned long)(millis() / 60000), pmOk ? "ON" : "OFF"); centre(85, 1, MID, b);
      {
        const char *rr = "?";
        switch (esp_reset_reason()) {
          case ESP_RST_POWERON: rr = "POWERON"; break; case ESP_RST_PANIC: rr = "PANIC"; break;
          case ESP_RST_INT_WDT: rr = "INT WDT"; break; case ESP_RST_TASK_WDT: rr = "TASK WDT"; break;
          case ESP_RST_WDT: rr = "WDT"; break; case ESP_RST_BROWNOUT: rr = "BROWNOUT"; break;
          case ESP_RST_SW: rr = "SOFTWARE"; break; case ESP_RST_DEEPSLEEP: rr = "DEEPSLEEP"; break; default: break;
        }
        snprintf(b, sizeof(b), "RST: %s", rr); centre(104, 1, WARN, b);
      }
      break;
    case M_RF_RUN:
      frame(RF[rfCur]); centre(25, 1, AMBER, rfStatus);
      if (rfCur == 3 || rfCur == 20) {
        int mx = 1; for (int ch = 1; ch <= 13; ch++) mx = max(mx, chanCount[ch]);
        for (int ch = 1; ch <= 13; ch++) {
          int x = 14 + (ch - 1) * 8, h = chanCount[ch] * 48 / mx; gfx->drawRect(x, 44, 6, 48, DIM);
          if (h) gfx->fillRect(x, 92 - h, 6, h, (ch == 1 || ch == 6 || ch == 11) ? AMBER : BRIGHT);
          gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(x + 1, 96); gfx->print(ch % 10);
        }
        centre(111, 1, MID, "AMBER=1/6/11");
      } else if (rfCur == 22) {
        snprintf(b, sizeof(b), "LAST WIFI: %d", lastWifi); centre(48, 1, BRIGHT, b);
        snprintf(b, sizeof(b), "LAST BLE : %d", lastBle); centre(66, 1, MID, b); centre(86, 1, BRIGHT, "CLK: BLE SCAN");
      } else if (scans.empty()) {
        centre(58, 1, MID, rfCur == 4 ? "NO OPEN PORTS" : rfCur == 5 ? "NONE FOUND" : "CLICK TO EXECUTE");
        if (gatewayStr.length()) centre(74, 1, MID, "GW " + gatewayStr);
      } else {
        int total = scans.size(), start = constrain(rfListCur - 2, 0, max(0, total - 5));
        for (int i = start, row = 0; i < min(total, start + 5); i++, row++) {
          String line = scans[i].label;
          if (rfCur == 0) line += " c" + String(scans[i].channel) + " " + scans[i].rssi;
          else if (rfCur == 1 || rfCur == 5 || rfCur == 7 || rfCur == 9 || rfCur == 10) line += " " + String(scans[i].rssi);
          else if (rfCur == 23 || rfCur == 24) line += " " + scans[i].bssid.substring(9);
          else if (rfCur == 25 || rfCur == 26) line += " " + String(encName(scans[i].enc));
          bool sel = i == rfListCur; int y = 40 + row * 14;
          gfx->fillRect(8, y - 1, 112, 12, sel ? CARD : BG); if (sel) gfx->fillRect(8, y - 1, 3, 12, AMBER);
          gfx->setTextSize(1); gfx->setTextColor(sel ? AMBER : BRIGHT, sel ? CARD : BG); gfx->setCursor(15, y + 1); gfx->print(line);
        }
        drawScrollBar(122, 40, 68, start, total, 5); if (gatewayStr.length()) centre(102, 1, MID, "GW " + gatewayStr);
      }
      if (rfCur != 3 && rfCur != 20) centre(114, 1, MID, "L/R:SCROLL BACK:RET"); break;
    default: break;
  }
  cachedMode = mode; uiDirty = false;
}

// ---------- buttons ----------
struct Btn { int pin; bool lastRaw = false, stable = false; uint32_t changedAt = 0, pressedAt = 0, lastRepeat = 0; };
static Btn bL{LEVER_L}, bR{LEVER_R}, bPush{LEVER_PUSH}, bBack{BTN_BACK};
static bool btnEdge(Btn &b, uint32_t now) {
  bool raw = digitalRead(b.pin) == HIGH;
  if (raw != b.lastRaw) { b.lastRaw = raw; b.changedAt = now; }
  if (now - b.changedAt >= 60 && raw != b.stable) { b.stable = raw; if (raw) { b.pressedAt = b.lastRepeat = now; return true; } }
  return false;
}
static bool btnRepeat(Btn &b, uint32_t now, bool &isRep) {
  if (btnEdge(b, now)) { isRep = false; return true; } if (!b.stable) return false;
  uint32_t held = now - b.pressedAt; if (held < 350) return false;
  uint32_t gap = held > 2200 ? 45 : held > 1500 ? 75 : held > 900 ? 120 : 220;
  if (now - b.lastRepeat >= gap) { b.lastRepeat = now; isRep = true; return true; } return false;
}
static void adjustAlarm(int delta) {
  int total = wrap(alarmH * 60 + alarmM + delta, 1440); alarmH = total / 60; alarmM = total % 60; alarmFiredDay = -1; savePrefs();
}

// ---------- LAN / WOL / AP AUDIT ----------
static String macStr(const eth_addr *m) { char b[18]; snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", m->addr[0], m->addr[1], m->addr[2], m->addr[3], m->addr[4], m->addr[5]); return String(b); }
static void collectArp() {
  for (int i = 0; i < ARP_TABLE_SIZE; i++) {
    ip4_addr_t *ip; netif *nif; eth_addr *mac; if (!etharp_get_entry(i, &ip, &nif, &mac) || !ip || !mac) continue;
    char ib[16]; snprintf(ib, sizeof(ib), "%d.%d.%d.%d", ip4_addr1(ip), ip4_addr2(ip), ip4_addr3(ip), ip4_addr4(ip));
    String ips = ib, ms = macStr(mac); bool dup = false; for (auto &e : scans) if (e.full == ips) dup = true;
    if (!dup && ips != WiFi.localIP().toString()) scans.push_back({ips, ips, 0, 0, ms, 0});
  }
}
static void runLanHosts(bool forWol) {
  vibroStop(); scans.clear(); rfListCur = 0; rfStatus = "JOINING WIFI..."; uiDirty = true; if (!joinWifi()) { uiDirty = true; return; }
  IPAddress me = WiFi.localIP(); rfStatus = "SWEEPING LAN..."; frame(forWol ? "WAKE ON LAN" : "LAN HOSTS"); centre(56, 1, AMBER, "SWEEPING..."); flushGfx();
  WiFiUDP udp; udp.begin(9);
  for (int base = 1; base < 255; base += 16) {
    for (int h = base; h < min(base + 16, 255); h++) { IPAddress t(me[0], me[1], me[2], h); udp.beginPacket(t, 9); udp.write((uint8_t)0); udp.endPacket(); }
    delay(250); collectArp();
  }
  udp.stop(); std::sort(scans.begin(), scans.end(), [](const Scan &a, const Scan &b) { return a.full.length() < b.full.length() || (a.full.length() == b.full.length() && a.full < b.full); });
  radioOff(); rfStatus = forWol ? "PICK HOST, CLICK=WAKE" : String("HOSTS: ") + (int)scans.size(); pulseVibro(45); uiDirty = true;
}
static void runWolSend() {
  if (scans.empty() || rfListCur >= (int)scans.size()) { runLanHosts(true); return; }
  String ms = scans[rfListCur].bssid; uint8_t mac[6]; for (int i = 0; i < 6; i++) mac[i] = strtol(ms.substring(i * 3, i * 3 + 2).c_str(), nullptr, 16);
  rfStatus = "JOINING WIFI..."; uiDirty = true; if (!joinWifi()) { uiDirty = true; return; }
  IPAddress me = WiFi.localIP(), bc(me[0], me[1], me[2], 255); uint8_t pkt[102]; memset(pkt, 0xFF, 6);
  for (int i = 0; i < 16; i++) memcpy(pkt + 6 + i * 6, mac, 6);
  WiFiUDP udp; udp.begin(9); for (int i = 0; i < 3; i++) { udp.beginPacket(bc, 9); udp.write(pkt, 102); udp.endPacket(); udp.beginPacket(bc, 7); udp.write(pkt, 102); udp.endPacket(); delay(100); }
  udp.stop(); radioOff(); rfStatus = "MAGIC PKT SENT x3"; pulseVibro(60); uiDirty = true;
}
static const char *encName(int e) {
  switch (e) { case WIFI_AUTH_OPEN: return "OPEN!"; case WIFI_AUTH_WEP: return "WEP!"; case WIFI_AUTH_WPA_PSK: return "WPA"; case WIFI_AUTH_WPA2_PSK: return "WPA2"; case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/2"; case WIFI_AUTH_WPA3_PSK: return "WPA3"; case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/3"; default: return "OTHER"; }
}
static int encScore(int e) {
  switch (e) { case WIFI_AUTH_OPEN: return 0; case WIFI_AUTH_WEP: return 1; case WIFI_AUTH_WPA_PSK: return 2; case WIFI_AUTH_WPA_WPA2_PSK: return 3; case WIFI_AUTH_WPA2_PSK: return 4; case WIFI_AUTH_WPA2_WPA3_PSK: return 5; case WIFI_AUTH_WPA3_PSK: return 6; default: return 3; }
}
static void scanAllAps() {
  scans.clear(); rfListCur = 0; if (bleInit) NimBLEDevice::getAdvertising()->stop(); WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true); lastWifi = max(n, 0);
  for (int i = 0; i < n; i++) { String ssid = WiFi.SSID(i); if (!ssid.length()) ssid = "<HIDDEN>"; scans.push_back({ssid.substring(0, 12), ssid, WiFi.RSSI(i), WiFi.channel(i), WiFi.BSSIDstr(i), (int)WiFi.encryptionType(i)}); }
  WiFi.scanDelete(); radioOff();
}
static void runApAudit() {
  vibroStop(); rfStatus = "AUDITING APS..."; uiDirty = true; scanAllAps();
  std::sort(scans.begin(), scans.end(), [](const Scan &a, const Scan &b) { return encScore(a.enc) < encScore(b.enc); });
  int weak = 0; for (auto &e : scans) if (encScore(e.enc) <= 1) weak++; if ((int)scans.size() > 16) scans.resize(16);
  rfStatus = String("WEAK APS: ") + weak; pulseVibro(weak ? 120 : 45); uiDirty = true;
}
static void runEvilTwin() {
  vibroStop(); rfStatus = "CHECKING TWINS..."; uiDirty = true; scanAllAps(); std::vector<Scan> hits;
  for (size_t i = 0; i < scans.size(); i++) for (size_t j = i + 1; j < scans.size(); j++) {
    if (scans[i].full != scans[j].full || scans[i].bssid == scans[j].bssid) continue;
    bool ours = false; for (int k = 0; k < wifiCount; k++) if (wifiSsids[k] == scans[i].full) ours = true;
    if (ours || scans[i].enc != scans[j].enc) { bool dup = false; for (auto &h : hits) if (h.full == scans[i].full) dup = true; if (!dup) hits.push_back({ours ? "YOUR SSID x2!" : "SEC MISMATCH", scans[i].full, scans[j].rssi, scans[j].channel, scans[j].bssid, scans[j].enc}); }
  }
  scans = hits; rfListCur = 0; rfStatus = scans.empty() ? "NO TWINS FOUND" : String("SUSPECT: ") + (int)scans.size(); pulseVibro(scans.empty() ? 45 : 200); uiDirty = true;
}
static void runRfTool() {
  if (rfCur == 0) runWifiScan(); else if (rfCur == 1 || rfCur == 22) runBleScan(); else if (rfCur == 2) { if (scans.empty()) runBleScan(); }
  else if (rfCur == 3) runChannelScan(); else if (rfCur == 4) runGatewayPorts(); else if (rfCur == 5) runTrackerScan();
  else if (rfCur == 6) runDeauthWatch(); else if (rfCur == 7) runWardrive(); else if (rfCur == 8) runHandshake();
  else if (rfCur == 9) runGattPick(); else if (rfCur == 10) runRogueAp(); else if (rfCur == 11) runArpWatch();
  else if (rfCur == 12) runBanners(); else if (rfCur == 13) runProbeSniff(); else if (rfCur == 14) runBeacon();
  else if (rfCur == 15) runPing(); else if (rfCur == 16) runDnsPick(); else if (rfCur == 17) runFinderPick();
  else if (rfCur == 18) runMdns(); else if (rfCur == 19) runIbeacon(); else if (rfCur == 20) runChanBusy();
  else if (rfCur == 21) runCaptive(); else if (rfCur == 23) runLanHosts(false); else if (rfCur == 24) runLanHosts(true);
  else if (rfCur == 25) runApAudit(); else if (rfCur == 26) runEvilTwin();
}
static void startWifiPick() { frame("SCANNING WIFI"); centre(56, 1, BRIGHT, "PLEASE WAIT..."); flushGfx(); runWifiScan(); wifiCur = 0; mode = M_WIFI_PICK; }

// ---------- setup / loop ----------
void setup() {
  ledcAttach(VIBRO, 5000, 8); ledcWrite(VIBRO, 0);
  ledcAttach(TFT_BL, 5000, 8); ledcWrite(TFT_BL, 255);
  for (int p : {LEVER_L, LEVER_R, LEVER_PUSH, BTN_BACK}) pinMode(p, INPUT_PULLDOWN);
  pinMode(CHRG_IN, INPUT_PULLUP); pinMode(USB_DETECT, INPUT_PULLDOWN);
  Serial.begin(115200);
  analogReadResolution(12); analogSetPinAttenuation(BAT_ADC, ADC_11db);
  loadPrefs(); applyTz(); backlight(false);
  Wire.begin(I2C_SDA, I2C_SCL); readRtc();
  pinMode(TFT_RST, OUTPUT); digitalWrite(TFT_RST, LOW); delay(120); digitalWrite(TFT_RST, HIGH); delay(240);
  bus->begin(8000000); canvas->begin(8000000);
  tft->displayOn(); tft->invertDisplay(true); gfxReady = true;

  playBootIntro();

  setupBle();
  { esp_pm_config_t pm = { .max_freq_mhz = 240, .min_freq_mhz = 40, .light_sleep_enable = true }; pmOk = esp_pm_configure(&pm) == ESP_OK; }
  if (autoNtp && savedSsid.length()) syncNtp(true);
  lastActivity = timerLast = swLast = modeEnterAt = millis();
  uiDirty = true; render(millis()); flushGfx();
}

static void ledUpdate(uint32_t now) {
  if (mode == M_LEDTEST || mode == M_FLASH || mode == M_SIMON || mode == M_BREATH) return;
  static uint32_t last = 0; static int lastState = -1; if (now - last < 100) return; last = now;
  bool charging = digitalRead(CHRG_IN) == LOW, usb = digitalRead(USB_DETECT) == HIGH && battVolts() > 4.10f;
  int pct = battPct(battVolts()); bool r = false, g = false, b = false, br = false; uint32_t ph = now % 2000;
  if (ringing || mode == M_CALL) { bool on = (now % 500) < 250; r = on; br = !on; }
  else if (now < ledNotifyUntil) { bool on = (now % 600) < 300; r = b = on; }
  else if (mode == M_RF_RUN) { g = b = (now % 800) < 400; br = true; }
  else if (charging) r = g = ph < 1200;
  else if (usb) g = true;
  else if (pct > 0 && pct <= 15 && (screenSleeping ? (now % 30000) < 200 : (now % 120000) < 10000)) br = screenSleeping ? true : (ph < 150 || (ph >= 300 && ph < 450));
  else if (timerRun || pomoRun || metroRun) r = g = b = (now % 1000) < 120;
  else if (musPlaying) g = b = ph < 1000;
  else if (screenSleeping && bleConn) b = (now % 4000) < 200;
  else if (screenSleeping && WiFi.status() == WL_CONNECTED) g = (now % 4000) < 200;
  else if (screenSleeping && pct > 15 && pct <= 30) br = (now % 4000) < 200;
  int state = (r ? 1 : 0) | (g ? 2 : 0) | (b ? 4 : 0) | (br ? 8 : 0);
  if (state == lastState) return; lastState = state; setRgb(r, g, b); digitalWrite(6, br ? HIGH : LOW);
}

void loop() {
  uint32_t now = millis();
  if (vibroOffAt && (int32_t)(now - vibroOffAt) >= 0) { vibroWrite(false); vibroOffAt = 0; }
  updateClocks(now);
  if (mode == M_ALERTS && alertsPage == 0 && !ringing && alertShownAt && (uint32_t)(now - alertShownAt) >= ALERT_AUTO_DISMISS_MS) {
    mode = M_WATCH; alertsPage = 0; lastScroll = -1; alertShownAt = 0; uiDirty = true;
  }
  ledUpdate(now);
  if (metroRun && mode == M_METRO && (int32_t)(now - metroNext) >= 0) { pulseVibro(35); metroNext = now + 60000 / metroBpm; }
  static uint32_t statusAt = 0; static bool wasConn = false;
  if (bleConn && (!wasConn || now - statusAt >= 300000)) {
    statusAt = now; float v = battVolts(); char m[64];
    snprintf(m, sizeof(m), "{\"t\":\"status\",\"bat\":%d,\"volt\":%.2f,\"chg\":%d}", battPct(v), v, digitalRead(CHRG_IN) == LOW ? 1 : 0); sendGb(m);
  }
  wasConn = bleConn;
  if (!batHistAt || now - batHistAt >= 600000) {
    batHistAt = now; if (batHistN < 48) batHist[batHistN++] = battPct(battVolts());
    else { memmove(batHist, batHist + 1, 47); batHist[47] = battPct(battVolts()); }
  }
  uint32_t timeout = AUTO_OFF[autoOffIdx];
  if (!ringing && !screenSleeping && timeout && now - lastActivity >= timeout) backlight(false);

  bool rep = false;
  for (int dir = 0; dir < 2; dir++) {
    Btn &b = dir == 0 ? bL : bR; int step = dir == 0 ? 1 : -1;
    if (!btnRepeat(b, now, rep)) continue;
    bool wasSleeping = wakeTouch(now); if (ringing) { stopRinging(); continue; } if (wasSleeping) continue;
    if (!rep) pulseVibro(20);
    switch (mode) {
      case M_MENU: menuCur = wrap(menuCur + step, countOf(MENU)); break;
      case M_CLOCKS: clockCur = wrap(clockCur + step, countOf(CLOCKS)); break;
      case M_RF_MENU: rfCur = wrap(rfCur + step, countOf(RF)); break;
      case M_OPTIONS: optCur = wrap(optCur + step, 11); break;
      case M_REPLY: replyCur = wrap(replyCur + step, countOf(REPLIES)); break;
      case M_ALERTS: alertsPage = wrap(alertsPage + step, 2); alertShownAt = now; break;
      case M_APPS: appCur = wrap(appCur + step, countOf(APPS)); break;
      case M_CALC: calcCur = wrap(calcCur - step, (int)strlen(CALC_KEYS)); break;
      case M_SUBNET: if (subnetStep < 4) subnetOct[subnetStep] = constrain(subnetOct[subnetStep] - step * (rep ? 10 : 1), 0, 255); else subnetCidr = constrain(subnetCidr - step, 0, 32); break;
      case M_UNIT: unitVal = constrain(unitVal - step * (rep ? 10 : 1), 0, 9999); break;
      case M_RESIST: resistBand[resistSel] = wrap(resistBand[resistSel] - step, resistSel == 2 ? 7 : 10); break;
      case M_SIMON:
        if (simonPhase == 2) {
          int sym = dir == 0 ? 0 : 2; simonLit = sym; setRgb(sym == 0, false, sym == 2);
          if (sym != simonSeq[simonPos]) { simonPhase = 3; pulseVibro(200); allLedsOff(); }
          else if (++simonPos >= simonLen) { if (simonLen < 32) simonSeq[simonLen++] = esp_random() % 3; simonPhase = 1; simonShow = 0; simonLit = -1; simonNextAt = now + 700; pulseVibro(50); allLedsOff(); }
        }
        break;
      case M_HEX: hexVal = constrain(hexVal - step * (rep ? 16 : 1), 0, 65535); break;
      case M_METRO: metroBpm = constrain(metroBpm - step * (rep ? 5 : 1), 30, 240); break;
      case M_MORSE: if (morseQuiz) morseGuess = wrap(morseGuess + step, 26); else morseLetter = wrap(morseLetter + step, 26); break;
      case M_PHONE: sendGb(rep ? (step > 0 ? "{\"t\":\"music\",\"n\":\"volumedown\"}" : "{\"t\":\"music\",\"n\":\"volumeup\"}") : (step > 0 ? "{\"t\":\"music\",\"n\":\"next\"}" : "{\"t\":\"music\",\"n\":\"previous\"}")); break;
      case M_TIMER: if (!timerRun) { timerSetMin = constrain(timerSetMin - step * (rep ? 5 : 1), 1, 180); timerRemain = (uint32_t)timerSetMin * 60000UL; savePrefs(); } break;
      case M_STOPWATCH: if (!swRun) swElapsed = swLap = 0; break;
      case M_ALARM: adjustAlarm(-step * (rep ? 60 : 15)); break;
      case M_TIME: { time_t s = time(nullptr); if (s >= 1700000000) { s -= step * 3600; timeval tv{s, 0}; settimeofday(&tv, nullptr); applyTz(); rfStatus = writeRtc(s) ? (step > 0 ? "TRIM -1H RTC" : "TRIM +1H RTC") : "TRIMMED"; } } break;
      case M_WIFI_PICK: if (!scans.empty()) wifiCur = wrap(wifiCur + step, scans.size()); break;
      case M_RF_RUN: if (!scans.empty()) rfListCur = wrap(rfListCur + step, scans.size()); break;
      case M_WIFI_PASS: passCur = wrap(passCur + step, PASS_TOTAL); break;
      case M_WIFI_SAVED: if (wifiCount) wifiSavedCur = wrap(wifiSavedCur + step, wifiCount); break;
      default: if (!rep && mode == M_WATCH && dir == 0) mode = M_MENU; break;
    }
    uiDirty = true;
  }

  if (btnEdge(bPush, now)) {
    bool wasSleeping = wakeTouch(now); if (ringing) stopRinging();
    else if (!wasSleeping) {
      pulseVibro(30);
      switch (mode) {
        case M_WATCH: mode = M_MENU; break;
        case M_MENU: {
          static const Mode dest[] = {M_CLOCKS,M_PHONE,M_APPS,M_TIME,M_SYS,M_RF_MENU,M_ALERTS,M_WATCH,M_OPTIONS};
          if (menuCur == 7) { sendGb("{\"t\":\"findPhone\",\"n\":true}"); pulseVibro(120); }
          mode = dest[menuCur];
          if (mode == M_RF_MENU) rfJumpDescOnEnter = true;
          if (mode == M_ALERTS) { alertsPage = 0; alertShownAt = now; }
          break;
        }
        case M_CLOCKS: mode = clockCur == 0 ? M_TIMER : clockCur == 1 ? M_STOPWATCH : M_ALARM; break;
        case M_TIMER: if (!timerRemain) timerRemain = (uint32_t)timerSetMin * 60000UL; timerRun = !timerRun; timerLast = now; break;
        case M_STOPWATCH: if (!swRun) { swRun = true; swLast = now; } else { swLap = swElapsed; swRun = false; } break;
        case M_ALARM: alarmOn = !alarmOn; alarmFiredDay = -1; savePrefs(); break;
        case M_TIME: if (savedSsid.length()) syncNtp(true); else startWifiPick(); break;
        case M_WIFI_PICK: if (!scans.empty()) { selectedSsid = scans[wifiCur].full; enteredPass = ""; passCur = 0; mode = M_WIFI_PASS; } break;
        case M_WIFI_PASS: if (passCur == PASS_DEL) { if (enteredPass.length()) enteredPass.remove(enteredPass.length() - 1); } else if (passCur == PASS_OK) { rememberWifi(selectedSsid, enteredPass); syncNtp(true); mode = M_TIME; } else enteredPass += PASS_CHARS[passCur]; break;
        case M_RF_MENU: rfHoverCur = -1; mode = M_RF_RUN; runRfTool(); break;
        case M_RF_RUN:
          if (rfCur == 0 && !scans.empty()) mode = M_WIFI_DETAIL;
          else if (rfCur == 9 && !scans.empty() && !gattStage) runGattBrowse(scans[rfListCur].bssid);
          else if (rfCur == 9 && gattStage) runGattRead();
          else if (rfCur == 12 && !scans.empty()) rfStatus = scans[rfListCur].full.substring(0, 20);
          else if (rfCur == 16 && !scans.empty()) runDnsLookup();
          else if (rfCur == 24 && !scans.empty()) runWolSend();
          else if (rfCur == 17 && !scans.empty() && !finderStage) runFinder(scans[rfListCur].bssid, scans[rfListCur].full);
          else runRfTool(); break;
        case M_WIFI_DETAIL: runWifiScan(); mode = M_WIFI_DETAIL; break;
        case M_APPS: {
          static const Mode adest[] = {M_CALC,M_SUBNET,M_HEX,M_FLASH,M_QR,M_POMO,M_AGENDA,M_APPS,M_BATGRAPH,M_TOTP,M_PASSGEN,M_DICE,M_METRO,M_MORSE,M_MOON,M_NAV,M_LEDTEST,M_UNIT,M_RESIST,M_SIMON,M_BREATH};
          if (appCur == 3) backlight(true);
          if (appCur == 7) { sendGb("{\"t\":\"intent\",\"target\":\"activity\",\"action\":\"android.media.action.IMAGE_CAPTURE\",\"flags\":[\"FLAG_ACTIVITY_NEW_TASK\"]}"); pulseVibro(60); }
          if (appCur == 19) { simonPhase = 0; simonLit = -1; }
          if (appCur == 20) breathStart = 0;
          mode = adest[appCur]; break;
        }
        case M_CALC: { char k = CALC_KEYS[calcCur]; if (k == 'C') { calcExpr = calcResult = ""; } else if (k == '<') { if (calcExpr.length()) calcExpr.remove(calcExpr.length() - 1); } else if (k == '=') { double r = calcEval(calcExpr); char rb[24]; snprintf(rb, sizeof(rb), "%g", r); calcResult = calcExpr = rb; } else calcExpr += k; break; }
        case M_UNIT: unitIdx = wrap(unitIdx + 1, 12); break;
        case M_RESIST: resistSel = wrap(resistSel + 1, 3); break;
        case M_SIMON:
          if (simonPhase == 0 || simonPhase == 3) { simonLen = 1; simonSeq[0] = esp_random() % 3; simonPhase = 1; simonShow = 0; simonLit = -1; simonNextAt = now + 500; }
          else if (simonPhase == 2) { simonLit = 1; setRgb(false, true, false); digitalWrite(6, HIGH); if (1 != simonSeq[simonPos]) { simonPhase = 3; pulseVibro(200); allLedsOff(); } else if (++simonPos >= simonLen) { if (simonLen < 32) simonSeq[simonLen++] = esp_random() % 3; simonPhase = 1; simonShow = 0; simonLit = -1; simonNextAt = now + 700; pulseVibro(50); allLedsOff(); } }
          break;
        case M_SUBNET: subnetStep = wrap(subnetStep + 1, 5); break;
        case M_POMO: pomoRun = !pomoRun; pomoLast = millis(); break;
        case M_CALL: sendGb("{\"t\":\"call\",\"n\":\"ACCEPT\"}"); mode = M_WATCH; break;
        case M_PASSGEN: { static const char *CS = "ABCDEFGHJKLMNPQRSTUVWXYZabcdefghijkmnpqrstuvwxyz23456789!@#$%"; genPass = ""; for (int i = 0; i < 20; i++) genPass += CS[esp_random() % strlen(CS)]; break; }
        case M_DICE: diceVal = 1 + esp_random() % 6; coinVal = esp_random() % 2; pulseVibro(40); break;
        case M_METRO: metroRun = !metroRun; metroNext = millis(); break;
        case M_MORSE: {
          static const char *MORSE[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--","-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."};
          auto buzzCode = [&](const char *p) { for (; *p; p++) { vibroWrite(true); delay(*p == '-' ? 300 : 100); vibroWrite(false); delay(120); } };
          if (!morseQuiz) { buzzCode(MORSE[morseLetter]); morseQuiz = true; morseLetter = esp_random() % 26; buzzCode(MORSE[morseLetter]); }
          else { if (morseGuess == morseLetter) { pulseVibro(60); delay(80); pulseVibro(60); } else pulseVibro(200); morseQuiz = false; }
          break;
        }
        case M_ALERTS: if (alertsPage == 0) { replyCur = 0; mode = M_REPLY; } else alertsPage = 0; break;
        case M_REPLY:
          if (replyCur == 5 || !alertReply) sendGb(String("{\"t\":\"notify\",\"id\":") + alertId + ",\"n\":\"DISMISS\"}");
          else sendGb(String("{\"t\":\"notify\",\"id\":") + alertId + ",\"n\":\"REPLY\",\"msg\":\"" + REPLIES[replyCur] + "\"}");
          pulseVibro(60); mode = M_WATCH; break;
        case M_PHONE: sendGb(musPlaying ? "{\"t\":\"music\",\"n\":\"pause\"}" : "{\"t\":\"music\",\"n\":\"play\"}"); musPlaying = !musPlaying; break;
        case M_WIFI_SAVED:
          if (wifiCount) {
            for (int i = wifiSavedCur; i < wifiCount - 1; i++) { wifiSsids[i] = wifiSsids[i+1]; wifiPasses[i] = wifiPasses[i+1]; }
            wifiCount--; wifiSsids[wifiCount] = wifiPasses[wifiCount] = "";
            if (wifiSavedCur >= wifiCount) wifiSavedCur = max(0, wifiCount - 1);
            savedSsid = wifiCount ? wifiSsids[0] : ""; savedPass = wifiCount ? wifiPasses[0] : ""; savePrefs(); pulseVibro(80);
          }
          break;
        case M_OPTIONS:
          if (optCur == 0) startWifiPick(); else if (optCur == 1) { wifiSavedCur = 0; mode = M_WIFI_SAVED; }
          else if (optCur == 2) { autoNtp = !autoNtp; savePrefs(); } else if (optCur == 3) { vibOn = !vibOn; savePrefs(); pulseVibro(45); }
          else if (optCur == 4) { vibStr = wrap(vibStr + 1, 3); vibOn = true; savePrefs(); pulseVibro(150); }
          else if (optCur == 5) { brightIdx = wrap(brightIdx + 1, 4); savePrefs(); backlight(true); }
          else if (optCur == 6) { autoOffIdx = wrap(autoOffIdx + 1, 4); savePrefs(); }
          else if (optCur == 7) { battCal += 0.05f; if (battCal > 5.50f) battCal = 4.00f; savePrefs(); }
          else if (optCur == 8) { runGitHubOta(); }
          else if (optCur == 9) { pulseVibro(60); delay(80); ESP.restart(); }
          else { pulseVibro(80); delay(100); vibroWrite(false); backlight(false); mode = M_WATCH; }
          break;
        default: break;
      }
      uiDirty = true;
    }
  }

  if (btnEdge(bBack, now)) {
    bool wasSleeping = wakeTouch(now); if (ringing) stopRinging();
    else if (!wasSleeping) {
      pulseVibro(20);
      if (mode == M_TIMER && !timerRun && timerRemain != (uint32_t)timerSetMin * 60000UL) timerRemain = (uint32_t)timerSetMin * 60000UL;
      else if (mode == M_TIMER || mode == M_STOPWATCH || mode == M_ALARM) mode = M_CLOCKS;
      else if (mode == M_CLOCKS) mode = M_MENU; else if (mode == M_WIFI_PASS) mode = M_WIFI_PICK;
      else if (mode == M_WIFI_PICK || mode == M_WIFI_SAVED) mode = M_OPTIONS;
      else if (mode == M_REPLY) { mode = M_ALERTS; alertShownAt = now; }
      else if (mode == M_FLASH) { backlight(true); mode = M_APPS; }
      else if (mode == M_CALL) { sendGb("{\"t\":\"call\",\"n\":\"REJECT\"}"); mode = M_WATCH; }
      else if (mode == M_CALC || mode == M_SUBNET || mode == M_HEX || mode == M_QR || mode == M_POMO || mode == M_AGENDA ||
               mode == M_BATGRAPH || mode == M_TOTP || mode == M_PASSGEN || mode == M_DICE || mode == M_METRO || mode == M_MORSE ||
               mode == M_MOON || mode == M_NAV || mode == M_LEDTEST || mode == M_UNIT || mode == M_RESIST || mode == M_SIMON || mode == M_BREATH) {
        metroRun = false; allLedsOff(); morseQuiz = false; mode = M_APPS;
      } else if (mode == M_APPS) mode = M_MENU; else if (mode == M_WIFI_DETAIL) mode = M_RF_RUN;
      else if (mode == M_RF_RUN) { mode = M_RF_MENU; rfJumpDescOnEnter = true; setLeds(0); }
      else mode = mode != M_WATCH ? M_WATCH : M_MENU;
      uiDirty = true;
    }
  }
  if (bBack.stable && now - bBack.pressedAt >= 1500) {
    pulseVibro(80); delay(100); vibroWrite(false); backlight(false); mode = M_WATCH; uiDirty = true; bBack.pressedAt = now;
  }

  if (now - lastTick >= 90) { render(now); lastTick = now; flushIfDirty(); }
  if (screenSleeping && !bleConn && !ringing && !metroRun && !vibroOffAt) {
    if (!advStoppedForSleep) {
      if (bleInit) NimBLEDevice::getAdvertising()->stop();
      if (WiFi.getMode() != WIFI_OFF) { WiFi.disconnect(true); WiFi.mode(WIFI_OFF); }
      advStoppedForSleep = true;
    }
    for (int p : {LEVER_L, LEVER_R, LEVER_PUSH, BTN_BACK}) gpio_wakeup_enable((gpio_num_t)p, GPIO_INTR_HIGH_LEVEL);
    esp_sleep_enable_gpio_wakeup(); esp_sleep_enable_timer_wakeup(400000);
    Serial.flush(); esp_light_sleep_start();
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO); esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
    sleepSlices++;
  } else {
    if (advStoppedForSleep && bleInit && !bleConn && !screenSleeping) { NimBLEDevice::getAdvertising()->start(); advStoppedForSleep = false; }
    delay(screenSleeping ? 50 : 10);
  }
}
