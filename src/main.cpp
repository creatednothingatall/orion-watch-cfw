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
static const char *OTA_URL =
  "https://github.com/creatednothingatall/orion-watch-cfw/releases/latest/download/firmware.bin";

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
  frame("GITHUB OTA"); centre(42, 1, AMBER, "CONNECTING..."); centre(62, 1, MID, "KEEP POWER ON"); flushGfx();
  if (!joinWifi()) { rfStatus = "OTA WIFI FAIL"; uiDirty = true; return; }

  NetworkClientSecure client;
  client.setInsecure();
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS); // required for GitHub Releases 302 redirects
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
  gfx->setTextSize(2); gfx->setTextColor(AMBER, BG); gfx->setCursor(66, y); gfx->print(
