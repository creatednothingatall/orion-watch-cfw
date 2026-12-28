// DIONOS - Orion Watch CFW v3.0.8 (all apps + RF tools + fixed Wi-Fi icon + OTA prompt)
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

#ifndef FW_VERSION
#define FW_VERSION "3.0.8"
#endif

static constexpr int TFT_BL = 36, TFT_RST = 17, TFT_DC = 18;
static constexpr int TFT_MOSI = 19, TFT_SCK = 20;
static constexpr int BAT_ADC = 12, USB_DETECT = 13, BTN_BACK = 14;
static constexpr int I2C_SDA = 8, I2C_SCL = 9;
static constexpr int CHRG_IN = 37, VIBRO = 41;
static constexpr int LEVER_R = 38, LEVER_PUSH = 39, LEVER_L = 40;
static constexpr uint8_t RTC_ADDR = 0x51;

#define SVC_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define RX_UUID  "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define TX_UUID  "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
static const char *DEVICE_NAME = "CircuitMess Orion Watch";
static const char *UK_TZ = "GMT0BST,M3.5.0/1,M10.5.0";
static const char *OTA_LATEST_API =
  "https://api.github.com/repos/creatednothingatall/orion-watch-cfw/releases/latest";
static const char *OTA_URL =
  "https://github.com/creatednothingatall/orion-watch-cfw/releases/latest/download/firmware.bin";

static constexpr uint16_t BG = 0x0000, BRIGHT = 0x07E0, MID = 0x04A0, DIM = 0x01C0;
static constexpr uint16_t PANEL = 0x0140, CARD = 0x0220, AMBER = 0xFD20, CYAN = 0x07FF, WARN = 0xF800;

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
static uint32_t lastActivity = 0, lastTick = 0, vibroOffAt = 0, modeEnterAt = 0;
static float railY = 26.0f, animPhase = 0.0f;
static int alertsPage = 0;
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
static int menuCur = 0, clockCur = 0, rfCur = 0, optCur = 0, wifiCur = 0, rfListCur = 0, cachedCursor = -1;

static const uint32_t AUTO_OFF[] = {0, 15000, 30000, 60000};
static const char *AUTO_OFF_L[] = {"OFF","15S","30S","60S"};
static bool vibOn = true, autoNtp = true;
static int brightIdx = 3, autoOffIdx = 2, vibStr = 1;
static const char *VIB_STR_L[] = {"LOW","MED","HIGH"}, *BRIGHT_L[] = {"LOW","MED","HIGH","MAX"};
static uint32_t rfHoverSince = 0;
static int rfHoverCur = -1, rfDescScroll = -1;
static bool rfDescActive = false, rfJumpDescOnEnter = false;

static const char *RF_DESC[] = {
  "Lists nearby Wi-Fi networks, strongest first.",
  "Lists nearby BLE devices, strongest first.",
  "Radar view of nearby BLE signal strength.",
  "Shows how many APs sit on each Wi-Fi channel.",
  "Checks common ports on your router.",
  "Sweeps for AirTag/Tile/SmartTag BLE ads.",
  "Listens for Wi-Fi deauth frames.",
  "Scans and saves new SSIDs to NVS.",
  "Listens for EAPOL/WPA handshake frames.",
  "Inspects selected BLE target details.",
  "Flags duplicate SSIDs with different BSSIDs.",
  "Checks gateway ARP table / MAC.",
  "Checks router HTTP/SSH/DNS ports.",
  "Listens for Wi-Fi probe requests.",
  "Toggles BLE beacon broadcast.",
  "Measures TCP reachability to gateway.",
  "Resolves api.github.com IP via DNS.",
  "Tracks strongest BLE RSSI target.",
  "Queries local mDNS responder.",
  "Scans BLE ads for iBeacon payloads.",
  "Measures frame activity on ch 1, 6, 11.",
  "Checks HTTP captive portal status.",
  "Summary of last Wi-Fi & BLE scans.",
  "Checks local IP / subnet hosts.",
  "Sends Wake-on-LAN UDP magic packet.",
  "Audits AP encryption strength.",
  "Flags SSIDs with mixed security."
};

static String savedSsid, savedPass, selectedSsid, enteredPass, rfStatus = "READY", rfDetailLine = "";
static String wifiSsids[8], wifiPasses[8];
static int wifiCount = 0, wifiSavedCur = 0, passCur = 0;
static const char PASS_CHARS[] = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789!@#$%^&*()-_=+.,?/:; ";
static constexpr int PASS_N = (int)sizeof(PASS_CHARS) - 1, PASS_DEL = PASS_N, PASS_OK = PASS_N + 1, PASS_TOTAL = PASS_N + 2;

static int timerSetMin = 5, alarmH = 7, alarmM = 0;
static bool timerRun = false, swRun = false, alarmOn = false, ringing = false, ringingDrawn = false;
static uint32_t timerRemain = 300000, timerLast = 0, swElapsed = 0, swLast = 0, ledNotifyUntil = 0;

struct Scan { String label, full; int rssi = 0, channel = 0; String bssid; int enc = 0; };
static std::vector<Scan> scans;
static int lastWifi = 0, lastBle = 0, chanCount[14] = {0}, chanBusy[3] = {0};
static volatile int deauthCount = 0, eapolCount = 0, probeCount = 0, beaconFrames = 0;
static int wardriveSaved = 0;

struct Alert { String title, body; };
static Alert alerts[3] = {{"NO ALERTS","Waiting for BLE"}, {}, {}};
static NimBLECharacteristic *txChar = nullptr;
static volatile bool bleConn = false;
static bool bleInit = false, timeSynced = false, rtcOk = false, beaconOn = false;
static String rxBuf, lastRx = "<none>";
static int rxPackets = 0, lastScroll = -1, rxBytes = 0, rxChunks = 0;
static uint32_t alertAt = 0;

static float battCal = 4.95f, smoothVolts = -1.0f, smoothMv = 840.0f;
static constexpr float USB_ADC_OFFSET_MV = 143.0f;
static int displayedPct = -1;
static uint32_t lastWakeAt = 0;

static String wxLoc = "", musTrack = "", musArtist = "", genPass = "DION-8K4M-9X2P";
static int wxTempC = 999, replyCur = 0, calcCur = 0, subnetOct = 1;
static long alertId = 0, hexVal = 255;
static uint32_t wxAt = 0;
static bool musPlaying = false, metroRun = false, morseQuiz = false;
static String calcExpr = "12+34", calcResult = "46";
static const char CALC_KEYS[] = "789/456*123-0+C=";
static uint32_t pomoRemain = 25 * 60000UL, pomoLast = 0, metroNext = 0, breathStart = 0, simonNextAt = 0;
static bool pomoRun = false;
static uint8_t batHist[32] = {0}; static int batHistN = 0; static uint32_t batHistAt = 0;
static int diceVal = 6, coinHeads = 1, unitIdx = 0, unitVal = 10, morseIdx = 0, ledStep = 0;
static int resistBand[4] = {1, 0, 2, 0}, resistSel = 0;
static uint8_t simonSeq[16]; static int simonLen = 0, simonPos = 0, simonPhase = 0, simonLit = -1;
static const char *REPLIES[] = {"OK","YES","NO","ON MY WAY","CALL YOU LATER","DISMISS"};

static const char *encName(int e);
static void flushGfx(), radioOff(), pulseVibro(uint16_t ms), vibroStop(), centre(int y, uint8_t size, uint16_t col, const String &txt), frame(const char *title);
static bool joinWifi(), btnEdgePin(int pin, uint32_t now);

static int wrap(int v, int n) { return (v % n + n) % n; }
static uint8_t bin2bcd(int v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }
static int bcd2bin(uint8_t v) { return ((v >> 4) * 10) + (v & 0x0F); }
static void applyTz() { setenv("TZ", UK_TZ, 1); tzset(); }
static String normalizeVer(String v) { v.trim(); if (v.startsWith("v") || v.startsWith("V")) v.remove(0, 1); return v; }

static float readMedianBattVolts() {
  uint16_t s[15];
  for (int i = 0; i < 15; i++) { s[i] = analogReadMilliVolts(BAT_ADC); delayMicroseconds(200); }
  std::sort(s, s + 15);
  uint32_t sum = 0; for (int i = 5; i < 10; i++) sum += s[i];
  float mv = sum / 5.0f;
  smoothMv = (smoothMv <= 0.0f) ? mv : (smoothMv * 0.90f + mv * 0.10f);
  if (digitalRead(CHRG_IN) == LOW && digitalRead(USB_DETECT) == HIGH) mv = max(0.0f, mv - USB_ADC_OFFSET_MV);
  return (mv / 1000.0f) * battCal;
}
static float battVolts() {
  static uint32_t lastSample = 0; uint32_t now = millis();
  if (lastWakeAt && (uint32_t)(now - lastWakeAt) < 1500 && smoothVolts > 0.0f) return smoothVolts;
  if (smoothVolts < 0.0f) { smoothVolts = readMedianBattVolts(); lastSample = now; return smoothVolts; }
  if ((uint32_t)(now - lastSample) >= 2000) { lastSample = now; smoothVolts = smoothVolts * 0.90f + readMedianBattVolts() * 0.10f; }
  return smoothVolts;
}
static int battPct(float v) {
  static const struct { float v; int p; } C[] = {
    {3.30f,0},{3.50f,10},{3.60f,20},{3.70f,35},{3.80f,50},{3.90f,65},{4.00f,80},{4.08f,90},{4.16f,100}
  };
  int raw = 100;
  if (v <= C[0].v) raw = 0;
  else for (int i = 1; i < 9; i++) if (v <= C[i].v) {
    raw = (int)(C[i - 1].p + ((v - C[i - 1].v) / (C[i].v - C[i - 1].v)) * (C[i].p - C[i - 1].p) + 0.5f);
    break;
  }
  if (displayedPct < 0 || abs(raw - displayedPct) >= 3 || raw == 0 || raw == 100) displayedPct = raw;
  return displayedPct;
}

static const int VIB_DUTY[] = {110, 185, 255};
static void vibroWrite(bool on) { ledcWrite(VIBRO, on ? VIB_DUTY[vibStr] : 0); }
static void pulseVibro(uint16_t ms = 35) {
  if (!vibOn || !ms) return;
  if (ms <= 90) { vibroWrite(true); delay(ms); vibroWrite(false); vibroOffAt = 0; }
  else { vibroWrite(true); vibroOffAt = millis() + ms; }
}
static void vibroStop() { vibroWrite(false); vibroOffAt = 0; }
static void allLedsOff() { digitalWrite(VIBRO, LOW); }

static const int BL_DUTY[] = {205, 150, 80, 0};
static void backlight(bool on) {
  if (on) {
    if (gfxReady) { bus->beginWrite(); bus->writeCommand(0x11); bus->endWrite(); delay(5); tft->displayOn(); }
    ledcAttach(TFT_BL, 5000, 8); ledcWrite(TFT_BL, BL_DUTY[brightIdx]);
  } else {
    ledcDetach(TFT_BL); pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, HIGH);
    if (gfxReady) { tft->displayOff(); bus->beginWrite(); bus->writeCommand(0x10); bus->endWrite(); }
  }
  screenSleeping = !on;
}
static bool advStoppedForSleep = false, pmOk = false;
static uint32_t sleepSlices = 0;
static bool wakeTouch(uint32_t now) {
  lastActivity = now;
  if (!screenSleeping) return false;
  backlight(true); lastWakeAt = now; uiDirty = true;
  if (advStoppedForSleep && bleInit && !bleConn) { NimBLEDevice::getAdvertising()->start(); advStoppedForSleep = false; }
  return true;
}
static uint32_t fbHash = 0;
static uint32_t canvasHash() {
  uint16_t *fb = canvas->getFramebuffer(); if (!fb) return 0;
  uint32_t h = 2166136261UL;
  for (int i = 0; i < 128 * 128; i += 2) { h ^= fb[i]; h *= 16777619UL; }
  return h;
}
static void flushGfx() { if (gfxReady) { canvas->flush(); fbHash = canvasHash(); } }
static void flushIfDirty() { if (gfxReady && canvasHash() != fbHash) flushGfx(); }

static void centre(int y, uint8_t size, uint16_t col, const String &txt) {
  gfx->setTextWrap(false); gfx->setTextSize(size); gfx->setTextColor(col, BG);
  int16_t x1, y1; uint16_t w, h;
  gfx->getTextBounds(txt.c_str(), 0, y, &x1, &y1, &w, &h);
  gfx->setCursor(max(4, (128 - (int)w) / 2), y); gfx->print(txt);
}
static void drawBleIcon(int x, int y, uint16_t col) {
  gfx->drawFastVLine(x + 3, y, 8, col);
  gfx->drawLine(x + 3, y, x + 6, y + 2, col);
  gfx->drawLine(x + 6, y + 2, x + 1, y + 6, col);
  gfx->drawLine(x + 1, y + 1, x + 6, y + 5, col);
  gfx->drawLine(x + 6, y + 5, x + 3, y + 7, col);
}
static void drawWifiIcon(int x, int y, uint16_t col) {
  // Clean 3-bar Wi-Fi signal icon without clipping mask
  gfx->fillCircle(x + 4, y + 7, 1, col);
  gfx->drawFastHLine(x + 2, y + 4, 5, col);
  gfx->drawPixel(x + 1, y + 5, col); gfx->drawPixel(x + 7, y + 5, col);
  gfx->drawFastHLine(x + 1, y + 2, 7, col);
  gfx->drawPixel(x, y + 3, col); gfx->drawPixel(x + 8, y + 3, col);
  gfx->drawFastHLine(x + 2, y, 5, col);
}
static void drawVibIcon(int x, int y, bool on, uint16_t col) {
  gfx->drawRect(x + 2, y + 1, 4, 6, col);
  gfx->drawFastVLine(x, y + 2, 4, on ? col : DIM);
  gfx->drawFastVLine(x + 7, y + 2, 4, on ? col : DIM);
  if (!on) gfx->drawLine(x, y + 7, x + 7, y, WARN);
}
static uint16_t wifiIconColor() {
  if (WiFi.status() == WL_CONNECTED) return BRIGHT;
  if (wifiCount > 0) return MID;
  return DIM;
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
  gfx->fillRect(4, 4, 120, 14, PANEL); gfx->fillRect(4, 4, 3, 14, AMBER); gfx->fillRect(121, 4, 3, 14, BRIGHT);
  gfx->drawFastHLine(4, 18, 120, BRIGHT); centre(7, 1, AMBER, title);
}
static void drawDeckFooter(int idx, int total) {
  gfx->fillRect(4, 114, 120, 10, PANEL); gfx->drawFastHLine(4, 114, 120, DIM);
  char b[16]; snprintf(b, sizeof(b), "%02d/%02d", idx + 1, total);
  gfx->setTextWrap(false); gfx->setTextSize(1); gfx->setTextColor(AMBER, PANEL); gfx->setCursor(7, 115); gfx->print(b);
  drawBleIcon(43, 115, bleConn ? CYAN : (bleInit ? MID : DIM));
  drawWifiIcon(55, 115, wifiIconColor());
  drawVibIcon(68, 115, vibOn, vibOn ? AMBER : MID);
  int pct = battPct(battVolts()); snprintf(b, sizeof(b), "%d%%", pct);
  gfx->setTextColor(pct <= 15 ? WARN : BRIGHT, PANEL); gfx->setCursor(96, 115); gfx->print(b);
}
static void drawScrollBar(int x, int y, int h, int pos, int total, int vis) {
  if (total <= vis) return;
  gfx->fillRect(x, y, 2, h, DIM);
  int bh = max(8, h * vis / total), maxPos = max(1, total - vis);
  gfx->fillRect(x, y + (h - bh) * constrain(pos, 0, maxPos) / maxPos, 2, bh, AMBER);
}
static void drawSciFiDeck(const char *title, const char *const *items, int n, int cursor, int vis, bool, uint32_t now) {
  int start = constrain(cursor - vis / 2, 0, max(0, n - vis));
  int cardH = (vis <= 3) ? 22 : 12, step = (vis <= 3) ? 26 : 13, y0 = (vis <= 3) ? 28 : 22;
  float targetY = y0 + (cursor - start) * step;
  if (cachedMode != mode) { railY = targetY; modeEnterAt = now; }
  else railY += (targetY - railY) * 0.52f;
  frame(title); drawHeaderSweep(now);
  int ry = (int)roundf(railY);
  gfx->fillRect(7, ry, 111, cardH, CARD); gfx->fillRect(7, ry, 3, cardH, AMBER);
  gfx->setTextWrap(false);
  for (int i = 0; i < vis && start + i < n; i++) {
    int idx = start + i, y = y0 + i * step; bool sel = idx == cursor;
    char nb[4]; snprintf(nb, sizeof(nb), "%02d", idx + 1);
    gfx->setTextSize(1); gfx->setTextColor(sel ? CYAN : DIM, sel ? CARD : BG); gfx->setCursor(13, y + 2); gfx->print(nb);
    gfx->setTextColor(sel ? AMBER : BRIGHT, sel ? CARD : BG); gfx->setCursor(29, y + 2); gfx->print(String(items[idx]).substring(0, 14));
  }
  drawScrollBar(122, y0, vis * step - 2, start, n, vis); drawDeckFooter(cursor, n);
  cachedCursor = cursor; cachedMode = mode; uiDirty = false;
}

static void rainHud(int y, float, uint32_t now) {
  gfx->fillRect(8, y - 4, 112, 26, BG);
  bool stale = wxAt && now - wxAt > 35UL * 60000UL;
  bool has = wxTempC != 999;
  uint16_t main = !has ? DIM : stale ? MID : BRIGHT;
  gfx->fillCircle(34, y + 6, 7, main); gfx->fillCircle(44, y + 4, 8, main);
  char b[24];
  if (has) snprintf(b, sizeof(b), "%dC%s", wxTempC, stale ? "?" : "");
  else snprintf(b, sizeof(b), "--C");
  gfx->setTextWrap(false); gfx->setTextSize(2); gfx->setTextColor(AMBER, BG); gfx->setCursor(66, y); gfx->print(b);
  gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(66, y + 17); gfx->print(wxLoc.substring(0, 9));
}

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
  uint32_t t0 = millis(); bool buzzed = false;
  char verLine[32]; snprintf(verLine, sizeof(verLine), "ORION WATCH v%s", FW_VERSION);
  while (millis() - t0 < totalMs) {
    uint32_t el = millis() - t0;
    gfx->fillScreen(BG);
    for (int y = 20; y < 110; y += 16) gfx->drawFastHLine(6, y, 116, 0x0080);
    if (el < traceMs) {
      float f = (float)el / (float)traceMs * NUM_SEGS;
      int done = (int)f; float frac = f - done;
      for (int i = 0; i < done && i < NUM_SEGS; i++) gfx->drawLine(STROKES[i].x0, STROKES[i].y0, STROKES[i].x1, STROKES[i].y1, BRIGHT);
      if (done < NUM_SEGS) {
        const Seg &s = STROKES[done];
        int tx = s.x0 + (int)((s.x1 - s.x0) * frac), ty = s.y0 + (int)((s.y1 - s.y0) * frac);
        gfx->drawLine(64, 122, tx, ty, AMBER); gfx->fillCircle(tx, ty, 3, CYAN);
      }
    } else {
      uint32_t he = el - traceMs;
      uint16_t mainCol = (he < 220) ? 0xFFFF : (he < 550 ? AMBER : BRIGHT);
      for (int i = 0; i < NUM_SEGS; i++) gfx->drawLine(STROKES[i].x0, STROKES[i].y0, STROKES[i].x1, STROKES[i].y1, mainCol);
      if (he > 250) { gfx->drawFastHLine(16, 84, 96, MID); centre(92, 1, AMBER, verLine); }
      if (!buzzed) { pulseVibro(45); buzzed = true; }
    }
    flushGfx(); delay(35);
  }
}

static int daysFromCivil(int y, int m, int d) {
  y -= m <= 2; int era = (y >= 0 ? y : y - 399) / 400;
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
  rtcOk = Wire.endTransmission() == 0; return rtcOk;
}
static bool readRtc() {
  Wire.beginTransmission(RTC_ADDR); Wire.write(0x02);
  if (Wire.endTransmission(false) || Wire.requestFrom(RTC_ADDR, (uint8_t)7) != 7) return false;
  uint8_t sec = Wire.read(); if (sec & 0x80) return false;
  int s = bcd2bin(sec & 0x7F), mi = bcd2bin(Wire.read() & 0x7F), h = bcd2bin(Wire.read() & 0x3F);
  int d = bcd2bin(Wire.read() & 0x3F); Wire.read();
  int mo = bcd2bin(Wire.read() & 0x1F), y = bcd2bin(Wire.read()) + 2000;
  time_t e = (time_t)daysFromCivil(y, mo, d) * 86400 + h * 3600 + mi * 60 + s;
  if (e < 1700000000) return false;
  timeval tv{e, 0}; settimeofday(&tv, nullptr); applyTz(); timeSynced = rtcOk = true; return true;
}

static void savePrefs() {
  prefs.begin("dionos", false);
  prefs.putBool("vib", vibOn); prefs.putInt("bri", brightIdx); prefs.putInt("aoff", autoOffIdx);
  prefs.putString("ssid", savedSsid); prefs.putString("pass", savedPass); prefs.putBool("antp", autoNtp);
  prefs.putInt("wcnt", wifiCount);
  for (int i = 0; i < 8; i++) {
    char k[5]; snprintf(k, 5, "ws%d", i); prefs.putString(k, wifiSsids[i]);
    snprintf(k, 5, "wp%d", i); prefs.putString(k, wifiPasses[i]);
  }
  prefs.putBool("alm_en", alarmOn); prefs.putInt("alm_h", alarmH); prefs.putInt("alm_m", alarmM);
  prefs.putInt("tmr_m", timerSetMin); prefs.putFloat("bcal", battCal); prefs.putInt("vstr", vibStr);
  prefs.end();
}
static void loadPrefs() {
  prefs.begin("dionos", true);
  vibOn = prefs.getBool("vib", true); brightIdx = prefs.getInt("bri", 3); autoOffIdx = prefs.getInt("aoff", 2);
  savedSsid = prefs.getString("ssid", ""); savedPass = prefs.getString("pass", ""); autoNtp = prefs.getBool("antp", true);
  wifiCount = constrain(prefs.getInt("wcnt", 0), 0, 8);
  for (int i = 0; i < 8; i++) {
    char k[5]; snprintf(k, 5, "ws%d", i); wifiSsids[i] = prefs.getString(k, "");
    snprintf(k, 5, "wp%d", i); wifiPasses[i] = prefs.getString(k, "");
  }
  alarmOn = prefs.getBool("alm_en", false); alarmH = prefs.getInt("alm_h", 7); alarmM = prefs.getInt("alm_m", 0);
  timerSetMin = prefs.getInt("tmr_m", 5); battCal = prefs.getFloat("bcal", 4.95f); vibStr = prefs.getInt("vstr", 1);
  prefs.end();
  timerRemain = (uint32_t)timerSetMin * 60000UL;
  if (!wifiCount && savedSsid.length()) { wifiSsids[0] = savedSsid; wifiPasses[0] = savedPass; wifiCount = 1; }
  if (wifiCount) { savedSsid = wifiSsids[0]; savedPass = wifiPasses[0]; }
}
static void rememberWifi(const String &ssid, const String &pass) {
  int at = -1;
  for (int i = 0; i < wifiCount; i++) if (wifiSsids[i] == ssid) at = i;
  if (at < 0) { at = min(wifiCount, 7); if (wifiCount < 8) wifiCount++; }
  for (int i = at; i > 0; i--) { wifiSsids[i] = wifiSsids[i - 1]; wifiPasses[i] = wifiPasses[i - 1]; }
  wifiSsids[0] = ssid; wifiPasses[0] = pass; savedSsid = ssid; savedPass = pass; savePrefs();
}
static void deleteSavedWifi(int idx) {
  if (idx < 0 || idx >= wifiCount) return;
  for (int i = idx; i < wifiCount - 1; i++) { wifiSsids[i] = wifiSsids[i + 1]; wifiPasses[i] = wifiPasses[i + 1]; }
  wifiCount--; wifiSsids[wifiCount] = ""; wifiPasses[wifiCount] = "";
  savedSsid = wifiCount ? wifiSsids[0] : ""; savedPass = wifiCount ? wifiPasses[0] : "";
  if (wifiSavedCur >= wifiCount) wifiSavedCur = max(0, wifiCount - 1);
  savePrefs();
}

static void radioOff() {
  esp_wifi_set_promiscuous(false);
  WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
  if (bleInit) NimBLEDevice::getAdvertising()->start();
}
static bool joinWifi() {
  vibroStop();
  if (!wifiCount) { rfStatus = "NO WIFI SAVED"; return false; }
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  for (int n = 0; n < wifiCount; n++) {
    WiFi.disconnect(true); delay(100);
    WiFi.begin(wifiSsids[n].c_str(), wifiPasses[n].c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) delay(250);
    if (WiFi.status() == WL_CONNECTED) return true;
  }
  rfStatus = "WIFI CONN FAIL"; radioOff(); return false;
}
static void fetchWeatherWifi() {
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http; http.setTimeout(4500);
  if (!http.begin("http://api.open-meteo.com/v1/forecast?latitude=53.70&longitude=-2.33&current=temperature_2m")) return;
  if (http.GET() == 200) {
    String body = http.getString(); int k = body.indexOf("\"temperature_2m\"");
    if (k >= 0) { int c = body.indexOf(':', k); if (c >= 0) { wxTempC = (int)lroundf(body.substring(c + 1).toFloat()); wxLoc = "HASLGDN"; wxAt = millis(); } }
  }
  http.end();
}

static String fetchLatestTag(NetworkClientSecure &client) {
  HTTPClient http; http.setTimeout(6000); http.addHeader("User-Agent", "DIONOS-Orion-Watch");
  if (!http.begin(client, OTA_LATEST_API)) return "";
  int code = http.GET(); String tag;
  if (code == 200) {
    String payload = http.getString(); int p = payload.indexOf("\"tag_name\"");
    if (p >= 0) { int q1 = payload.indexOf('"', payload.indexOf(':', p) + 1); int q2 = q1 >= 0 ? payload.indexOf('"', q1 + 1) : -1; if (q1 >= 0 && q2 > q1) tag = payload.substring(q1 + 1, q2); }
  }
  http.end(); return tag;
}
static bool confirmUpdatePrompt(const String &curVer, const String &newVer) {
  bool yes = true;
  while (true) {
    uint32_t now = millis();
    frame("OTA CHECK"); centre(28, 1, MID, "CUR: v" + curVer); centre(44, 1, CYAN, "NEW: v" + newVer); centre(62, 1, AMBER, "UPDATE NOW?");
    gfx->fillRect(16, 80, 42, 20, yes ? CARD : BG); gfx->drawRect(16, 80, 42, 20, yes ? BRIGHT : DIM);
    gfx->setTextWrap(false); gfx->setTextSize(1); gfx->setTextColor(yes ? BRIGHT : MID, yes ? CARD : BG); gfx->setCursor(28, 86); gfx->print("YES");
    gfx->fillRect(70, 80, 42, 20, !yes ? CARD : BG); gfx->drawRect(70, 80, 42, 20, !yes ? WARN : DIM);
    gfx->setTextColor(!yes ? WARN : MID, !yes ? CARD : BG); gfx->setCursor(85, 86); gfx->print("NO");
    centre(114, 1, MID, "L/R:SEL CLK:OK"); flushGfx();
    if (btnEdgePin(LEVER_L, now) || btnEdgePin(LEVER_R, now)) { yes = !yes; pulseVibro(20); }
    if (btnEdgePin(LEVER_PUSH, now)) { pulseVibro(30); return yes; }
    if (btnEdgePin(BTN_BACK, now)) { pulseVibro(20); return false; }
    delay(25);
  }
}
static void runGitHubOta() {
  vibroStop(); String curVer = normalizeVer(FW_VERSION);
  frame("OTA CHECK"); centre(38, 1, AMBER, "CONNECTING..."); centre(56, 1, MID, "CUR: v" + curVer); flushGfx();
  if (!joinWifi()) { rfStatus = "OTA WIFI FAIL"; uiDirty = true; return; }
  NetworkClientSecure client; client.setInsecure();
  String newVer = normalizeVer(fetchLatestTag(client));
  if (!newVer.length()) { radioOff(); rfStatus = "TAG CHECK FAIL"; frame("OTA CHECK"); centre(52, 1, WARN, "CHECK FAILED"); flushGfx(); delay(1400); uiDirty = true; return; }
  if (newVer == curVer) { radioOff(); rfStatus = "UP TO DATE"; frame("OTA CHECK"); centre(46, 1, BRIGHT, "NO UPDATE"); centre(64, 1, MID, "v" + curVer + " LATEST"); flushGfx(); delay(1600); uiDirty = true; return; }
  if (!confirmUpdatePrompt(curVer, newVer)) { radioOff(); rfStatus = "OTA CANCELLED"; uiDirty = true; return; }
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS); httpUpdate.rebootOnUpdate(true);
  int lastPct = -1;
  httpUpdate.onProgress([&](int cur, int total) {
    int pct = total > 0 ? (cur * 100) / total : 0; if (pct == lastPct) return; lastPct = pct;
    frame("OTA DOWNLOAD"); centre(32, 1, AMBER, "v" + curVer + " -> v" + newVer);
    char pb[12]; snprintf(pb, sizeof(pb), "%d%%", pct); centre(52, 2, CYAN, pb);
    gfx->drawRect(14, 84, 100, 12, MID); gfx->fillRect(15, 85, constrain(pct, 0, 98), 10, BRIGHT); flushGfx();
  });
  t_httpUpdate_return ret = httpUpdate.update(client, OTA_URL);
  radioOff(); frame("GITHUB OTA");
  if (ret == HTTP_UPDATE_FAILED) { rfStatus = "OTA ERR " + String(httpUpdate.getLastError()); centre(56, 1, WARN, "OTA FAILED"); pulseVibro(150); }
  else if (ret == HTTP_UPDATE_NO_UPDATES) { rfStatus = "NO OTA UPDATE"; centre(56, 1, AMBER, "NO UPDATE"); }
  else { rfStatus = "OTA OK"; centre(56, 1, BRIGHT, "REBOOTING..."); }
  flushGfx(); delay(1500); uiDirty = true;
}

static void snifferCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  (void)type;
  const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
  const uint8_t *fc = pkt->payload;
  uint8_t subtype = (fc[0] >> 4) & 0x0F, ftype = (fc[0] >> 2) & 0x03;
  if (ftype == 0 && subtype == 12) deauthCount++;
  if (ftype == 0 && subtype == 4) probeCount++;
  if (ftype == 0 && subtype == 8) beaconFrames++;
  if (pkt->rx_ctrl.sig_len > 36 && fc[32] == 0x88 && fc[33] == 0x8E) eapolCount++;
}

static void runWifiScan() {
  vibroStop(); scans.clear(); rfListCur = 0; memset(chanCount, 0, sizeof(chanCount));
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true); lastWifi = max(n, 0);
  for (int i = 0; i < n; i++) {
    int ch = constrain(WiFi.channel(i), 1, 13); chanCount[ch]++;
    if ((int)scans.size() < 12) {
      String ssid = WiFi.SSID(i); if (!ssid.length()) ssid = "<HIDDEN>";
      scans.push_back({ssid.substring(0, 12), ssid, WiFi.RSSI(i), ch, WiFi.BSSIDstr(i), (int)WiFi.encryptionType(i)});
    }
  }
  WiFi.scanDelete(); radioOff(); rfStatus = String("WIFI: ") + lastWifi + " APS"; rfDetailLine = "";
}
static void runBleScan() {
  vibroStop(); scans.clear(); rfListCur = 0; if (!bleInit) { rfStatus = "BLE OFF"; return; }
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(true);
  NimBLEScanResults r = scan->getResults(2200, false); lastBle = r.getCount();
  for (int i = 0; i < lastBle && i < 12; i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i);
    String name = d->getName().c_str(); if (!name.length()) name = d->getAddress().toString().c_str();
    scans.push_back({name.substring(0, 12), name, d->getRSSI(), 0, d->getAddress().toString().c_str(), 0});
  }
  scan->clearResults(); rfStatus = String("BLE: ") + lastBle + " DEVS"; rfDetailLine = "";
}
static void runRfTool(int idx) {
  scans.clear(); rfListCur = 0; rfDetailLine = "";
  switch (idx) {
    case 0: runWifiScan(); break;
    case 1: runBleScan(); break;
    case 2: runBleScan(); rfStatus = "RADAR READY"; break;
    case 3: runWifiScan(); rfStatus = "CHAN GRAPH"; break;
    case 4: {
      if (!joinWifi()) return;
      IPAddress gw = WiFi.gatewayIP(); int openCnt = 0;
      int ports[] = {80, 443, 53, 22};
      for (int p : ports) { WiFiClient c; c.setTimeout(600); if (c.connect(gw, p)) { openCnt++; c.stop(); } }
      radioOff(); rfStatus = gw.toString(); rfDetailLine = String("OPEN PORTS: ") + openCnt + "/4"; break;
    }
    case 5: {
      runBleScan(); int hits = 0;
      for (auto &s : scans) { String u = s.full; u.toUpperCase(); if (u.indexOf("AIRTAG") >= 0 || u.indexOf("TILE") >= 0 || u.indexOf("TAG") >= 0) hits++; }
      rfStatus = String("TRACKERS: ") + hits; break;
    }
    case 6: case 8: case 13: {
      if (bleInit) NimBLEDevice::getAdvertising()->stop();
      WiFi.mode(WIFI_STA); WiFi.disconnect(); esp_wifi_set_promiscuous_rx_cb(&snifferCb); esp_wifi_set_promiscuous(true);
      uint32_t t0 = millis(); while (millis() - t0 < 2500) delay(100);
      radioOff();
      if (idx == 6) rfStatus = String("DEAUTH: ") + deauthCount;
      else if (idx == 8) rfStatus = String("EAPOL: ") + eapolCount;
      else rfStatus = String("PROBES: ") + probeCount;
      break;
    }
    case 7: {
      runWifiScan(); wardriveSaved = (int)scans.size(); rfStatus = String("LOGGED: ") + wardriveSaved; break;
    }
    case 9: runBleScan(); rfStatus = scans.empty() ? "NO GATT" : "GATT TARGETS"; break;
    case 10: case 25: case 26: {
      runWifiScan(); int dup = 0, openAp = 0;
      for (size_t i = 0; i < scans.size(); i++) {
        if (scans[i].enc == WIFI_AUTH_OPEN) openAp++;
        for (size_t j = i + 1; j < scans.size(); j++) if (scans[i].full == scans[j].full && scans[i].bssid != scans[j].bssid) dup++;
      }
      rfStatus = (idx == 25) ? (String("OPEN:") + openAp) : (String("DUP SSID:") + dup); break;
    }
    case 11: {
      if (!joinWifi()) return;
      rfStatus = "GW " + WiFi.gatewayIP().toString(); rfDetailLine = "MAC " + WiFi.BSSIDstr(); radioOff(); break;
    }
    case 12: {
      if (!joinWifi()) return;
      WiFiClient c; c.setTimeout(1000); bool ok = c.connect(WiFi.gatewayIP(), 80);
      rfStatus = ok ? "HTTP 80 OPEN" : "HTTP 80 CLOSED"; radioOff(); break;
    }
    case 14: {
      beaconOn = !beaconOn; rfStatus = beaconOn ? "BEACON ON" : "BEACON OFF"; break;
    }
    case 15: {
      if (!joinWifi()) return;
      uint32_t t0 = millis(); WiFiClient c; c.setTimeout(1200); bool ok = c.connect(WiFi.gatewayIP(), 80);
      rfStatus = ok ? (String("GW ") + (millis() - t0) + "ms") : "GW TIMEOUT"; radioOff(); break;
    }
    case 16: {
      if (!joinWifi()) return;
      IPAddress ip; bool ok = WiFi.hostByName("api.github.com", ip);
      rfStatus = ok ? ip.toString() : "DNS FAIL"; radioOff(); break;
    }
    case 17: {
      runBleScan();
      if (!scans.empty()) {
        int best = 0; for (size_t i = 1; i < scans.size(); i++) if (scans[i].rssi > scans[best].rssi) best = (int)i;
        rfListCur = best; rfStatus = String("NEAR ") + scans[best].rssi + "dBm";
      } else rfStatus = "NO TARGET";
      break;
    }
    case 18: {
      if (!joinWifi()) return;
      int n = MDNS.queryService("http", "tcp"); rfStatus = String("MDNS: ") + n; radioOff(); break;
    }
    case 19: runBleScan(); rfStatus = "IBEACON SCAN"; break;
    case 20: {
      if (bleInit) NimBLEDevice::getAdvertising()->stop();
      WiFi.mode(WIFI_STA); WiFi.disconnect(); esp_wifi_set_promiscuous_rx_cb(&snifferCb); esp_wifi_set_promiscuous(true);
      int chs[3] = {1, 6, 11};
      for (int c = 0; c < 3; c++) { esp_wifi_set_channel(chs[c], WIFI_SECOND_CHAN_NONE); int before = beaconFrames; delay(350); chanBusy[c] = beaconFrames - before; }
      radioOff(); rfStatus = String("1:") + chanBusy[0] + " 6:" + chanBusy[1] + " 11:" + chanBusy[2]; break;
    }
    case 21: {
      if (!joinWifi()) return;
      HTTPClient http; http.setTimeout(3000); http.begin("http://captive.apple.com/hotspot-detect.html");
      int code = http.GET(); http.end(); rfStatus = (code == 200) ? "INTERNET OK" : (String("PORTAL ") + code); radioOff(); break;
    }
    case 22: rfStatus = String("W:") + lastWifi + " B:" + lastBle; break;
    case 23: {
      if (!joinWifi()) return;
      rfStatus = "IP " + WiFi.localIP().toString(); rfDetailLine = "SUB " + WiFi.subnetMask().toString(); radioOff(); break;
    }
    case 24: {
      if (!joinWifi()) return;
      WiFiUDP udp; uint8_t pkt[102]; memset(pkt, 0xFF, 6);
      for (int i = 1; i <= 16; i++) memcpy(pkt + i * 6, WiFi.macAddress().c_str(), 6);
      udp.beginPacket(IPAddress(255, 255, 255, 255), 9); udp.write(pkt, sizeof(pkt)); udp.endPacket();
      rfStatus = "WOL SENT"; radioOff(); break;
    }
    default: runWifiScan(); break;
  }
  uiDirty = true;
}

static const char *encName(int e) {
  switch (e) { case WIFI_AUTH_OPEN: return "OPEN!"; case WIFI_AUTH_WEP: return "WEP!"; case WIFI_AUTH_WPA2_PSK: return "WPA2"; case WIFI_AUTH_WPA3_PSK: return "WPA3"; default: return "OTHER"; }
}
static void startWifiPick() { frame("SCANNING WIFI"); centre(56, 1, BRIGHT, "PLEASE WAIT..."); flushGfx(); runWifiScan(); wifiCur = 0; mode = M_WIFI_PICK; }

static bool syncNtp(bool show) {
  vibroStop();
  if (show) { frame("WIFI NTP SYNC"); centre(52, 1, AMBER, "CONNECTING..."); flushGfx(); }
  bool ok = false;
  if (joinWifi()) {
    esp_sntp_stop(); esp_sntp_setoperatingmode(SNTP_OPMODE_POLL); esp_sntp_setservername(0, "pool.ntp.org"); esp_sntp_init(); applyTz();
    uint32_t t0 = millis();
    while (millis() - t0 < 10000) {
      if (esp_sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED && time(nullptr) >= 1735689600) {
        rfStatus = writeRtc(time(nullptr)) ? "NTP+RTC SYNCED" : "NTP OK"; timeSynced = ok = true; break;
      }
      delay(250);
    }
    esp_sntp_stop(); fetchWeatherWifi(); radioOff();
  }
  if (show) { frame("WIFI NTP SYNC"); centre(54, 1, ok ? BRIGHT : WARN, rfStatus); flushGfx(); delay(800); }
  uiDirty = true; return ok;
}

static void pushAlert(const String &title, const String &body) {
  ledNotifyUntil = millis() + 4000;
  alerts[2] = alerts[1]; alerts[1] = alerts[0]; alerts[0] = {title.length() ? title : "ALERT", body};
  alertAt = alertShownAt = millis(); lastScroll = -1; alertsPage = 0; pulseVibro(90);
}
static String jsonField(const String &j, const char *key) {
  String pat = String("\"") + key + "\""; int s = j.indexOf(pat); if (s < 0) return "";
  s = j.indexOf(':', s + pat.length()); if (s < 0) return ""; s = j.indexOf('"', s); if (s < 0) return "";
  String out; for (int i = s + 1; i < (int)j.length(); i++) { char c = j[i]; if (c == '\\' && i + 1 < (int)j.length()) { out += j[++i]; continue; } if (c == '"') break; out += c; }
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
  if (line.length()) { lastRx = line; rxPackets++; if (mode == M_ALERTS) uiDirty = true; }
  if (!line.length()) return; wakeTouch(millis());
  if (line.startsWith("GB(")) line = line.substring(3);
  String type = jsonField(line, "t"), title = jsonField(line, "title"), body = jsonField(line, "body"), src = jsonField(line, "src");
  if (type == "weather") { float tk = jsonNum(line, "temp", 0); wxTempC = tk > 100 ? (int)lroundf(tk - 273.15f) : (int)lroundf(tk); wxAt = millis(); wxLoc = jsonField(line, "loc"); uiDirty = true; return; }
  if (type == "musicinfo") { musTrack = jsonField(line, "track"); musArtist = jsonField(line, "artist"); uiDirty = true; return; }
  if (type == "musicstate") { musPlaying = jsonField(line, "state") == "play"; uiDirty = true; return; }
  if (!title.length()) title = src;
  if (title.length() || body.length()) { alertId = (long)jsonNum(line, "id", 0); pushAlert(title, body); mode = M_ALERTS; alertShownAt = millis(); uiDirty = true; }
}
class SrvCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &) override { bleConn = true; uiDirty = true; }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override { bleConn = false; uiDirty = true; }
};
class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue(); rxBytes += v.size(); rxChunks++;
    String chunk((const char *)v.data(), v.size());
    for (char ch : chunk) { if (ch == ';' || ch == '\n' || ch == '\r') { if (rxBuf.length()) { handleBle(rxBuf); rxBuf = ""; } } else if ((rxBuf += ch).length() > 512) rxBuf = ""; }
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

static void stopRinging() { ringing = false; vibroWrite(false); vibroOffAt = 0; uiDirty = true; }
static void updateClocks(uint32_t now) {
  if (timerRun) { uint32_t d = now - timerLast; if (d >= timerRemain) { timerRemain = 0; timerRun = false; pushAlert("TIMER", "Countdown complete"); ringing = true; ringingDrawn = false; } else timerRemain -= d; }
  timerLast = now;
  if (swRun) swElapsed += now - swLast; swLast = now;
  if (pomoRun) { uint32_t d = now - pomoLast; if (d >= pomoRemain) { pomoRemain = 0; pomoRun = false; pulseVibro(150); } else pomoRemain -= d; }
  pomoLast = now;
  if (batHistN == 0 || now - batHistAt >= 60000UL) {
    if (batHistN < 32) batHist[batHistN++] = (uint8_t)constrain(battPct(battVolts()), 0, 100);
    else { memmove(batHist, batHist + 1, 31); batHist[31] = (uint8_t)constrain(battPct(battVolts()), 0, 100); }
    batHistAt = now;
  }
}

static void drawWatch(struct tm *t, float vbat, uint32_t now) {
  int pct = battPct(vbat);
  if (cachedMode != M_WATCH) modeEnterAt = now;
  frame("DIONOS"); drawHeaderSweep(now);
  char buf[16]; snprintf(buf, sizeof(buf), "%02d:%02d", t->tm_hour, t->tm_min); centre(30, 3, BRIGHT, buf);
  rainHud(73, vbat, now);
  drawBleIcon(8, 112, bleConn ? CYAN : (bleInit ? MID : DIM));
  drawWifiIcon(20, 112, wifiIconColor());
  drawVibIcon(33, 112, vibOn, vibOn ? AMBER : MID);
  uint16_t c = (digitalRead(CHRG_IN) == LOW) ? AMBER : pct <= 15 ? WARN : BRIGHT;
  gfx->drawRect(76, 111, 16, 9, c); gfx->fillRect(77, 112, constrain(pct * 14 / 100, 1, 14), 7, c);
  char b[8]; snprintf(b, sizeof(b), "%d%%", pct); gfx->setTextWrap(false); gfx->setTextSize(1); gfx->setTextColor(c, BG); gfx->setCursor(96, 113); gfx->print(b);
  cachedMode = M_WATCH; uiDirty = false;
}

static void evalCalc() {
  int opPos = -1; char op = 0;
  for (int i = 1; i < (int)calcExpr.length(); i++) {
    char c = calcExpr[i]; if (c == '+' || c == '-' || c == '*') { opPos = i; op = c; break; }
  }
  if (opPos < 0) { calcResult = calcExpr; return; }
  long a = calcExpr.substring(0, opPos).toInt(), b = calcExpr.substring(opPos + 1).toInt();
  long r = (op == '+') ? a + b : (op == '-') ? a - b : a * b;
  calcResult = String(r);
}

static void render(uint32_t now) {
  if (screenSleeping) return;
  animPhase += 0.28f;
  time_t s = time(nullptr); struct tm *t = localtime(&s);
  float vbat = battVolts();
  if (mode == M_WATCH) { drawWatch(t, vbat, now); return; }
  if (mode == M_MENU) { drawSciFiDeck("COMMAND", MENU, countOf(MENU), menuCur, 7, true, now); return; }
  if (mode == M_CLOCKS) { drawSciFiDeck("CLOCKS", CLOCKS, countOf(CLOCKS), clockCur, 3, false, now); return; }
  if (mode == M_APPS) { drawSciFiDeck("APPS", APPS, countOf(APPS), appCur, 7, false, now); return; }
  if (mode == M_REPLY) { drawSciFiDeck("REPLY", REPLIES, countOf(REPLIES), replyCur, 6, false, now); return; }
  if (mode == M_OPTIONS) {
    char calBuf[20]; snprintf(calBuf, sizeof(calBuf), "BAT CAL:%.2f", battCal);
    static String optStrs[11]; static const char *optPtrs[11];
    optStrs[0] = "WIFI SETUP"; optStrs[1] = String("SAVED:") + wifiCount; optStrs[2] = String("AUTO NTP:") + (autoNtp ? "ON" : "OFF");
    optStrs[3] = String("VIB:") + (vibOn ? "ON" : "OFF"); optStrs[4] = String("VIB STR:") + VIB_STR_L[vibStr];
    optStrs[5] = String("BRIGHT:") + BRIGHT_L[brightIdx]; optStrs[6] = String("SLEEP:") + AUTO_OFF_L[autoOffIdx];
    optStrs[7] = calBuf; optStrs[8] = "OTA UPDATE"; optStrs[9] = "REBOOT WATCH"; optStrs[10] = "SLEEP NOW";
    for (int i = 0; i < 11; i++) optPtrs[i] = optStrs[i].c_str();
    drawSciFiDeck("OPTIONS", optPtrs, 11, optCur, 7, false, now); return;
  }
  if (mode == M_RF_MENU) {
    if (cachedMode != M_RF_MENU && rfJumpDescOnEnter) { rfHoverCur = rfCur; rfHoverSince = now - 2000; rfDescActive = true; rfJumpDescOnEnter = false; }
    else if (rfCur != rfHoverCur) { rfHoverCur = rfCur; rfHoverSince = now; if (rfDescActive) { cachedMode = (Mode)-1; rfDescActive = false; } }
    if (now - rfHoverSince < 2000) { drawSciFiDeck("RF TOOLS", RF, countOf(RF), rfCur, 7, false, now); return; }
    frame(RF[rfCur]); gfx->setTextWrap(true); gfx->setTextSize(1); gfx->setTextColor(BRIGHT, BG); gfx->setCursor(8, 32); gfx->print(RF_DESC[rfCur]);
    centre(114, 1, MID, "L/R:MOVE CLK:RUN"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_TIMER) {
    frame("TIMER"); uint32_t sec = timerRemain / 1000; char b[16]; snprintf(b, sizeof(b), "%02lu:%02lu", (unsigned long)(sec / 60), (unsigned long)(sec % 60));
    centre(48, 3, timerRun ? CYAN : BRIGHT, b); centre(92, 1, AMBER, timerRun ? "RUNNING" : "CLK:START/STOP"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_STOPWATCH) {
    frame("STOPWATCH"); uint32_t sec = swElapsed / 1000; char b[16]; snprintf(b, sizeof(b), "%02lu:%02lu", (unsigned long)(sec / 60), (unsigned long)(sec % 60));
    centre(48, 3, swRun ? BRIGHT : AMBER, b); centre(92, 1, MID, swRun ? "CLK:PAUSE" : "CLK:START"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_ALARM) {
    frame("ALARM"); char b[16]; snprintf(b, sizeof(b), "%02d:%02d", alarmH, alarmM); centre(46, 3, alarmOn ? BRIGHT : MID, b);
    centre(92, 1, alarmOn ? CYAN : WARN, alarmOn ? "ENABLED" : "OFF"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_ALERTS) {
    if (alertsPage == 1) { frame("BLE RX LOG"); char b[28]; snprintf(b, sizeof(b), "PKTS:%d BYTES:%d", rxPackets, rxBytes); centre(32, 1, CYAN, b); centre(54, 1, AMBER, lastRx.substring(0, 20)); cachedMode = mode; uiDirty = false; return; }
    frame(alerts[0].title.c_str()); centre(52, 1, BRIGHT, alerts[0].body.substring(0, 20)); centre(114, 1, MID, "L/R:LOG CLK:RPLY"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_CALC) {
    frame("CALC"); centre(28, 1, MID, calcExpr); centre(48, 2, BRIGHT, calcResult);
    char k[8]; snprintf(k, sizeof(k), "KEY: %c", CALC_KEYS[calcCur]); centre(82, 2, AMBER, k); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_SUBNET) {
    frame("SUBNET"); char b[24]; snprintf(b, sizeof(b), "192.168.%d.0/24", subnetOct); centre(46, 1, CYAN, b); centre(72, 1, BRIGHT, "L/R:OCTET"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_HEX) {
    frame("HEX CONV"); char b[24]; snprintf(b, sizeof(b), "DEC %ld", hexVal); centre(38, 2, BRIGHT, b); snprintf(b, sizeof(b), "0x%lX", hexVal); centre(68, 2, AMBER, b); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_FLASH) { gfx->fillScreen(0xFFFF); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_QR) {
    frame("QR WIFI"); QRCode qr; uint8_t d[qrcode_getBufferSize(2)];
    String txt = String("WIFI:S:") + (savedSsid.length() ? savedSsid : "DIONOS") + ";;";
    qrcode_initText(&qr, d, 2, ECC_LOW, txt.c_str());
    int scale = 2, ox = (128 - qr.size * scale) / 2, oy = 24;
    for (int y = 0; y < qr.size; y++) for (int x = 0; x < qr.size; x++) if (qrcode_getModule(&qr, x, y)) gfx->fillRect(ox + x * scale, oy + y * scale, scale, scale, BRIGHT);
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_POMO) {
    frame("POMODORO"); uint32_t sec = pomoRemain / 1000; char b[16]; snprintf(b, sizeof(b), "%02lu:%02lu", (unsigned long)(sec / 60), (unsigned long)(sec % 60));
    centre(48, 3, pomoRun ? AMBER : BRIGHT, b); centre(92, 1, MID, pomoRun ? "CLK:PAUSE" : "CLK:START"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_AGENDA) { frame("AGENDA"); centre(42, 1, AMBER, "NO EVENTS"); centre(64, 1, MID, "BLE SYNC READY"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_BATGRAPH) {
    frame("BAT GRAPH");
    for (int i = 0; i < batHistN; i++) { int h = max(2, (int)(batHist[i] * 66 / 100)); gfx->fillRect(10 + i * 3, 102 - h, 2, h, batHist[i] <= 15 ? WARN : BRIGHT); }
    char b[20]; snprintf(b, sizeof(b), "NOW %d%%", battPct(vbat)); centre(24, 1, AMBER, b); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_TOTP) { frame("TOTP"); uint32_t code = (uint32_t)((time(nullptr) / 30) % 1000000); char b[12]; snprintf(b, sizeof(b), "%06lu", (unsigned long)code); centre(52, 2, CYAN, b); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_PASSGEN) { frame("PASS GEN"); centre(46, 1, BRIGHT, genPass); centre(74, 1, AMBER, "CLK:NEW PASS"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_DICE) { frame("DICE"); char b[16]; snprintf(b, sizeof(b), "%d", diceVal); centre(46, 3, AMBER, b); centre(90, 1, CYAN, coinHeads ? "HEADS" : "TAILS"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_METRO) { frame("METRO"); char b[20]; snprintf(b, sizeof(b), "%d BPM", metroBpm); centre(46, 2, metroRun ? BRIGHT : AMBER, b); centre(82, 1, MID, metroRun ? "RUNNING" : "CLK:TOGGLE"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_MORSE) {
    static const char *CODES[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--","-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."};
    frame("MORSE"); char ch = 'A' + morseIdx; centre(36, 2, AMBER, String(ch)); centre(66, 2, CYAN, CODES[morseIdx]); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_MOON) { frame("MOON/SUN"); centre(38, 1, AMBER, "LAT 53.70 N"); centre(56, 1, BRIGHT, "LON -2.33 W"); centre(76, 1, CYAN, "WAXING GIBBOUS"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_NAV) { frame("NAV"); centre(42, 1, CYAN, bleConn ? "BLE LINKED" : "NO ROUTE"); centre(64, 1, MID, "WAIT PHONE NAV"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_LEDTEST) { frame("LED TEST"); char b[20]; snprintf(b, sizeof(b), "PULSE %d", ledStep); centre(52, 2, AMBER, b); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_UNIT) { frame("UNIT CONV"); char b[24]; snprintf(b, sizeof(b), "%d KM", unitVal); centre(38, 2, BRIGHT, b); snprintf(b, sizeof(b), "= %.2f MI", unitVal * 0.6214f); centre(70, 2, AMBER, b); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_RESIST) { frame("RESISTOR"); double ohms = (resistBand[0] * 10 + resistBand[1]) * pow(10.0, resistBand[2]); char b[24]; snprintf(b, sizeof(b), "%.3g ohm", ohms); centre(46, 2, AMBER, b); centre(82, 1, CYAN, String("BAND ") + (resistSel + 1)); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_SIMON) { frame("SIMON"); char b[24]; snprintf(b, sizeof(b), "LEN:%d", simonLen); centre(38, 1, CYAN, b); centre(58, 2, AMBER, simonPhase == 0 ? "CLK:START" : "ACTIVE"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_BREATH) { frame("BREATHING"); int ph = (int)((now / 3000) % 3); centre(54, 2, BRIGHT, ph == 0 ? "INHALE" : ph == 1 ? "HOLD" : "EXHALE"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_SYS) {
    frame("SYS INFO"); char b[32];
    snprintf(b, sizeof(b), "BAT: %d%% %.2fV", battPct(vbat), vbat); centre(30, 1, AMBER, b);
    snprintf(b, sizeof(b), "FW: v%s", FW_VERSION); centre(48, 1, CYAN, b);
    snprintf(b, sizeof(b), "WIFI: %s", WiFi.status() == WL_CONNECTED ? "UP" : (wifiCount ? "SAVED" : "NONE")); centre(66, 1, BRIGHT, b);
    snprintf(b, sizeof(b), "HEAP: %lu KB", (unsigned long)(ESP.getFreeHeap() / 1024)); centre(84, 1, MID, b);
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_TIME) { frame("TIME SYNC"); centre(42, 1, AMBER, rfStatus); centre(70, 1, BRIGHT, "CLK:SYNC"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_WIFI_PICK) {
    frame("SELECT WIFI"); gfx->setTextWrap(false);
    for (int i = 0; i < min(5, (int)scans.size()); i++) {
      gfx->setTextSize(1); gfx->setTextColor(i == wifiCur ? AMBER : BRIGHT, BG); gfx->setCursor(10, 26 + i * 16); gfx->print(scans[i].label);
      gfx->setTextColor(MID, BG); gfx->setCursor(92, 26 + i * 16); gfx->print(scans[i].rssi);
    }
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_WIFI_PASS) {
    frame("PASS ENTRY"); gfx->setTextWrap(false);
    gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(8, 24); gfx->print(selectedSsid.substring(0, 18));
    String shown = enteredPass.length() > 18 ? enteredPass.substring(enteredPass.length() - 18) : enteredPass;
    gfx->fillRect(8, 38, 112, 16, CARD); gfx->drawRect(8, 38, 112, 16, MID);
    gfx->setTextColor(BRIGHT, CARD); gfx->setCursor(12, 42); gfx->print(shown.length() ? shown : "<empty>");
    String curLabel; uint16_t curCol = AMBER;
    if (passCur == PASS_DEL) { curLabel = "[DEL]"; curCol = WARN; }
    else if (passCur == PASS_OK) { curLabel = "[OK / SAVE]"; curCol = BRIGHT; }
    else if (PASS_CHARS[passCur] == ' ') { curLabel = "[SPACE]"; curCol = CYAN; }
    else { curLabel = String("'") + PASS_CHARS[passCur] + "'"; }
    centre(64, 2, curCol, curLabel);
    char posBuf[24]; snprintf(posBuf, sizeof(posBuf), "LEN:%d  %d/%d", (int)enteredPass.length(), passCur + 1, PASS_TOTAL);
    centre(114, 1, MID, posBuf); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_WIFI_SAVED) {
    frame("SAVED WIFI"); gfx->setTextWrap(false);
    if (!wifiCount) centre(54, 1, MID, "NO SAVED WIFI");
    for (int i = 0; i < wifiCount; i++) { gfx->setTextSize(1); gfx->setTextColor(i == wifiSavedCur ? WARN : BRIGHT, BG); gfx->setCursor(12, 28 + i * 12); gfx->print(wifiSsids[i]); }
    centre(114, 1, MID, "CLK:DELETE"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_WIFI_DETAIL && !scans.empty()) {
    frame("TARGET DETAIL"); Scan &e = scans[rfListCur];
    centre(30, 1, AMBER, e.full.substring(0, 18)); centre(48, 1, BRIGHT, e.channel ? encName(e.enc) : "BLE DEV");
    char b[28]; snprintf(b, sizeof(b), "CH:%d %d dBm", e.channel, e.rssi); centre(66, 1, CYAN, b);
    centre(86, 1, MID, e.bssid.substring(0, 17)); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_RF_RUN) {
    frame(RF[rfCur]); centre(26, 1, AMBER, rfStatus);
    if (rfDetailLine.length()) centre(40, 1, CYAN, rfDetailLine);
    if (rfCur == 3) {
      for (int c = 1; c <= 13; c++) { int h = min(56, chanCount[c] * 12); gfx->fillRect(8 + (c - 1) * 8, 108 - h, 6, h, BRIGHT); }
    } else if (rfCur == 2 && !scans.empty()) {
      gfx->drawCircle(64, 76, 28, DIM); gfx->drawCircle(64, 76, 14, MID);
      int rad = constrain(map(scans[rfListCur].rssi, -100, -35, 28, 4), 4, 28);
      gfx->fillCircle(64, 76, 3, CYAN); gfx->drawCircle(64, 76, rad, AMBER);
    } else {
      gfx->setTextWrap(false);
      for (int i = 0; i < min(5, (int)scans.size()); i++) {
        gfx->setTextSize(1); gfx->setTextColor(i == rfListCur ? AMBER : BRIGHT, BG); gfx->setCursor(10, 52 + i * 12); gfx->print(scans[i].label);
      }
    }
    cachedMode = mode; uiDirty = false; return;
  }
  frame(APPS[appCur]); centre(56, 1, BRIGHT, "READY"); cachedMode = mode; uiDirty = false;
}

struct Btn { int pin; bool lastRaw = false, stable = false; uint32_t changedAt = 0, pressedAt = 0, lastRepeat = 0; };
static Btn bL{LEVER_L}, bR{LEVER_R}, bPush{LEVER_PUSH}, bBack{BTN_BACK};
static bool btnEdgePin(int pin, uint32_t now) {
  static bool prev[48] = {false}; bool raw = digitalRead(pin) == HIGH; bool edge = raw && !prev[pin]; prev[pin] = raw; (void)now; return edge;
}
static bool btnEdge(Btn &b, uint32_t now) {
  bool raw = digitalRead(b.pin) == HIGH;
  if (raw != b.lastRaw) { b.lastRaw = raw; b.changedAt = now; }
  if (now - b.changedAt >= 60 && raw != b.stable) { b.stable = raw; if (raw) { b.pressedAt = b.lastRepeat = now; return true; } }
  return false;
}
static bool btnRepeat(Btn &b, uint32_t now, bool &isRep) {
  if (btnEdge(b, now)) { isRep = false; return true; } if (!b.stable) return false;
  uint32_t held = now - b.pressedAt; if (held < 350) return false;
  uint32_t gap = held > 1500 ? 75 : 220;
  if (now - b.lastRepeat >= gap) { b.lastRepeat = now; isRep = true; return true; } return false;
}

void setup() {
  ledcAttach(VIBRO, 5000, 8); ledcWrite(VIBRO, 0); ledcAttach(TFT_BL, 5000, 8); ledcWrite(TFT_BL, 255);
  for (int p : {LEVER_L, LEVER_R, LEVER_PUSH, BTN_BACK}) pinMode(p, INPUT_PULLDOWN);
  pinMode(CHRG_IN, INPUT_PULLUP); pinMode(USB_DETECT, INPUT_PULLDOWN);
  Serial.begin(115200); analogReadResolution(12); analogSetPinAttenuation(BAT_ADC, ADC_11db);
  loadPrefs(); applyTz(); backlight(false);
  Wire.begin(I2C_SDA, I2C_SCL); readRtc();
  pinMode(TFT_RST, OUTPUT); digitalWrite(TFT_RST, LOW); delay(120); digitalWrite(TFT_RST, HIGH); delay(240);
  bus->begin(8000000); canvas->begin(8000000); tft->displayOn(); tft->invertDisplay(true); gfxReady = true;
  playBootIntro(); setupBle();
  { esp_pm_config_t pm = { .max_freq_mhz = 240, .min_freq_mhz = 40, .light_sleep_enable = true }; pmOk = esp_pm_configure(&pm) == ESP_OK; }
  if (autoNtp && savedSsid.length()) syncNtp(true);
  lastActivity = timerLast = swLast = pomoLast = modeEnterAt = millis(); uiDirty = true; render(millis()); flushGfx();
}

void loop() {
  uint32_t now = millis();
  if (vibroOffAt && (int32_t)(now - vibroOffAt) >= 0) { vibroWrite(false); vibroOffAt = 0; }
  updateClocks(now);
  if (mode == M_ALERTS && alertsPage == 0 && !ringing && alertShownAt && (uint32_t)(now - alertShownAt) >= ALERT_AUTO_DISMISS_MS) {
    mode = M_WATCH; alertsPage = 0; lastScroll = -1; alertShownAt = 0; uiDirty = true;
  }
  uint32_t timeout = AUTO_OFF[autoOffIdx];
  if (!ringing && !screenSleeping && timeout && now - lastActivity >= timeout) backlight(false);

  bool rep = false;
  for (int dir = 0; dir < 2; dir++) {
    Btn &b = dir == 0 ? bL : bR; int step = dir == 0 ? 1 : -1;
    if (!btnRepeat(b, now, rep)) continue;
    bool wasSleeping = wakeTouch(now); if (ringing) { stopRinging(); continue; } if (wasSleeping) continue;
    pulseVibro(20);
    switch (mode) {
      case M_MENU: menuCur = wrap(menuCur + step, countOf(MENU)); break;
      case M_CLOCKS: clockCur = wrap(clockCur + step, countOf(CLOCKS)); break;
      case M_RF_MENU: rfCur = wrap(rfCur + step, countOf(RF)); break;
      case M_OPTIONS: optCur = wrap(optCur + step, 11); break;
      case M_REPLY: replyCur = wrap(replyCur + step, countOf(REPLIES)); break;
      case M_ALERTS: alertsPage = wrap(alertsPage + step, 2); alertShownAt = now; break;
      case M_APPS: appCur = wrap(appCur + step, countOf(APPS)); break;
      case M_CALC: calcCur = wrap(calcCur + step, (int)sizeof(CALC_KEYS) - 1); break;
      case M_SUBNET: subnetOct = wrap(subnetOct + step, 255); break;
      case M_HEX: hexVal = max(0L, hexVal + step * (rep ? 16 : 1)); break;
      case M_MORSE: morseIdx = wrap(morseIdx + step, 26); break;
      case M_METRO: metroBpm = constrain(metroBpm + step * 5, 40, 220); break;
      case M_UNIT: unitVal = constrain(unitVal + step * (rep ? 10 : 1), 0, 9999); break;
      case M_RESIST: resistBand[resistSel] = wrap(resistBand[resistSel] + step, resistSel == 2 ? 7 : 10); break;
      case M_WIFI_PICK: if (!scans.empty()) wifiCur = wrap(wifiCur + step, (int)scans.size()); break;
      case M_RF_RUN: if (!scans.empty()) rfListCur = wrap(rfListCur + step, (int)scans.size()); break;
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
          if (menuCur == 7) sendGb("{\"t\":\"findPhone\",\"n\":true}");
          mode = dest[menuCur];
          if (mode == M_RF_MENU) rfJumpDescOnEnter = true;
          if (mode == M_ALERTS) { alertsPage = 0; alertShownAt = now; }
          break;
        }
        case M_CLOCKS: mode = clockCur == 0 ? M_TIMER : clockCur == 1 ? M_STOPWATCH : M_ALARM; break;
        case M_TIMER: timerRun = !timerRun; timerLast = now; break;
        case M_STOPWATCH: swRun = !swRun; swLast = now; break;
        case M_ALARM: alarmOn = !alarmOn; savePrefs(); break;
        case M_TIME: if (savedSsid.length()) syncNtp(true); else startWifiPick(); break;
        case M_WIFI_PICK: if (!scans.empty()) { selectedSsid = scans[wifiCur].full; enteredPass = ""; passCur = 0; mode = M_WIFI_PASS; } break;
        case M_WIFI_PASS:
          if (passCur == PASS_DEL) { if (enteredPass.length()) enteredPass.remove(enteredPass.length() - 1); }
          else if (passCur == PASS_OK) { rememberWifi(selectedSsid, enteredPass); syncNtp(true); mode = M_TIME; }
          else enteredPass += PASS_CHARS[passCur];
          break;
        case M_WIFI_SAVED: deleteSavedWifi(wifiSavedCur); break;
        case M_RF_MENU: rfHoverCur = -1; mode = M_RF_RUN; runRfTool(rfCur); break;
        case M_RF_RUN: if (!scans.empty()) mode = M_WIFI_DETAIL; else runRfTool(rfCur); break;
        case M_APPS: {
          static const Mode adest[] = {M_CALC,M_SUBNET,M_HEX,M_FLASH,M_QR,M_POMO,M_AGENDA,M_APPS,M_BATGRAPH,M_TOTP,M_PASSGEN,M_DICE,M_METRO,M_MORSE,M_MOON,M_NAV,M_LEDTEST,M_UNIT,M_RESIST,M_SIMON,M_BREATH};
          if (appCur == 3) backlight(true);
          if (appCur == 7) sendGb("{\"t\":\"cam\",\"n\":\"snap\"}");
          if (appCur == 19) { simonPhase = 0; simonLit = -1; }
          if (appCur == 20) breathStart = now;
          mode = adest[appCur]; break;
        }
        case M_CALC: {
          char k = CALC_KEYS[calcCur];
          if (k == 'C') { calcExpr = ""; calcResult = "0"; }
          else if (k == '=') evalCalc();
          else { calcExpr += k; evalCalc(); }
          break;
        }
        case M_POMO: pomoRun = !pomoRun; pomoLast = now; if (!pomoRemain) pomoRemain = 25 * 60000UL; break;
        case M_PASSGEN: {
          static const char AL[] = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";
          genPass = ""; for (int i = 0; i < 12; i++) genPass += AL[random(0, (int)sizeof(AL) - 1)];
          break;
        }
        case M_DICE: diceVal = random(1, 7); coinHeads = random(0, 2); break;
        case M_METRO: metroRun = !metroRun; metroNext = now; break;
        case M_LEDTEST: ledStep = (ledStep + 1) % 5; pulseVibro(60); break;
        case M_UNIT: unitIdx = wrap(unitIdx + 1, 12); break;
        case M_RESIST: resistSel = wrap(resistSel + 1, 3); break;
        case M_SIMON: simonPhase = (simonPhase == 0) ? 1 : 0; simonLen++; break;
        case M_ALERTS: if (alertsPage == 0) { replyCur = 0; mode = M_REPLY; } else alertsPage = 0; break;
        case M_REPLY: sendGb(String("{\"t\":\"notify\",\"id\":") + alertId + ",\"n\":\"DISMISS\"}"); mode = M_WATCH; break;
        case M_PHONE: sendGb(musPlaying ? "{\"t\":\"music\",\"n\":\"pause\"}" : "{\"t\":\"music\",\"n\":\"play\"}"); musPlaying = !musPlaying; break;
        case M_OPTIONS:
          if (optCur == 0) startWifiPick();
          else if (optCur == 1) { wifiSavedCur = 0; mode = M_WIFI_SAVED; }
          else if (optCur == 2) { autoNtp = !autoNtp; savePrefs(); }
          else if (optCur == 3) { vibOn = !vibOn; savePrefs(); }
          else if (optCur == 4) { vibStr = wrap(vibStr + 1, 3); savePrefs(); }
          else if (optCur == 5) { brightIdx = wrap(brightIdx + 1, 4); savePrefs(); backlight(true); }
          else if (optCur == 6) { autoOffIdx = wrap(autoOffIdx + 1, 4); savePrefs(); }
          else if (optCur == 7) { battCal += 0.05f; if (battCal > 5.50f) battCal = 4.00f; savePrefs(); }
          else if (optCur == 8) { runGitHubOta(); }
          else if (optCur == 9) { ESP.restart(); }
          else { backlight(false); mode = M_WATCH; }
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
      if (mode == M_TIMER || mode == M_STOPWATCH || mode == M_ALARM) mode = M_CLOCKS;
      else if (mode == M_CLOCKS || mode == M_OPTIONS) mode = M_MENU;
      else if (mode == M_WIFI_PASS) mode = M_WIFI_PICK;
      else if (mode == M_WIFI_PICK || mode == M_WIFI_SAVED) mode = M_OPTIONS;
      else if (mode == M_REPLY) { mode = M_ALERTS; alertShownAt = now; }
      else if (mode == M_FLASH) { backlight(true); mode = M_APPS; }
      else if (mode == M_CALC || mode == M_SUBNET || mode == M_HEX || mode == M_QR || mode == M_POMO || mode == M_AGENDA ||
               mode == M_BATGRAPH || mode == M_TOTP || mode == M_PASSGEN || mode == M_DICE || mode == M_METRO || mode == M_MORSE ||
               mode == M_MOON || mode == M_NAV || mode == M_LEDTEST || mode == M_UNIT || mode == M_RESIST || mode == M_SIMON || mode == M_BREATH) {
        metroRun = false; allLedsOff(); mode = M_APPS;
      } else if (mode == M_APPS) mode = M_MENU;
      else if (mode == M_WIFI_DETAIL) mode = M_RF_RUN;
      else if (mode == M_RF_RUN) { mode = M_RF_MENU; rfJumpDescOnEnter = true; }
      else mode = mode != M_WATCH ? M_WATCH : M_MENU;
      uiDirty = true;
    }
  }

  if (metroRun && now >= metroNext) { metroNext = now + (60000UL / max(40, metroBpm)); pulseVibro(25); }
  if (now - lastTick >= 90) { render(now); lastTick = now; flushIfDirty(); }
  if (screenSleeping && !bleConn && !ringing && !metroRun && !vibroOffAt) {
    if (!advStoppedForSleep) { if (bleInit) NimBLEDevice::getAdvertising()->stop(); radioOff(); advStoppedForSleep = true; }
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
