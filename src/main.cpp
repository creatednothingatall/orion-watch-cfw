// DIONOS - Orion Watch CFW v6.0.9
// Keeps v5.1.5 hardware/power safety: LEDC PWM on {6, 1, 4}, IO45/IO33 digital probes,
// 1800ms hold-BTN_BACK shutdown, POWEROFF untouched in setup(), battCal 4.30f.
#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <HTTPClient.h>
#include <NetworkClientSecure.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <Update.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <esp_sntp.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <lwip/etharp.h>
#include <lwip/netif.h>
#include <qrcode.h>
#include <ESPmDNS.h>
#include <mbedtls/md.h>
#include <sys/time.h>
#include <time.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

#include "dionos_diag.h"
#include "dionos_ota.h"

#ifndef FW_VERSION
#define FW_VERSION "6.0.9"
#endif

// Native RGB565 byte order for Arduino_Canvas -> ST7735 flush on Orion Watch.
#ifndef DIONOS_SWAP_RGB565
#define DIONOS_SWAP_RGB565 0
#endif

static constexpr uint16_t packRgb565(uint8_t r, uint8_t g, uint8_t b) {
  return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static inline uint16_t px565(uint16_t c) {
#if DIONOS_SWAP_RGB565
  return (uint16_t)((c >> 8) | (c << 8));
#else
  return c;
#endif
}

// ---- Pins (Orion Watch schematic v1.0) ----
static constexpr int TFT_BL = 36, TFT_RST = 17, TFT_DC = 18;
static constexpr int TFT_MOSI = 19, TFT_SCK = 20;
static constexpr int BAT_ADC = 12, USB_DETECT = 13, BTN_BACK = 14;
static constexpr int CALIB_EN = 10;
static constexpr int I2C_SDA = 8, I2C_SCL = 9;
static constexpr int POWEROFF = 21;
static constexpr int CHRG_IN = 37;
static constexpr int VIBRO = 41;
static constexpr int LEVER_R = 38, LEVER_PUSH = 39, LEVER_L = 40;
static constexpr int LED_PINS[4] = {6, 34, 26, 45};
static constexpr int RGB_PINS[3] = {1, 4, 33};
static constexpr uint8_t RTC_ADDR = 0x51;

#define SVC_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define RX_UUID  "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define TX_UUID  "6e400003-b5a3-f393-e0a9-e50e24dcca9e"
static const char *DEVICE_NAME = "CircuitMess Orion Watch";
static const char *UK_TZ = "GMT0BST,M3.5.0/1,M10.5.0";
static constexpr OtaConfig OTA_CFG{
  "https://api.github.com/repos/creatednothingatall/orion-watch-cfw/releases/latest",
  "https://github.com/creatednothingatall/orion-watch-cfw/releases/latest/download/firmware.bin",
  FW_VERSION
};

// ---- Base & Theme Palette ----
static constexpr uint16_t BG = 0x0000;
static constexpr uint16_t AMBER = packRgb565(255, 178, 0);
static constexpr uint16_t CYAN = packRgb565(0, 230, 255);
static constexpr uint16_t WARN = packRgb565(255, 45, 32);
static constexpr uint16_t WHITE = 0xFFFF;
static constexpr uint16_t PIP_ORANGE = packRgb565(255, 128, 0);
static constexpr uint16_t PIP_AMBER_D = packRgb565(170, 96, 0);
static constexpr uint16_t BLUE_GLOW = packRgb565(45, 175, 255);

static uint16_t BRIGHT = 0x07E0, MID = 0x0540, DIM = 0x0200, CARD_BG = 0x08E1, RING_COL = PIP_ORANGE;

struct ThemeCfg { const char *name; uint16_t bright, mid, dim, cardBg, ring; };
static constexpr ThemeCfg THEMES[9] = {
  {"PIP-GREEN", packRgb565(40, 255, 90),  packRgb565(18, 130, 42), packRgb565(8, 52, 18),   packRgb565(12, 34, 16),  packRgb565(255, 128, 0)},
  {"PIP-AMBER", packRgb565(255, 185, 20), packRgb565(150, 96, 8),  packRgb565(64, 38, 4),   packRgb565(34, 20, 4),   packRgb565(60, 240, 120)},
  {"PIP-CYAN",  packRgb565(40, 235, 255), packRgb565(16, 120, 145),packRgb565(8, 48, 64),   packRgb565(8, 28, 38),   packRgb565(255, 150, 20)},
  {"REDLINE",   packRgb565(255, 50, 40),  packRgb565(140, 22, 18), packRgb565(58, 10, 8),   packRgb565(30, 8, 8),    packRgb565(40, 235, 255)},
  {"PLASMA",    packRgb565(235, 70, 255), packRgb565(125, 28, 150),packRgb565(52, 12, 68),   packRgb565(28, 8, 36),    packRgb565(60, 255, 120)},
  {"COBALT",    packRgb565(75, 150, 255), packRgb565(32, 74, 155), packRgb565(14, 32, 72),   packRgb565(10, 20, 44),   packRgb565(255, 138, 0)},
  {"FROST",     packRgb565(190, 240, 255),packRgb565(88, 145, 175),packRgb565(34, 62, 78),   packRgb565(16, 30, 40),   packRgb565(255, 110, 210)},
  {"MATRIX",    packRgb565(90, 255, 60),  packRgb565(32, 135, 24), packRgb565(12, 52, 10),   packRgb565(8, 26, 8),     packRgb565(255, 225, 30)},
  {"GHOST",     packRgb565(210, 215, 225),packRgb565(105, 110, 120),packRgb565(44, 48, 56), packRgb565(22, 24, 30),   packRgb565(60, 180, 255)}
};
static int themeIdx = 0, themeCur = 0;

static Arduino_DataBus *bus = new Arduino_ESP32SPI(TFT_DC, GFX_NOT_DEFINED, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED);
static Arduino_GFX *tft = new Arduino_ST7735(bus, TFT_RST, 1, true, 128, 128, 0, 32, 0, 32);
static Arduino_Canvas *canvas = new Arduino_Canvas(128, 128, tft);
static Arduino_GFX *gfx = canvas;
static Preferences prefs;

enum Mode { M_WATCH, M_MENU, M_TIME, M_WIFI_PICK, M_WIFI_PASS, M_SYS,
            M_RF_CAT, M_RF_MENU, M_RF_RUN, M_ALERTS, M_OPTIONS, M_THEMES, M_CLOCKS,
            M_TIMER, M_STOPWATCH, M_ALARM, M_PHONE, M_WIFI_DETAIL, M_REPLY,
            M_APP_CAT, M_APPS,
            M_CALC, M_SUBNET, M_HEX, M_FLASH, M_QR, M_POMO, M_AGENDA, M_CAMERA, M_BATGRAPH,
            M_CALL, M_TOTP, M_PASSGEN, M_DICE, M_METRO, M_MORSE, M_MOON, M_NAV,
            M_WIFI_SAVED, M_LEDTEST, M_UNIT, M_RESIST, M_SIMON, M_BREATH, M_CHARGE,
            M_CROWD, M_REACT, M_SOS, M_GEIGER, M_PARTY, M_OTA };
static Mode mode = M_WATCH, cachedMode = (Mode)-1;
static bool uiDirty = true, screenSleeping = false, gfxReady = false;
static uint32_t lastActivity = 0, lastTick = 0, vibroOffAt = 0, modeEnterAt = 0;
static uint32_t wifiBlueUntil = 0, bleBlueUntil = 0, ledPreviewUntil = 0, camFlashUntil = 0;
static uint32_t backHoldStart = 0;
static bool backHoldTriggered = false, backReleasedSinceBoot = false, deferredBootInitDone = false;
static esp_reset_reason_t bootReason = ESP_RST_UNKNOWN;
static float animPhase = 0.0f;

static const char *MENU[] = {"CLOCKS","MUSIC","APPS","TIME SYNC","SYS INFO","RF TOOLS","ALERTS","FIND PHONE","OPTIONS"};
static const char *CLOCKS[] = {"TIMER","STOPWATCH","ALARM"};

// Only active, implemented apps are listed in categories.
static const char *APP_CATS[] = {"SHOWCASE","CALCULATORS","STRESS & BODY","TOOLS & RF","INFO & NAV"};
static const int APP_CAT_ITEMS[5][8] = {
  {21, 22, 23, 24, 25, -1, -1, -1},
  {0, 1, 2, 18, -1, -1, -1, -1},
  {5, 20, 12, -1, -1, -1, -1, -1},
  {3, 7, 9, 10, 11, 13, 16, -1},
  {8, 14, -1, -1, -1, -1, -1, -1}
};
static const int APP_CAT_COUNTS[5] = {5, 4, 3, 7, 2};

static const char *APPS[] = {
  "CALCULATOR","SUBNET CALC","HEX CONV","FLASHLIGHT","QR WIFI","POMODORO","AGENDA",
  "CAMERA","BATTERY GRAPH","TOTP","PASS GEN","DICE","METRONOME","MORSE","MOON/SUN",
  "NAVIGATION","LED TEST","UNIT CONV","RESISTOR","SIMON","BREATHING",
  "CROWD RADAR","REACTION","SOS BEACON","GEIGER EMF","PARTY VIS"
};
static const char *APP_DESC[] = {
  "4x5 grid calc. L/R moves, CLK presses.",
  "IPv4 CIDR tool. L/R adjusts, CLK steps.",
  "DEC/HEX/BIN view. L/R +/-, hold fast.",
  "Max white torch. BACK restores BL.",
  "Scannable QR code for saved Wi-Fi.",
  "25/5 focus timer. CLK starts/pauses.",
  "Next phone calendar event over BLE.",
  "Triggers camera shutter via BLE.",
  "Battery history curve over time.",
  "6-digit 30s TOTP authenticator code.",
  "20-char password gen. CLK for new.",
  "6-sided die & coin. CLK to roll.",
  "Tap-tempo + LED beat. CLK taps BPM.",
  "Morse ref & quiz. CLK buzzes.",
  "Moon phase, illum & lunar age.",
  "Turn-by-turn BLE navigation cues.",
  "Cycles meter, RGB & IO45/IO33.",
  "KM/MI/M/CM/KG/LB/C/F converter.",
  "4-band resistor ohms. CLK shifts.",
  "Memory LED game. L/CLK/R to play.",
  "4-4-4-4 box breathing pacer.",
  "Estimates nearby people from RF.",
  "Fastest draw ms test + saved best.",
  "SOS (... --- ...) & strobe beacon.",
  "EMF needle gauge + vibro ticks.",
  "Beat bars + LEDs synced to BPM."
};
static int appCatCur = 0, appCatIdx = 0, appCur = 0;
static uint32_t appHoverSince = 0;
static int appHoverCur = -1;
static bool appDescActive = false;

static const char *RF_CATS[] = {"WIFI TOOLS","BLUETOOTH","NETWORK","RF AUDIT"};
static const int RF_CAT_ITEMS[4][8] = {
  {0, 3, 7, 10, 26, 27, -1, -1},
  {1, 2, 5, 9, 14, 17, 19, -1},
  {4, 11, 12, 15, 16, 18, 21, 23},
  {6, 8, 13, 20, 22, 24, 25, -1}
};
static const int RF_CAT_COUNTS[4] = {6, 7, 8, 7};

static const char *RF[] = {"WIFI SCAN","BLE SCAN","RSSI RADAR","CHAN GRAPH","GW PORTS","TRACKERS","DEAUTH WATCH","WARDRIVE","HANDSHAKE","GATT EXPLORE","ROGUE AP","ARP WATCH","BANNERS","PROBE SNIFF","BEACON MSG","PING GW","DNS LOOKUP","BLE FINDER","MDNS BROWSE","IBEACON","CHAN BUSY","CAPTIVE?","RF SUMMARY","LAN HOSTS","WAKE ON LAN","AP AUDIT","EVIL TWIN","WIFI CLONE"};
template <size_t N> static constexpr int countOf(const char *const (&)[N]) { return (int)N; }
static int menuCur = 0, clockCur = 0, rfCatCur = 0, rfCatIdx = 0, rfCur = 0, optCur = 0, wifiCur = 0, rfListCur = 0;
static int cachedCursor = -1;
static uint32_t cachedStateKey = 0;
static bool rfDetailActive = false;

static const uint32_t AUTO_OFF[] = {0, 15000, 30000, 60000};
static const char *AUTO_OFF_L[] = {"OFF","15S","30S","60S"};
static const uint32_t APP_SLEEP_MS[] = {0, 60000, 180000, 300000};
static const char *APP_SLEEP_L[] = {"OFF","1M","3M","5M"};
static bool vibOn = true, autoNtp = true, ledPwmAttached = false;
static int brightIdx = 4, autoOffIdx = 2, appSleepIdx = 2, vibStr = 1, ledBright = 2;
static const char *VIB_STR_L[] = {"LOW","MED","HIGH"};
static const char *BRIGHT_L[] = {"OFF","LOW","MED","HIGH","MAX"};
static const char *LED_BRIGHT_L[] = {"LOW","MED","MAX"};
static const uint8_t LED_PWM_LVL[] = {35, 120, 255};
static uint32_t rfHoverSince = 0;
static int rfHoverCur = -1;
static bool rfDescActive = false;
static const char *RF_DESC[] = {
  "Lists nearby APs. CLK: details.",
  "Lists BLE devices, strongest first.",
  "Auto-scanning BLE radar. CLK: scan.",
  "AP count per Wi-Fi channel 1-13.",
  "Checks common ports on router.",
  "Sweeps AirTag/Tile/SmartTag BLE.",
  "Watches deauth frames on 1/6/11.",
  "Logs new Wi-Fi APs to flash.",
  "Listens for WPA EAPOL frames.",
  "Connects & reads BLE GATT SVCs.",
  "Flags duplicate SSID/BSSID pairs.",
  "Checks if router MAC changed.",
  "Grabs open router port banners.",
  "Sniffs Wi-Fi probe requests.",
  "Broadcasts custom BLE name.",
  "Times repeated router pings.",
  "Resolves hostnames via DNS.",
  "Signal hunt + buzz for BLE dev.",
  "Queries local mDNS services.",
  "Decodes iBeacon packets.",
  "Measures frame load on 1/6/11.",
  "Checks for captive portal.",
  "Summary of Wi-Fi & BLE scans.",
  "Sweeps /24 subnet hosts.",
  "WoL magic packet to target.",
  "Audits APs by security type.",
  "Detects duplicate SSIDs.",
  "CLK toggles SoftAP SSID clone."
};

static String savedSsid, savedPass, rfStatus = "READY";
static String wifiSsids[8];
static int wifiCount = 0, wifiSavedCur = 0;
static const char *WIFI_PASS_PRESETS[] = {"", "12345678", "password", "admin1234", "changeme", "CLEAR"};
static constexpr int WIFI_PASS_PRESET_N = 6;
static int wifiPassCur = 0;
static String pendingWifiSsid = "";
static int pendingWifiEnc = 0;

static int timerSetMin = 5;
static bool timerRun = false, swRun = false, alarmOn = false;
static uint32_t timerRemain = 300000, timerLast = 0, swElapsed = 0, swLap = 0, swLast = 0;
static int alarmH = 7, alarmM = 0;
static bool ringing = false, ringingDrawn = false;
static String ringingLabel;

struct Scan { String label, full; int rssi = 0, channel = 0; String bssid; int enc = 0; };
static std::vector<Scan> scans;

static bool joinWifi();
static void radioOff();
static bool writeRtc(time_t epoch);
static void formatChargeTime(char *out, size_t len);
static void runWifiScan();
static void sortScans();
static void render(uint32_t now);
static void flushGfx();
static void savePrefs();

static int lastWifi = 0, lastBle = 0, chanCount[14] = {0};
static float radarAngle = 0;
static uint32_t lastRadar = 0, lastRadarScanAt = 0;
static bool radarScanRunning = false;

struct Alert { String title, body; };
static Alert alerts[3] = {{"NO ALERTS","Waiting for BLE"},{}, {}};
static NimBLECharacteristic *txChar = nullptr;
static volatile bool bleConn = false, bleJustConnected = false;
static bool bleInit = false, timeSynced = false, rtcOk = false;
static String rxBuf;
static int rxBytes = 0, rxChunks = 0;
static float cachedVolts = -1;
static BatteryDiag batDiag{};
static float battCal = 4.30f;

static bool chargeActive = false;
static uint32_t chargeStartMs = 0;
static String wxCond = "", musTrack = "", musArtist = "";
static int wxTempC = 999;
static bool musPlaying = false;
static volatile int deauthCount = 0;
static int wardriveTotal = 0;
static String selectedSSID = "";
static bool wifiCloneActive = false;
static bool alertReply = false;
static int replyCur = 0;
static const char *REPLIES[] = {"OK","YES","NO","ON MY WAY","CALL YOU LATER","DISMISS"};
static String calcExpr = "", calcResult = "";
static int calcCur = 0;
static const char CALC_KEYS[] = "789/456*123-0.<+C%=";
static int subnetOct[4] = {192,168,1,1}, subnetCidr = 24, subnetStep = 0;
static long hexVal = 255;
static bool pomoRun = false, pomoBreak = false;
static uint32_t pomoRemain = 25 * 60000UL, pomoLast = 0;
static uint8_t batHist[48] = {0};
static int batHistN = 0;
static String genPass = "";
static int diceVal = 6, coinVal = 0;
static int metroBpm = 110;
static bool metroRun = false;
static uint32_t metroNext = 0, metroTapLast = 0, metroLedOffAt = 0;
static int resistBand[4] = {1, 0, 2, 0}, resistSel = 0;
static uint32_t breathStart = 0;
static int morseLetter = 0, morseGuess = 0;
static bool morseQuiz = false;
static String gattAddr;

// ---- Showcase state ----
static int reactState = 0;
static uint32_t reactGoAt = 0, reactResultMs = 0, reactBestMs = 9999;
static bool sosStrobe = false;
static uint32_t geigerNextTick = 0;
static int geigerLevel = 12;
static int partyBars[8] = {18, 24, 30, 36, 36, 30, 24, 18};
static uint32_t partyNextBar = 0;

// ---- OTA state ----
static String otaStatus = "CLK: CHECK GH";
static int otaPct = -1;
static bool otaBusy = false;

static int wrap(int v, int n) { return (v % n + n) % n; }
static uint8_t bin2bcd(int v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }
static int bcd2bin(uint8_t v) { return ((v >> 4) * 10) + (v & 0x0F); }
static void applyTz() { setenv("TZ", UK_TZ, 1); tzset(); }

static void applyTheme(int idx) {
  themeIdx = constrain(idx, 0, 8);
  const ThemeCfg &tc = THEMES[themeIdx];
  BRIGHT = px565(tc.bright); MID = px565(tc.mid); DIM = px565(tc.dim);
  CARD_BG = px565(tc.cardBg); RING_COL = px565(tc.ring);
  cachedMode = (Mode)-1; cachedCursor = -1; uiDirty = true;
}

static bool bleGlowActive(uint32_t now) { return bleConn || (bleBlueUntil && (int32_t)(now - bleBlueUntil) < 0); }
static bool wifiGlowActive(uint32_t now) { return WiFi.status() == WL_CONNECTED || wifiCloneActive || (wifiBlueUntil && (int32_t)(now - wifiBlueUntil) < 0); }
static bool isAppOrRfMode(Mode m) { return m != M_WATCH && m != M_MENU && m != M_OPTIONS && m != M_THEMES && m != M_CLOCKS && m != M_ALERTS && m != M_REPLY && m != M_CHARGE && m != M_OTA && m != M_WIFI_PICK && m != M_WIFI_PASS && m != M_WIFI_SAVED; }

static float calibrateBatteryAdc() {
  batDiag.charging = (digitalRead(CHRG_IN) == LOW); batDiag.battCal = battCal;
  if (batDiag.charging) { batDiag.valid = false; return battCal; }
  digitalWrite(CALIB_EN, HIGH); delay(25);
  for (int i = 0; i < 4; i++) (void)analogReadMilliVolts(BAT_ADC);
  uint32_t sum = 0; for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(BAT_ADC);
  digitalWrite(CALIB_EN, LOW);
  float refPinV = (sum / 32.0f) / 1000.0f; batDiag.refPinV = refPinV;
  if (refPinV > 0.35f && refPinV < 1.20f) { float c = 2.50f / refPinV; if (c >= 3.50f && c <= 5.00f) { battCal = c; batDiag.battCal = c; batDiag.valid = true; return c; } }
  batDiag.valid = false; return battCal;
}
static float battVolts() {
  static float filtV = -1.0f; uint32_t sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(BAT_ADC);
  float rawV = (sum / 32.0f) / 1000.0f * battCal;
  filtV = (filtV < 0.0f) ? rawV : (filtV * 0.90f + rawV * 0.10f);
  return filtV;
}
static int battPct(float v) {
  static const struct { float v; int p; } C[] = {
    {3.30f,0},{3.50f,10},{3.60f,20},{3.70f,35},{3.80f,50},{3.90f,65},{4.00f,80},{4.08f,90},{4.16f,100}};
  if (v <= C[0].v) return 0;
  for (int i = 1; i < 9; i++) if (v <= C[i].v) return (int)(C[i-1].p + ((v - C[i-1].v) / (C[i].v - C[i-1].v)) * (C[i].p - C[i-1].p) + 0.5f);
  return 100;
}

static const int VIB_DUTY[] = {110, 185, 255};
static void vibroWrite(bool on) { ledcWrite(VIBRO, on ? VIB_DUTY[vibStr] : 0); }
static void pulseVibro(uint16_t ms = 35) {
  if (!vibOn || !ms) return;
  if (ms <= 90) { vibroWrite(true); delay(ms); vibroWrite(false); vibroOffAt = 0; }
  else { vibroWrite(true); vibroOffAt = millis() + ms; }
}
static void vibroStop() { vibroWrite(false); vibroOffAt = 0; }

static void ledsDetachOff() {
  if (ledPwmAttached) { for (int p : {6, 1, 4}) ledcDetach(p); ledPwmAttached = false; }
  pinMode(6, OUTPUT); digitalWrite(6, LOW); pinMode(1, OUTPUT); digitalWrite(1, HIGH); pinMode(4, OUTPUT); digitalWrite(4, HIGH);
}
static void ledsPwmInit() {
  if (ledPwmAttached) return;
  for (int p : {6, 1, 4}) ledcAttach(p, 5000, 8);
  ledPwmAttached = true; ledcWrite(6, 0); ledcWrite(1, 255); ledcWrite(4, 255);
}
static void writeMeterLeds(int level) { ledcWrite(6, level >= 1 ? LED_PWM_LVL[constrain(ledBright, 0, 2)] : 0); }
static void applyNotifyLeds(bool r, bool g, bool b, bool br) {
  if (!r && !g && !b && !br) { ledsDetachOff(); return; }
  ledsPwmInit(); uint8_t inv = (uint8_t)(255 - LED_PWM_LVL[constrain(ledBright, 0, 2)]);
  ledcWrite(1, r ? inv : 255); ledcWrite(4, (g || b) ? inv : 255); writeMeterLeds(br ? 1 : 0);
}
static void setLeds(int level, bool allowDetach = true) { if (level <= 0 && allowDetach) { ledsDetachOff(); return; } ledsPwmInit(); writeMeterLeds(constrain(level, 0, 4)); }
static void setRgb(bool r, bool g, bool b) {
  if (!r && !g && !b) { if (ledPwmAttached) { ledcWrite(1, 255); ledcWrite(4, 255); } return; }
  ledsPwmInit(); uint8_t inv = (uint8_t)(255 - LED_PWM_LVL[constrain(ledBright, 0, 2)]);
  ledcWrite(1, r ? inv : 255); ledcWrite(4, (g || b) ? inv : 255);
}
static void allLedsOff() { ledsDetachOff(); }
static void probeTopLedsDigital(int step, bool active) {
  static int lastPin = -1; int targetPin = (active && mode == M_LEDTEST) ? (step == 4 ? 45 : (step == 5 ? 33 : -1)) : -1;
  if (lastPin != -1 && lastPin != targetPin) { pinMode(lastPin, INPUT); lastPin = -1; }
  if (targetPin != -1) { pinMode(targetPin, OUTPUT); digitalWrite(targetPin, LOW); lastPin = targetPin; }
  if (!active) { pinMode(45, INPUT); pinMode(33, INPUT); lastPin = -1; }
}

static const int BL_DUTY[] = {255, 205, 150, 80, 0};
static void backlight(bool on) {
  if (on && brightIdx > 0) {
    if (gfxReady) { bus->beginWrite(); bus->writeCommand(0x11); bus->endWrite(); delay(8); tft->displayOn(); tft->invertDisplay(true); }
    ledcDetach(TFT_BL); ledcAttach(TFT_BL, 5000, 8); ledcWrite(TFT_BL, BL_DUTY[brightIdx]); screenSleeping = false;
  } else {
    ledcDetach(TFT_BL); pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, HIGH);
    if (gfxReady) { tft->displayOff(); bus->beginWrite(); bus->writeCommand(0x10); bus->endWrite(); }
    if (digitalRead(CHRG_IN) != LOW) allLedsOff();
    screenSleeping = true;
  }
}
static bool advStoppedForSleep = false;
static bool wakeTouch(uint32_t now) {
  lastActivity = now;
  if (!screenSleeping) return false;
  if (brightIdx == 0) brightIdx = 4;
  backlight(true);
  mode = M_WATCH;
  cachedMode = (Mode)-1;
  cachedCursor = -1;
  uiDirty = true;
  if (advStoppedForSleep && bleInit && !bleConn) { NimBLEDevice::getAdvertising()->start(); advStoppedForSleep = false; }
  return true;
}
static void shutdownSystemNow() {
  probeTopLedsDigital(0, false); vibroStop(); allLedsOff();
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.disconnect(true); WiFi.mode(WIFI_OFF); backlight(false);
  pinMode(POWEROFF, OUTPUT); digitalWrite(POWEROFF, HIGH); delay(200);
  pinMode(POWEROFF, INPUT); delay(100); ESP.restart();
}

static uint32_t fbHash = 0;
static uint32_t canvasHash() {
  uint16_t *fb = canvas->getFramebuffer(); if (!fb) return 0;
  uint32_t h = 2166136261UL; for (int i = 0; i < 128 * 128; i += 4) { h ^= fb[i]; h *= 16777619UL; } return h;
}
static void flushGfx() { if (gfxReady) { canvas->flush(); fbHash = canvasHash(); } }

static void centre(int y, uint8_t size, uint16_t col, const String &txt) {
  gfx->setTextWrap(false); gfx->setTextSize(size); gfx->setTextColor(col);
  int16_t x1, y1; uint16_t w, h; gfx->getTextBounds(txt.c_str(), 0, y, &x1, &y1, &w, &h);
  gfx->setCursor(max(4, (128 - (int)w) / 2), y); gfx->print(txt);
}

static void drawWrappedBox(int x, int y, int w, int h, uint16_t col, const char *txt) {
  gfx->fillRoundRect(x, y, w, h, 4, CARD_BG);
  gfx->drawRoundRect(x, y, w, h, 4, RING_COL);
  gfx->setTextWrap(true); gfx->setTextSize(1); gfx->setTextColor(col);
  gfx->setCursor(x + 6, y + 8); gfx->print(txt);
  gfx->setTextWrap(false);
}

static void frame(const char *title) {
  gfx->fillScreen(BG);
  gfx->drawRoundRect(4, 21, 120, 103, 4, DIM);
  gfx->fillRoundRect(4, 3, 120, 16, 4, CARD_BG);
  gfx->drawRoundRect(4, 3, 120, 16, 4, RING_COL);
  gfx->fillRect(9, 6, 3, 10, px565(AMBER));
  gfx->setTextWrap(false); gfx->setTextSize(1); gfx->setTextColor(WHITE);
  gfx->setCursor(16, 7); gfx->print(title);
}

static void drawProgressBar(int x, int y, int w, int h, int pct, uint16_t fillCol) {
  gfx->fillRoundRect(x, y, w, h, 3, CARD_BG);
  gfx->drawRoundRect(x, y, w, h, 3, MID);
  int fw = (constrain(pct, 0, 100) * (w - 4)) / 100;
  if (fw > 0) gfx->fillRoundRect(x + 2, y + 2, fw, h - 4, 2, fillCol);
}

static void drawScanProgress(const char *title, const char *status, int pct) {
  lastActivity = millis(); frame(title); centre(44, 1, px565(AMBER), status);
  drawProgressBar(14, 66, 100, 12, pct, RING_COL);
  char pb[12]; snprintf(pb, sizeof(pb), "%d%%", pct); centre(86, 1, BRIGHT, pb); flushGfx();
}

static void drawScrollbar(int total, int vis, int start) {
  if (total <= vis) return;
  int trackTop = 25, trackH = 92;
  gfx->drawFastVLine(125, trackTop, trackH, DIM);
  int thumbH = max(12, trackH * vis / total);
  int thumbY = trackTop + (trackH - thumbH) * start / max(1, total - vis);
  gfx->fillRoundRect(124, thumbY, 3, thumbH, 1, RING_COL);
}

static void playBootIntro() {
  if (brightIdx == 0) brightIdx = 4;
  backlight(true);
  uint32_t t0 = millis();
  char verLine[32]; snprintf(verLine, sizeof(verLine), "ORION WATCH v%s", FW_VERSION);
  while (millis() - t0 < 2000) {
    gfx->fillScreen(BG);
    gfx->drawRoundRect(6, 6, 116, 116, 4, px565(PIP_AMBER_D));
    gfx->drawFastHLine(18, 44, 92, px565(PIP_ORANGE));
    centre(52, 2, px565(PIP_ORANGE), "DIONOS");
    gfx->drawFastHLine(18, 76, 92, px565(PIP_ORANGE));
    centre(92, 1, px565(AMBER), verLine);
    flushGfx(); delay(35);
  }
}

static void menuRow(int y, int h, uint16_t col, const String &txt, bool sel) {
  int cardY = y - 2, cardH = max(h, 13);
  if (sel) {
    gfx->fillRoundRect(6, cardY, 114, cardH, 3, CARD_BG);
    gfx->drawRoundRect(6, cardY, 114, cardH, 3, RING_COL);
    gfx->fillRect(8, cardY + 2, 3, cardH - 4, RING_COL);
  } else {
    gfx->fillRoundRect(6, cardY, 114, cardH, 3, BG);
    gfx->drawRoundRect(6, cardY, 114, cardH, 3, DIM);
  }
  gfx->setTextWrap(false); gfx->setTextSize(1); gfx->setTextColor(sel ? WHITE : col);
  gfx->setCursor(15, cardY + (cardH - 8) / 2); gfx->print(txt);
}

static void drawList(const char *title, const char *const *items, int n, int cursor) {
  bool entering = cachedMode != mode;
  int vis = min(n, 6), start = constrain(cursor - 2, 0, max(0, n - vis));
  static int lastStart = -1;
  if (entering) { frame(title); lastStart = -1; cachedCursor = -1; }
  if (entering || start != lastStart || cursor != cachedCursor) {
    gfx->fillRect(6, 23, 116, 99, BG);
    for (int i = 0; i < vis; i++) {
      int idx = start + i;
      menuRow(25 + i * 16, 14, idx == cursor ? px565(AMBER) : BRIGHT, String(items[idx]), idx == cursor);
    }
    drawScrollbar(n, vis, start); lastStart = start; cachedCursor = cursor;
  }
  cachedMode = mode; uiDirty = false;
}

static void drawSecondsGauge60(struct tm *t, uint32_t now, int yCenter) {
  const int cx = 64, rOuter = 9, rInner = 5;
  float frac = (t && t->tm_year >= 70)
    ? ((t->tm_sec + ((now % 1000UL) / 1000.0f)) / 60.0f)
    : ((float)(now % 60000UL) / 60000.0f);
  float sweep = frac * 6.2831853f;
  gfx->fillRect(20, yCenter - 11, 88, 22, BG);
  for (int i = 0; i < 12; i++) {
    float a = (i * 0.52359877f) - 1.5707963f;
    gfx->drawLine(cx + (int)lroundf(cosf(a) * rInner), yCenter + (int)lroundf(sinf(a) * rInner),
                  cx + (int)lroundf(cosf(a) * rOuter), yCenter + (int)lroundf(sinf(a) * rOuter), DIM);
  }
  float head = sweep - 1.5707963f;
  gfx->drawLine(cx, yCenter, cx + (int)lroundf(cosf(head) * rOuter), yCenter + (int)lroundf(sinf(head) * rOuter), RING_COL);
  gfx->fillCircle(cx, yCenter, 2, px565(AMBER));
  char sb[8];
  int secVal = (t && t->tm_year >= 70) ? t->tm_sec : (int)((now / 1000UL) % 60UL);
  snprintf(sb, sizeof(sb), "%02d", secVal);
  gfx->setTextSize(1); gfx->setTextColor(BRIGHT); gfx->setCursor(cx + 16, yCenter - 4); gfx->print(sb);
}

static void statIcons(uint32_t now) {
  struct Ico { int kind; uint16_t col; }; Ico list[7]; int n = 0;
  if (bleGlowActive(now)) list[n++] = {0, px565(BLUE_GLOW)}; else if (bleInit) list[n++] = {0, MID};
  if (wifiGlowActive(now)) list[n++] = {1, px565(BLUE_GLOW)}; else if (wifiCount) list[n++] = {1, DIM};
  if (alarmOn) list[n++] = {2, px565(AMBER)};
  if (timerRun) list[n++] = {3, px565(CYAN)};
  if (vibOn) list[n++] = {4, px565(AMBER)};
  if (digitalRead(CHRG_IN) == LOW) list[n++] = {5, RING_COL};
  if (musPlaying) list[n++] = {6, px565(CYAN)};
  gfx->fillRect(10, 6, 108, 12, BG);
  int x0 = 64 - ((n - 1) * 13) / 2;
  for (int i = 0; i < n; i++) {
    int x = x0 + i * 13, y = 12; uint16_t c = list[i].col;
    switch (list[i].kind) {
      case 0: gfx->drawLine(x, y - 4, x, y + 4, c); gfx->drawLine(x, y - 4, x + 2, y - 2, c); gfx->drawLine(x + 2, y - 2, x - 2, y + 2, c); gfx->drawLine(x, y + 4, x + 2, y + 2, c); break;
      case 1: gfx->fillRect(x - 1, y + 3, 2, 2, c); gfx->drawLine(x - 3, y + 1, x, y - 1, c); gfx->drawLine(x, y - 1, x + 3, y + 1, c); break;
      case 2: gfx->fillCircle(x, y - 1, 2, c); gfx->fillRect(x - 3, y - 1, 7, 2, c); break;
      case 3: gfx->drawCircle(x, y, 4, c); gfx->drawLine(x, y, x, y - 2, c); gfx->drawLine(x, y, x + 2, y + 1, c); break;
      case 4: gfx->drawRect(x - 2, y - 3, 4, 6, c); gfx->drawFastVLine(x - 4, y - 1, 3, c); gfx->drawFastVLine(x + 4, y - 1, 3, c); break;
      case 5: gfx->fillTriangle(x + 1, y - 4, x - 2, y + 1, x, y + 1, c); gfx->fillTriangle(x, y, x + 2, y, x - 1, y + 4, c); break;
      case 6: gfx->fillCircle(x - 1, y + 2, 2, c); gfx->drawFastVLine(x + 1, y - 4, 6, c); break;
    }
  }
}

static void weatherBand(int y) {
  gfx->fillRect(10, y, 108, 11, BG);
  if (wxTempC != 999) { char b[22]; snprintf(b, sizeof(b), "%dC %s", wxTempC, wxCond.substring(0, 9).c_str()); centre(y + 1, 1, px565(AMBER), b); }
  else centre(y + 1, 1, MID, "--C  NO WX");
}

static void lowerBatteryBar(int pct) {
  bool charging = digitalRead(CHRG_IN) == LOW;
  uint16_t batCol = charging ? RING_COL : pct <= 15 ? px565(WARN) : pct <= 30 ? px565(AMBER) : BRIGHT;
  gfx->fillRect(14, 100, 100, 19, BG);
  gfx->fillRoundRect(16, 101, 96, 16, 3, CARD_BG);
  gfx->drawRoundRect(16, 101, 96, 16, 3, RING_COL);
  int bw = constrain((pct * 92) / 100, pct > 0 ? 3 : 0, 92);
  if (bw) gfx->fillRoundRect(18, 103, bw, 12, 2, DIM);
  char bb[18]; snprintf(bb, sizeof(bb), charging ? "CHG %d%%" : "BAT %d%%", pct);
  centre(105, 1, batCol, bb);
}

static void drawWatch(struct tm *t, float vbat, uint32_t now) {
  static int lastMin = -1, lastPct = -1, lastIconKey = -1;
  static bool lastColon = true;
  static uint32_t lastGaugeMs = 0, lastAnim = 0;
  bool full = uiDirty || cachedMode != M_WATCH;
  int pct = battPct(vbat);
  bool charging = (digitalRead(CHRG_IN) == LOW);
  bool colonOn = charging ? true : (((now / 500UL) % 2UL) == 0);
  int iconKey = (bleGlowActive(now) ? 1 : 0) | (wifiGlowActive(now) ? 2 : 0) | (alarmOn ? 4 : 0) |
                (timerRun ? 8 : 0) | (vibOn ? 16 : 0) | (charging ? 32 : 0) | (musPlaying ? 64 : 0);

  if (full) { gfx->fillScreen(BG); modeEnterAt = now; lastMin = -1; lastPct = -1; lastIconKey = -1; lastGaugeMs = 0; }
  if (full || iconKey != lastIconKey) { statIcons(now); lastIconKey = iconKey; }

  if (full || (t && t->tm_min != lastMin)) {
    static const char *DAYS[] = {"SUN","MON","TUE","WED","THU","FRI","SAT"};
    static const char *MONTHS[] = {"JAN","FEB","MAR","APR","MAY","JUN","JUL","AUG","SEP","OCT","NOV","DEC"};
    int hr = (t && t->tm_year >= 70) ? t->tm_hour : 0, mn = (t && t->tm_year >= 70) ? t->tm_min : 0;
    char hb[4], mb[4]; snprintf(hb, sizeof(hb), "%02d", hr); snprintf(mb, sizeof(mb), "%02d", mn);
    gfx->fillRect(10, 21, 108, 27, BG);
    gfx->setTextWrap(false); gfx->setTextSize(3);
    gfx->setTextColor(WHITE); gfx->setCursor(13, 24); gfx->print(hb);
    gfx->setTextColor(WHITE); gfx->setCursor(76, 24); gfx->print(mb);
    lastColon = !colonOn;
    if (t) lastMin = t->tm_min;
    int wday = (t && t->tm_year >= 70) ? (t->tm_wday % 7) : 0, mday = (t && t->tm_year >= 70) ? t->tm_mday : 1;
    int mon = (t && t->tm_year >= 70) ? (t->tm_mon % 12) : 0, yr = (t && t->tm_year >= 70) ? (t->tm_year + 1900) : 2027;
    char d1[24]; snprintf(d1, sizeof(d1), "%s %02d %s %04d", DAYS[wday], mday, MONTHS[mon], yr);
    gfx->fillRect(10, 50, 108, 11, BG); centre(51, 1, BRIGHT, d1);
  }
  if (full || colonOn != lastColon) {
    gfx->fillRect(54, 23, 18, 26, BG);
    if (colonOn) { gfx->setTextSize(3); gfx->setTextColor(RING_COL); gfx->setCursor(55, 24); gfx->print(":"); }
    lastColon = colonOn;
  }
  if (full || (now - lastGaugeMs >= 100UL)) { drawSecondsGauge60(t, now, 73); lastGaugeMs = now; }
  if (full || now - lastAnim >= 250) { animPhase += 0.35f; weatherBand(87); lastAnim = now; }
  if (full || pct != lastPct || iconKey != lastIconKey) { lowerBatteryBar(pct); lastPct = pct; }
  cachedMode = M_WATCH; cachedVolts = vbat; uiDirty = false;
}

static void drawNixieCharge(struct tm *t, float vbat, uint32_t now) {
  gfx->fillScreen(BG); drawSecondsGauge60(t, now, 84);
  int hr = (t && t->tm_year >= 70) ? t->tm_hour : 0, mn = (t && t->tm_year >= 70) ? t->tm_min : 0;
  int digits[4] = {hr / 10, hr % 10, mn / 10, mn % 10}, xs[4] = {13, 38, 69, 94};
  for (int i = 0; i < 4; i++) {
    gfx->fillRoundRect(xs[i], 24, 22, 42, 4, px565(PIP_AMBER_D)); gfx->drawRoundRect(xs[i], 24, 22, 42, 4, px565(PIP_ORANGE));
    for (int gy = 28; gy < 64; gy += 6) gfx->drawFastHLine(xs[i] + 2, gy, 18, BG);
    gfx->setTextSize(3); gfx->setTextColor(px565(AMBER)); gfx->setCursor(xs[i] + 3, 35); gfx->print(digits[i]);
  }
  if ((now / 500) % 2 == 0) { gfx->fillCircle(64, 38, 2, px565(PIP_ORANGE)); gfx->fillCircle(64, 52, 2, px565(PIP_ORANGE)); }
  int pct = battPct(vbat); drawProgressBar(16, 98, 96, 8, pct, px565(PIP_ORANGE));
  char b[28]; snprintf(b, sizeof(b), "CHG %d%%  %.2fV", pct, vbat); centre(110, 1, px565(AMBER), b);
}

static void drawRadar() {
  const int cx = 36, cy = 62, R = 28;
  gfx->drawCircle(cx, cy, 10, DIM); gfx->drawCircle(cx, cy, 19, DIM); gfx->drawCircle(cx, cy, R, MID);
  for (size_t i = 0; i < scans.size() && i < 10; i++) {
    float norm = constrain((scans[i].rssi + 100) / 65.0f, 0.15f, 1.0f);
    float r = (1.0f - norm) * (R - 3), ang = i * 0.628f + 0.3f;
    gfx->fillCircle(cx + (int)(cosf(ang) * r), cy + (int)(sinf(ang) * r), 2, i == (size_t)rfListCur ? WHITE : (scans[i].rssi > -60 ? RING_COL : px565(BLUE_GLOW)));
  }
  gfx->drawLine(cx, cy, cx + (int)(cosf(radarAngle) * R), cy + (int)(sinf(radarAngle) * R), BRIGHT);
  radarAngle = fmodf(radarAngle + 0.35f, 6.28318f);
  for (int i = 0; i < 4 && i < (int)scans.size(); i++) {
    int y = 26 + i * 16; bool sel = (i == rfListCur);
    if (sel) gfx->fillRoundRect(68, y - 2, 54, 13, 2, CARD_BG);
    gfx->setTextSize(1); gfx->setTextColor(sel ? RING_COL : WHITE); gfx->setCursor(70, y); gfx->print(scans[i].label.substring(0, 8));
    gfx->setTextColor(MID); gfx->setCursor(70, y + 7); gfx->print(scans[i].rssi); gfx->print("dB");
  }
  gfx->fillRoundRect(6, 96, 116, 24, 3, CARD_BG); gfx->drawRoundRect(6, 96, 116, 24, 3, RING_COL);
  if (!scans.empty()) {
    const Scan &s = scans[constrain(rfListCur, 0, (int)scans.size() - 1)];
    const char *band = s.rssi > -58 ? "NEAR" : (s.rssi > -78 ? "MID" : "FAR");
    gfx->setTextSize(1); gfx->setTextColor(bleGlowActive(millis()) ? px565(BLUE_GLOW) : px565(AMBER));
    gfx->setCursor(10, 100); gfx->print(s.full.substring(0, 18));
    gfx->setTextColor(RING_COL); gfx->setCursor(10, 110);
    gfx->print(s.rssi); gfx->print("dBm "); gfx->print(band); gfx->print(" #"); gfx->print((int)scans.size());
  } else centre(104, 1, MID, "NO BLE DEVS YET");
}

static void drawAppGraphics(uint32_t now, float vbat) {
  char b[36];
  if (mode == M_SOS) {
    static const uint16_t SOS_MS[] = {200,200,200,200,200,500, 500,200,500,200,500,500, 200,200,200,200,200,1200};
    static int sIdx = 0; static uint32_t sNext = 0;
    if ((int32_t)(now - sNext) >= 0) { sIdx = (sIdx + 1) % (sosStrobe ? 2 : 18); sNext = now + (sosStrobe ? 90 : SOS_MS[sIdx]); }
    bool lit = (sIdx % 2 == 0);
    gfx->fillScreen(lit ? WHITE : BG);
    centre(44, 3, lit ? BG : px565(WARN), sosStrobe ? "STRB" : "SOS");
    centre(92, 1, lit ? BG : px565(AMBER), "CLK: SOS / STROBE");
    applyNotifyLeds(lit, lit, lit, lit);
    return;
  }

  frame(APPS[appCur]);
  if (mode == M_CROWD) {
    int est = max(1, (lastBle + lastWifi) / 2);
    for (int i = 0; i < min(est, 6); i++) {
      int px = 22 + (i % 3) * 32, py = 30 + (i / 3) * 26;
      gfx->fillCircle(px, py + 4, 5, RING_COL); gfx->fillRoundRect(px - 6, py + 10, 12, 10, 3, BRIGHT);
    }
    snprintf(b, sizeof(b), "~%d NEARBY", est); centre(90, 2, WHITE, b);
    centre(110, 1, MID, est > 5 ? "CROWDED  CLK:SCAN" : "QUIET  CLK:SCAN");
  } else if (mode == M_REACT) {
    if (reactState == 0) {
      centre(44, 1, BRIGHT, "FASTEST DRAW");
      snprintf(b, sizeof(b), "BEST: %lums", (unsigned long)(reactBestMs < 9999 ? reactBestMs : 0));
      centre(66, 1, RING_COL, b); centre(98, 1, MID, "CLK: START TEST");
    } else if (reactState == 1) {
      centre(52, 2, px565(AMBER), "WAIT...");
      if ((int32_t)(now - reactGoAt) >= 0) { reactState = 2; reactGoAt = now; pulseVibro(80); }
    } else if (reactState == 2) {
      gfx->fillScreen(px565(PIP_ORANGE)); centre(48, 3, BG, "NOW!");
    } else if (reactState == 3) {
      snprintf(b, sizeof(b), "%lums", (unsigned long)reactResultMs); centre(42, 3, BRIGHT, b);
      centre(78, 1, RING_COL, reactResultMs < 220 ? "NINJA!" : (reactResultMs < 350 ? "SHARP!" : "SLOW!"));
      centre(102, 1, MID, "CLK: RETRY");
    } else { centre(52, 2, px565(WARN), "EARLY!"); centre(98, 1, MID, "CLK: RETRY"); }
  } else if (mode == M_GEIGER) {
    if ((int32_t)(now - geigerNextTick) >= 0) {
      int density = constrain(lastBle * 8 + lastWifi * 4 + (int)(esp_random() % 18), 5, 100);
      geigerLevel = (geigerLevel * 3 + density) / 4;
      geigerNextTick = now + map(geigerLevel, 5, 100, 750, 85) + (esp_random() % 120);
      pulseVibro(18);
    }
    gfx->drawCircle(64, 86, 42, MID); gfx->fillRect(10, 86, 108, 40, BG);
    float ang = 3.14159f - (geigerLevel / 100.0f) * 3.14159f;
    gfx->drawLine(64, 86, 64 + (int)(cosf(ang) * 38), 86 - (int)(sinf(ang) * 38), geigerLevel > 70 ? px565(WARN) : RING_COL);
    gfx->fillCircle(64, 86, 4, WHITE);
    snprintf(b, sizeof(b), "%d CPM  %s", geigerLevel * 4, geigerLevel > 70 ? "HIGH" : "LOW");
    centre(98, 1, geigerLevel > 70 ? px565(WARN) : BRIGHT, b);
  } else if (mode == M_PARTY) {
    uint32_t period = 60000UL / max(30, metroBpm);
    bool flash = (now % period) < (period / 5);
    if ((int32_t)(now - partyNextBar) >= 0) {
      partyNextBar = now + 75UL;
      for (int i = 0; i < 8; i++) {
        int target = 16 + (int)(esp_random() % 40) + (flash ? 20 : 0);
        partyBars[i] = (partyBars[i] * 2 + min(target, 74)) / 3;
      }
    }
    for (int i = 0; i < 8; i++) gfx->fillRoundRect(10 + i * 14, 100 - partyBars[i], 10, partyBars[i], 2, flash ? RING_COL : BRIGHT);
    snprintf(b, sizeof(b), "%d BPM", metroBpm); centre(106, 1, WHITE, b);
    if (flash) applyNotifyLeds(true, true, false, true); else ledsDetachOff();
  } else if (mode == M_CALC) {
    gfx->fillRoundRect(10, 25, 108, 22, 3, CARD_BG); gfx->drawRoundRect(10, 25, 108, 22, 3, MID);
    centre(29, 1, WHITE, calcExpr.length() ? calcExpr.substring(max(0, (int)calcExpr.length() - 16)) : "0");
    centre(38, 1, RING_COL, calcResult.length() ? String("= ") + calcResult : "READY");
    for (int i = 0; i < 19; i++) {
      int cx = 10 + (i % 4) * 27, cy = 52 + (i / 4) * 13, cw = (i == 18) ? 52 : 25; bool sel = i == calcCur;
      gfx->fillRoundRect(cx, cy, cw, 11, 2, sel ? RING_COL : CARD_BG);
      gfx->setTextSize(1); gfx->setTextColor(sel ? BG : BRIGHT); gfx->setCursor(cx + cw / 2 - 3, cy + 2); gfx->print(CALC_KEYS[i]);
    }
  } else if (mode == M_SUBNET) {
    snprintf(b, sizeof(b), "%d.%d.%d.%d/%d", subnetOct[0], subnetOct[1], subnetOct[2], subnetOct[3], subnetCidr);
    centre(29, 1, RING_COL, b); drawProgressBar(12, 43, 104, 10, (subnetCidr * 100) / 32, BRIGHT);
    uint32_t ip = ((uint32_t)subnetOct[0] << 24) | ((uint32_t)subnetOct[1] << 16) | ((uint32_t)subnetOct[2] << 8) | subnetOct[3];
    uint32_t mask = subnetCidr ? (0xFFFFFFFFUL << (32 - subnetCidr)) : 0, net = ip & mask, bc = net | ~mask;
    gfx->fillRoundRect(10, 60, 108, 38, 3, CARD_BG);
    snprintf(b, sizeof(b), "NET %lu.%lu.%lu.%lu", (net >> 24) & 255, (net >> 16) & 255, (net >> 8) & 255, net & 255); centre(67, 1, BRIGHT, b);
    snprintf(b, sizeof(b), "BC  %lu.%lu.%lu.%lu", (bc >> 24) & 255, (bc >> 16) & 255, (bc >> 8) & 255, bc & 255); centre(82, 1, px565(AMBER), b);
    centre(108, 1, MID, "L/R:ADJ  CLK:STEP");
  } else if (mode == M_HEX) {
    snprintf(b, sizeof(b), "0x%04lX", hexVal & 0xFFFF); centre(29, 2, RING_COL, b);
    snprintf(b, sizeof(b), "DEC %ld", hexVal); centre(50, 1, WHITE, b);
    for (int i = 0; i < 16; i++) {
      int bx = 10 + (i % 8) * 13, by = 65 + (i / 8) * 14; bool bit = (hexVal >> (15 - i)) & 1;
      gfx->fillRoundRect(bx, by, 11, 11, 2, bit ? RING_COL : CARD_BG); gfx->drawRoundRect(bx, by, 11, 11, 2, MID);
    }
    centre(108, 1, MID, "L/R: +/-1/16");
  } else if (mode == M_POMO) {
    snprintf(b, sizeof(b), "%02lu:%02lu", (unsigned long)(pomoRemain / 60000), (unsigned long)((pomoRemain / 1000) % 60));
    centre(36, 3, pomoBreak ? RING_COL : BRIGHT, b);
    drawProgressBar(14, 72, 100, 12, (int)((pomoRemain * 100UL) / ((pomoBreak ? 5 : 25) * 60000UL)), pomoBreak ? RING_COL : BRIGHT);
    centre(96, 1, px565(AMBER), pomoBreak ? "BREAK CYCLE" : "FOCUS CYCLE");
  } else if (mode == M_TOTP) {
    gfx->fillRoundRect(12, 34, 104, 34, 4, CARD_BG); gfx->drawRoundRect(12, 34, 104, 34, 4, RING_COL); centre(44, 2, WHITE, "849201");
    int rem = 30 - (int)(time(nullptr) % 30); drawProgressBar(14, 78, 100, 10, (rem * 100) / 30, RING_COL);
    snprintf(b, sizeof(b), "ROTATE %ds", rem); centre(98, 1, MID, b);
  } else if (mode == M_PASSGEN) {
    gfx->fillRoundRect(10, 34, 108, 44, 4, CARD_BG); gfx->drawRoundRect(10, 34, 108, 44, 4, MID);
    centre(44, 1, RING_COL, genPass.length() ? genPass.substring(0, 16) : "CLK: GENERATE");
    if (genPass.length() > 16) centre(58, 1, WHITE, genPass.substring(16));
    drawProgressBar(14, 88, 100, 10, genPass.length() ? 92 : 0, BRIGHT);
  } else if (mode == M_DICE) {
    gfx->fillRoundRect(38, 30, 52, 52, 8, CARD_BG); gfx->drawRoundRect(38, 30, 52, 52, 8, RING_COL);
    snprintf(b, sizeof(b), "%d", diceVal); centre(44, 3, WHITE, b); centre(94, 1, px565(AMBER), coinVal ? "COIN: HEADS" : "COIN: TAILS");
  } else if (mode == M_METRO) {
    snprintf(b, sizeof(b), "%d BPM", metroBpm); centre(34, 2, RING_COL, b);
    int swing = 16 + (int)(sinf(now * (metroBpm / 60.0f) * 0.06f) * 44.0f);
    gfx->drawFastHLine(16, 72, 96, MID); gfx->fillCircle(64 + swing - 60, 72, 6, metroRun ? RING_COL : BRIGHT);
    centre(94, 1, MID, metroRun ? "TAP CLK: BPM" : "PAUSED CLK:GO");
  } else if (mode == M_MORSE) {
    static const char *MORSE[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--","-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."};
    centre(30, 3, WHITE, morseQuiz ? "?" : String((char)('A' + morseLetter))); centre(66, 2, RING_COL, MORSE[morseLetter]);
    centre(100, 1, MID, morseQuiz ? String("GUESS: ") + (char)('A' + morseGuess) + " CLK" : "L/R:CHAR CLK:BUZZ");
  } else if (mode == M_MOON) {
    double age = fmod((time(nullptr) - 947182440) / 86400.0, 29.53058867); if (age < 0) age += 29.53058867;
    int illum = (int)((1 - cos(2 * PI * age / 29.53058867)) / 2 * 100);
    gfx->drawCircle(34, 54, 16, RING_COL); gfx->fillCircle(34, 54, max(2, (illum * 15) / 100), BRIGHT);
    snprintf(b, sizeof(b), "ILLUM %d%%", illum); gfx->setTextSize(1); gfx->setTextColor(WHITE); gfx->setCursor(58, 40); gfx->print(b);
    snprintf(b, sizeof(b), "AGE %.1fD", age); gfx->setCursor(58, 54); gfx->setTextColor(RING_COL); gfx->print(b);
    drawProgressBar(14, 82, 100, 10, illum, RING_COL); centre(102, 1, MID, "LUNAR TELEMETRY");
  } else if (mode == M_RESIST) {
    static const uint16_t RGB565[] = {
      packRgb565(0,0,0), packRgb565(165,82,42), packRgb565(255,0,0), packRgb565(255,165,0), packRgb565(255,255,0),
      packRgb565(0,255,0), packRgb565(0,0,255), packRgb565(160,32,240), packRgb565(128,128,128), packRgb565(255,255,255)
    };
    gfx->drawFastHLine(6, 52, 116, MID); gfx->fillRoundRect(20, 38, 88, 28, 4, CARD_BG);
    for (int i = 0; i < 4; i++) {
      int x = 28 + i * 19, ci = i < 3 ? resistBand[i] : 1;
      gfx->fillRect(x, 39, 9, 26, px565(RGB565[ci]));
      if (i == resistSel) gfx->drawRect(x - 2, 36, 13, 32, RING_COL);
    }
    double ohms = (resistBand[0] * 10 + resistBand[1]) * pow(10.0, resistBand[2]);
    if (ohms >= 1000000) snprintf(b, sizeof(b), "%.2f Mohm", ohms / 1000000);
    else if (ohms >= 1000) snprintf(b, sizeof(b), "%.2f kohm", ohms / 1000);
    else snprintf(b, sizeof(b), "%.0f ohm", ohms);
    centre(78, 2, RING_COL, b); centre(104, 1, MID, "L/R:COL CLK:BAND");
  } else if (mode == M_BATGRAPH) {
    gfx->drawRect(14, 30, 100, 62, MID);
    for (int i = 1; i < batHistN; i++) gfx->drawLine(14 + (i - 1) * 100 / 47, 92 - batHist[i - 1] * 62 / 100, 14 + i * 100 / 47, 92 - batHist[i] * 62 / 100, RING_COL);
    snprintf(b, sizeof(b), "BAT %d%%  %.2fV", battPct(vbat), vbat); centre(104, 1, BRIGHT, b);
  } else if (mode == M_LEDTEST) {
    int step = (now / 900) % 6;
    setLeds(step == 0 ? 1 : 0, false); setRgb(step == 1, step == 2, step == 3); probeTopLedsDigital(step, true);
    static const char *LBL[] = {"IO6 METER","IO1 RGB_R","IO4 RGB_G","ALL PWM","IO45 PROBE","IO33 PROBE"};
    gfx->fillRoundRect(14, 36, 100, 32, 4, CARD_BG); gfx->drawRoundRect(14, 36, 100, 32, 4, RING_COL);
    centre(46, 2, WHITE, LBL[step]); drawProgressBar(14, 78, 100, 10, (ledBright + 1) * 33, RING_COL); centre(98, 1, MID, String("BRI: ") + LED_BRIGHT_L[ledBright]);
  } else if (mode == M_BREATH) {
    if (!breathStart) breathStart = now;
    uint32_t bt = (now - breathStart) % 16000; int ph = bt / 4000, sec = 4 - (bt % 4000) / 1000;
    static const char *PH[] = {"INHALE","HOLD","EXHALE","HOLD"};
    int r = ph == 0 ? 8 + (bt % 4000) * 20 / 4000 : ph == 2 ? 28 - (bt % 4000) * 20 / 4000 : ph == 1 ? 28 : 8;
    gfx->drawCircle(64, 54, r, RING_COL); gfx->drawCircle(64, 54, max(2, r - 3), BRIGHT);
    centre(88, 2, WHITE, PH[ph]); snprintf(b, sizeof(b), "%d", sec); centre(106, 1, RING_COL, b);
  }
}

static void runRfSummary() {
  scans.clear(); rfListCur = 0;
  scans.push_back({String("AP:") + lastWifi, "", 0, 0, "", 0}); scans.push_back({String("BLE:") + lastBle, "", 0, 0, "", 0});
  scans.push_back({String("WRD:") + wardriveTotal, "", 0, 0, "", 0}); scans.push_back({String("DEA:") + deauthCount, "", 0, 0, "", 0});
  rfStatus = wifiCloneActive ? ("CLONE:" + selectedSSID.substring(0, 8)) : "SESSION AUDIT"; uiDirty = true;
}
static void runDnsLookupTarget(const String &host) {
  scans.clear(); rfListCur = 0; drawScanProgress("DNS LOOKUP", host.c_str(), 25);
  if (!joinWifi()) { rfStatus = "WIFI FAIL"; uiDirty = true; return; }
  IPAddress ip; bool ok = WiFi.hostByName(host.c_str(), ip); radioOff();
  scans.push_back({ok ? ip.toString() : String("FAIL"), host, 0, 0, "", 0});
  rfStatus = ok ? (host + " OK") : "DNS FAIL"; pulseVibro(ok ? 50 : 120); uiDirty = true;
}
static void runGattProbeTarget(const Scan &dev) {
  scans.clear(); rfListCur = 0; gattAddr = dev.bssid.length() ? dev.bssid : dev.full;
  drawScanProgress("GATT EXPLORE", gattAddr.c_str(), 35);
  NimBLEClient *cli = NimBLEDevice::createClient();
  NimBLEAddress addr(std::string(gattAddr.c_str()), BLE_ADDR_PUBLIC);
  bool ok = cli && cli->connect(addr);
  if (!ok && cli) { NimBLEAddress randAddr(std::string(gattAddr.c_str()), BLE_ADDR_RANDOM); ok = cli->connect(randAddr); }
  if (ok) {
    const auto &svcs = cli->getServices(false);
    scans.push_back({String("SVCS: ") + (int)svcs.size(), gattAddr, dev.rssi, 0, gattAddr, 0});
    for (auto *kv : svcs) if (kv && (int)scans.size() < 6) scans.push_back({String(kv->getUUID().toString().c_str()).substring(0, 12), gattAddr, 0, 0, "", 0});
    cli->disconnect();
  } else scans.push_back({"CONN FAIL", gattAddr, dev.rssi, 0, gattAddr, 0});
  if (cli) NimBLEDevice::deleteClient(cli);
  rfStatus = ok ? "GATT READ OK" : "GATT FAIL"; pulseVibro(ok ? 60 : 120); uiDirty = true;
}

static void runGitHubOta() {
  if (otaBusy) return;
  otaBusy = true; otaPct = 5; otaStatus = "WIFI JOIN..."; uiDirty = true; render(millis()); flushGfx();
  if (!joinWifi()) { otaStatus = "WIFI FAIL"; otaPct = -1; otaBusy = false; uiDirty = true; return; }
  NetworkClientSecure client; client.setInsecure();
  HTTPClient https; https.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS); https.setTimeout(15000);
  otaPct = 20; otaStatus = "FETCH BIN..."; uiDirty = true; render(millis()); flushGfx();
  if (!https.begin(client, OTA_CFG.binUrl)) { otaStatus = "HTTP ERR"; otaPct = -1; radioOff(); otaBusy = false; uiDirty = true; return; }
  int code = https.GET();
  if (code != HTTP_CODE_OK) { otaStatus = String("HTTP ") + code; otaPct = -1; https.end(); radioOff(); otaBusy = false; uiDirty = true; return; }
  int totalLen = https.getSize();
  size_t beginSize = totalLen > 0 ? (size_t)totalLen : (size_t)UPDATE_SIZE_UNKNOWN;
  if (!Update.begin(beginSize)) { otaStatus = "NO OTA SLOT"; otaPct = -1; https.end(); radioOff(); otaBusy = false; uiDirty = true; return; }
  WiFiClient *stream = https.getStreamPtr(); uint8_t buf[1024]; size_t written = 0; uint32_t lastUi = 0;
  while (https.connected() && (totalLen <= 0 || (int)written < totalLen)) {
    size_t avail = stream->available();
    if (avail) {
      int n = stream->readBytes(buf, min(avail, sizeof(buf)));
      if (n > 0) {
        written += Update.write(buf, (size_t)n);
        if (totalLen > 0) otaPct = (int)((written * 100ULL) / (size_t)totalLen);
        if (millis() - lastUi >= 250) { otaStatus = totalLen > 0 ? (String("FLASH ") + otaPct + "%") : (String("KB ") + (written / 1024)); render(millis()); flushGfx(); lastUi = millis(); }
      }
    } else delay(10);
  }
  https.end();
  if (Update.end(true) && Update.isFinished()) { otaPct = 100; otaStatus = "OK! REBOOTING"; render(millis()); flushGfx(); delay(900); ESP.restart(); }
  else { otaStatus = String("UPD ERR ") + Update.getError(); otaPct = -1; radioOff(); }
  otaBusy = false; uiDirty = true;
}

static void render(uint32_t now) {
  if (screenSleeping) return;
  time_t s = time(nullptr); struct tm *t = localtime(&s); float vbat = battVolts();
  if (ringing) { if (!ringingDrawn) { frame(ringingLabel.c_str()); centre(48, 2, px565(WARN), "BUZZ!"); centre(80, 1, BRIGHT, "CLK/BACK: STOP"); ringingDrawn = true; cachedMode = (Mode)-1; } return; }
  if (mode == M_OTA) {
    frame("OTA UPDATE"); centre(34, 1, MID, String("CUR v") + FW_VERSION); centre(52, 1, px565(AMBER), otaStatus);
    if (otaPct >= 0) drawProgressBar(14, 72, 100, 12, otaPct, RING_COL);
    centre(98, 1, BRIGHT, otaBusy ? "DO NOT UNPLUG" : "CLK: START  BACK:EX"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_WIFI_PASS) {
    frame("WIFI PASS");
    centre(28, 1, RING_COL, pendingWifiSsid.substring(0, 18));
    centre(44, 1, MID, savedPass.length() ? "CUR: SAVED" : "CUR: <NONE>");
    menuRow(64, 16, px565(AMBER), String("USE: ") + (WIFI_PASS_PRESETS[wifiPassCur][0] ? WIFI_PASS_PRESETS[wifiPassCur] : "<OPEN>"), true);
    centre(94, 1, BRIGHT, "L/R:PRESET  CLK:SAVE");
    centre(108, 1, MID, "BACK: SSID LIST");
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_CHARGE) { drawNixieCharge(t, vbat, now); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_WATCH)  { drawWatch(t, vbat, now); return; }
  if (mode == M_MENU)   { drawList("MENU", MENU, countOf(MENU), menuCur); return; }
  if (mode == M_CLOCKS) { drawList("CLOCKS", CLOCKS, countOf(CLOCKS), clockCur); return; }
  if (mode == M_REPLY)  { drawList(alertReply ? "REPLY" : "DISMISS", REPLIES, countOf(REPLIES), replyCur); return; }
  if (mode == M_THEMES) {
    const int total = 9, vis = 6, start = constrain(themeCur - 2, 0, total - vis);
    bool entering = cachedMode != mode;
    if (entering) { frame("THEMES (9)"); cachedCursor = -1; }
    if (entering || themeCur != cachedCursor) {
      gfx->fillRect(6, 23, 115, 99, BG);
      for (int r = 0; r < vis; r++) {
        int idx = start + r, y = 25 + r * 16;
        menuRow(y, 14, idx == themeIdx ? RING_COL : BRIGHT, String(THEMES[idx].name), idx == themeCur);
        gfx->fillCircle(104, y + 5, 3, px565(THEMES[idx].bright)); gfx->fillCircle(112, y + 5, 3, px565(THEMES[idx].ring));
      }
      drawScrollbar(total, vis, start); cachedCursor = themeCur; cachedMode = mode;
    }
    uiDirty = false; return;
  }
  if (mode == M_APP_CAT) { drawList("APPS", APP_CATS, 5, appCatCur); return; }
  if (mode == M_RF_CAT)  { drawList("RF TOOLS", RF_CATS, 4, rfCatCur); return; }
  if (mode == M_CAMERA) {
    frame("CAMERA"); bool flashing = now < camFlashUntil;
    gfx->drawRoundRect(32, 32, 64, 46, 6, flashing ? WHITE : BRIGHT); gfx->fillCircle(64, 55, flashing ? 16 : 12, flashing ? WHITE : BG);
    gfx->drawCircle(64, 55, 12, RING_COL); gfx->fillCircle(64, 55, 5, BRIGHT);
    centre(94, 1, bleConn ? RING_COL : px565(WARN), bleConn ? "CLK: SHUTTER" : "BLE NOT LINKED"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_TIMER || mode == M_STOPWATCH) {
    uint32_t ms = mode == M_TIMER ? timerRemain : swElapsed; char big[16], sub[28];
    snprintf(big, sizeof(big), "%02lu:%02lu.%lu", (unsigned long)(ms / 60000), (unsigned long)((ms / 1000) % 60), (unsigned long)((ms % 1000) / 100));
    frame(mode == M_TIMER ? "TIMER" : "STOPWATCH"); centre(38, 2, BRIGHT, big);
    if (mode == M_TIMER) { drawProgressBar(14, 66, 100, 10, (int)((timerRemain * 100UL) / max(1UL, (uint32_t)timerSetMin * 60000UL)), RING_COL); snprintf(sub, sizeof(sub), "SET:%dM %s", timerSetMin, timerRun ? "RUN" : "PAUSE"); }
    else snprintf(sub, sizeof(sub), "LAP %02lu:%02lu.%lu", (unsigned long)(swLap / 60000), (unsigned long)((swLap / 1000) % 60), (unsigned long)((swLap % 1000) / 100));
    centre(86, 1, RING_COL, sub); centre(106, 1, MID, mode == M_TIMER ? "L/R:MIN CLK:GO" : "CLK:LAP/GO"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_ALARM) { char b[16]; snprintf(b, sizeof(b), "%02d:%02d", alarmH, alarmM); frame("ALARM"); gfx->fillRoundRect(18, 34, 92, 34, 4, CARD_BG); centre(42, 3, BRIGHT, b); centre(80, 1, alarmOn ? RING_COL : MID, alarmOn ? "ALARM ARMED" : "ALARM OFF"); centre(102, 1, MID, "L/R:15M CLK:TOGGLE"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_PHONE) { frame("MUSIC"); gfx->fillRoundRect(10, 30, 108, 52, 4, CARD_BG); centre(38, 1, BRIGHT, (musTrack.length() ? musTrack : String("NO TRACK")).substring(0, 18)); centre(54, 1, RING_COL, musArtist.substring(0, 18)); drawProgressBar(16, 70, 96, 6, musPlaying ? 75 : 20, RING_COL); centre(98, 1, MID, "CLK:PLAY BACK:MENU"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_ALERTS) { frame("ALERTS"); drawWrappedBox(10, 30, 108, 62, WHITE, (alerts[0].title + ": " + alerts[0].body).c_str()); centre(108, 1, MID, "CLK:REPLY BACK:EX"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_APPS) {
    int total = APP_CAT_COUNTS[appCatCur]; appCatIdx = constrain(appCatIdx, 0, total - 1); appCur = APP_CAT_ITEMS[appCatCur][appCatIdx];
    bool wasDesc = appDescActive;
    if (cachedMode != M_APPS) { appHoverSince = now; appHoverCur = appCur; appDescActive = false; cachedCursor = -1; }
    else if (appCur != appHoverCur) { appHoverCur = appCur; appHoverSince = now; if (appDescActive) appDescActive = false; }
    if (now - appHoverSince < 2000) {
      static int lastStart = -1; int vis = 6, start = constrain(appCatIdx - 2, 0, max(0, total - vis));
      if (cachedMode != mode || wasDesc || start != lastStart || appCatIdx != cachedCursor) {
        frame(APP_CATS[appCatCur]);
        for (int i = 0; i < vis && start + i < total; i++) { int idx = start + i; menuRow(25 + i * 16, 14, idx == appCatIdx ? px565(AMBER) : BRIGHT, String(APPS[APP_CAT_ITEMS[appCatCur][idx]]), idx == appCatIdx); }
        drawScrollbar(total, vis, start); lastStart = start; cachedCursor = appCatIdx;
      }
      cachedMode = mode; uiDirty = false; return;
    }
    appDescActive = true; frame(APPS[appCur]); drawWrappedBox(10, 30, 108, 64, BRIGHT, APP_DESC[appCur]); centre(108, 1, MID, "L/R:MOVE CLK:OPEN"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_OPTIONS) {
    String lines[14] = {
      "WIFI SETUP", String("SAVED WIFI: ") + wifiCount, String("AUTO NTP: ") + (autoNtp ? "ON" : "OFF"),
      String("THEME: ") + THEMES[themeIdx].name, String("VIB: ") + (vibOn ? "ON" : "OFF"), String("VIB STR: ") + VIB_STR_L[vibStr],
      String("BACKLIGHT: ") + BRIGHT_L[brightIdx], String("LED BRI: ") + LED_BRIGHT_L[ledBright],
      String("SLEEP: ") + AUTO_OFF_L[autoOffIdx], String("APP SLEEP: ") + APP_SLEEP_L[appSleepIdx],
      "OTA UPDATE", "HARD RESET", "REBOOT WATCH", "SLEEP NOW"
    };
    uint32_t key = (autoNtp ? 1U : 0U) | (vibOn ? 2U : 0U) | ((uint32_t)autoOffIdx << 4) | ((uint32_t)appSleepIdx << 6) | ((uint32_t)themeIdx << 12) | ((uint32_t)vibStr << 20) | ((uint32_t)brightIdx << 24) | ((uint32_t)ledBright << 28);
    static int lastStart = -1; const int total = 14, vis = 6; int start = constrain(optCur - 2, 0, total - vis);
    if (cachedMode != mode || key != cachedStateKey || start != lastStart || optCur != cachedCursor) {
      frame("OPTIONS");
      for (int r = 0; r < vis; r++) { int idx = start + r; menuRow(25 + r * 16, 14, idx == 13 ? px565(WARN) : idx == optCur ? px565(AMBER) : BRIGHT, lines[idx], idx == optCur); }
      drawScrollbar(total, vis, start); lastStart = start; cachedCursor = optCur; cachedStateKey = key;
    }
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_RF_MENU) {
    int total = RF_CAT_COUNTS[rfCatCur]; rfCatIdx = constrain(rfCatIdx, 0, total - 1); rfCur = RF_CAT_ITEMS[rfCatCur][rfCatIdx];
    bool wasDesc = rfDescActive;
    if (cachedMode != M_RF_MENU) { rfHoverSince = now; rfHoverCur = rfCur; rfDescActive = false; cachedCursor = -1; }
    else if (rfCur != rfHoverCur) { rfHoverCur = rfCur; rfHoverSince = now; if (rfDescActive) rfDescActive = false; }
    if (now - rfHoverSince < 2000) {
      static int lastStart = -1; int vis = 6, start = constrain(rfCatIdx - 2, 0, max(0, total - vis));
      if (cachedMode != mode || wasDesc || start != lastStart || rfCatIdx != cachedCursor) {
        frame(RF_CATS[rfCatCur]);
        for (int i = 0; i < vis && start + i < total; i++) { int idx = start + i; menuRow(25 + i * 16, 14, idx == rfCatIdx ? px565(AMBER) : BRIGHT, String(RF[RF_CAT_ITEMS[rfCatCur][idx]]), idx == rfCatIdx); }
        drawScrollbar(total, vis, start); lastStart = start; cachedCursor = rfCatIdx;
      }
      cachedMode = mode; uiDirty = false; return;
    }
    rfDescActive = true; frame(RF[rfCur]); drawWrappedBox(10, 30, 108, 64, BRIGHT, RF_DESC[rfCur % countOf(RF_DESC)]); centre(108, 1, MID, "L/R:MOVE CLK:RUN"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_RF_RUN && rfCur == 2) {
    if (uiDirty || cachedMode != mode) { frame("RSSI RADAR"); cachedMode = mode; uiDirty = false; }
    if (now - lastRadar >= 90) { gfx->fillRect(5, 22, 118, 100, BG); drawRadar(); lastRadar = now; }
    return;
  }
  if (mode == M_RF_RUN) {
    frame(RF[rfCur]);
    if (rfDetailActive && rfCur == 0 && !scans.empty()) {
      const Scan &ap = scans[rfListCur];
      centre(28, 1, RING_COL, ap.full.substring(0, 20)); centre(44, 1, BRIGHT, String("CH:") + ap.channel + "  RSSI:" + ap.rssi);
      centre(60, 1, MID, ap.bssid.substring(0, 18)); centre(76, 1, RING_COL, ap.enc ? "ENC: LOCKED" : "ENC: OPEN");
      centre(108, 1, MID, "BACK: LIST"); cachedMode = mode; uiDirty = false; return;
    }
    centre(25, 1, RING_COL, rfStatus);
    if (rfCur == 3 || rfCur == 20) {
      int mx = 1; for (int ch = 1; ch <= 13; ch++) mx = max(mx, chanCount[ch]);
      for (int ch = 1; ch <= 13; ch++) { int x = 14 + (ch - 1) * 8, h = chanCount[ch] * 48 / mx; gfx->drawRect(x, 44, 6, 48, DIM); if (h) gfx->fillRect(x, 92 - h, 6, h, (ch == 1 || ch == 6 || ch == 11) ? RING_COL : BRIGHT); }
    } else if (rfCur == 22 && scans.size() >= 4) {
      for (int i = 0; i < 4; i++) { int x = 10 + (i % 2) * 56, y = 40 + (i / 2) * 34; gfx->fillRoundRect(x, y, 52, 28, 4, CARD_BG); gfx->drawRoundRect(x, y, 52, 28, 4, RING_COL); centre(y + 10, 1, WHITE, scans[i].label); }
    } else {
      for (int i = 0; i < min(4, (int)scans.size()); i++) {
        int y = 42 + i * 16; bool sel = (i == rfListCur);
        menuRow(y, 14, sel ? px565(AMBER) : BRIGHT, scans[i].label, sel);
        if (scans[i].rssi < 0) gfx->fillRect(92, y + 3, constrain((scans[i].rssi + 100) * 24 / 65, 2, 24), 5, sel ? RING_COL : BRIGHT);
      }
    }
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_SYS) {
    char b[36], calLine[32], chgLine[24]; frame("SYS INFO");
    batDiag.charging = (digitalRead(CHRG_IN) == LOW);
    formatDiagLine(batDiag, calLine, sizeof(calLine)); formatChargeTime(chgLine, sizeof(chgLine));
    drawProgressBar(12, 28, 104, 10, battPct(vbat), RING_COL);
    snprintf(b, sizeof(b), "BAT:%d%% %.2fV", battPct(vbat), vbat); centre(43, 1, RING_COL, b);
    centre(57, 1, MID, calLine); centre(71, 1, BRIGHT, "FW: DIONOS v" FW_VERSION); centre(85, 1, RING_COL, chgLine);
    uint32_t freeKb = ESP.getFreeHeap() / 1024;
    int ramPct = (int)constrain((freeKb * 100UL) / 180UL, 5, 100);
    snprintf(b, sizeof(b), "RAM: %luKB (%d%%)", (unsigned long)freeKb, ramPct); centre(100, 1, BRIGHT, b);
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_TIME) { frame("TIME SYNC"); gfx->fillRoundRect(10, 32, 108, 46, 4, CARD_BG); centre(40, 1, BRIGHT, "WIFI:" + (savedSsid.length() ? savedSsid.substring(0, 13) : String("<NONE>"))); centre(58, 1, RING_COL, rfStatus); centre(92, 1, MID, "CLK: SYNC NTP"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_WIFI_PICK) { frame("SELECT WIFI"); for (int i = 0; i < min(5, (int)scans.size()); i++) menuRow(25 + i * 16, 14, i == wifiCur ? px565(AMBER) : BRIGHT, scans[i].label + " " + scans[i].rssi, i == wifiCur); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_WIFI_SAVED) {
    frame("SAVED WIFI");
    if (wifiCount <= 0) centre(58, 1, MID, "NO SAVED WIFI");
    else {
      wifiSavedCur = constrain(wifiSavedCur, 0, wifiCount - 1);
      for (int i = 0; i < min(5, wifiCount); i++) menuRow(25 + i * 16, 14, i == wifiSavedCur ? px565(AMBER) : BRIGHT, wifiSsids[i], i == wifiSavedCur);
      centre(108, 1, MID, "CLK:USE BACK:DEL");
    }
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_FLASH) { gfx->fillScreen(WHITE); cachedMode = mode; uiDirty = false; return; }
  drawAppGraphics(now, vbat);
  cachedMode = mode; uiDirty = false;
}

struct Btn { int pin; bool lastRaw = false, stable = false; uint32_t changedAt = 0, pressedAt = 0, lastRepeat = 0; };
static Btn bL{LEVER_L}, bR{LEVER_R}, bPush{LEVER_PUSH}, bBack{BTN_BACK};
static bool btnEdge(Btn &b, uint32_t now) { bool raw = digitalRead(b.pin) == HIGH; if (raw != b.lastRaw) { b.lastRaw = raw; b.changedAt = now; } if (now - b.changedAt >= 140 && raw != b.stable) { b.stable = raw; if (raw) { b.pressedAt = b.lastRepeat = now; return true; } } return false; }
static bool btnRepeat(Btn &b, uint32_t now, bool &isRep) { if (btnEdge(b, now)) { isRep = false; return true; } if (!b.stable) return false; uint32_t held = now - b.pressedAt; if (held < 350) return false; uint32_t gap = held > 1500 ? 75 : 220; if (now - b.lastRepeat >= gap) { b.lastRepeat = now; isRep = true; return true; } return false; }

static void ingestBleScanResults(const NimBLEScanResults &r, bool showProgress) {
  lastBle = r.getCount(); if (lastBle > 0) bleBlueUntil = millis() + 60000UL;
  if (showProgress) drawScanProgress("BLE SCAN", "SORTING DEVS...", 70);
  scans.clear();
  for (int i = 0; i < lastBle; i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i);
    String name = d->getName().c_str(); if (!name.length()) name = d->getAddress().toString().c_str();
    scans.push_back({name.substring(0, 12), name, d->getRSSI(), 0, d->getAddress().toString().c_str(), 0});
  }
  sortScans(); if ((int)scans.size() > 12) scans.resize(12);
}
static void serviceBleRadar(uint32_t now) {
  if (!bleInit || mode != M_RF_RUN || rfCur != 2 || screenSleeping) return;
  NimBLEScan *scan = NimBLEDevice::getScan();
  if (!radarScanRunning && !scan->isScanning() && (now - lastRadarScanAt >= 2600UL)) {
    lastRadarScanAt = now; radarScanRunning = true; scan->setActiveScan(true);
    if (!scan->start(1200, [](NimBLEScanResults r) { ingestBleScanResults(r, false); NimBLEDevice::getScan()->clearResults(); radarScanRunning = false; }, false)) radarScanRunning = false;
  }
}
static void runBleScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfDetailActive = false; rfStatus = "BLE SWEEP..."; if (!bleInit) return;
  drawScanProgress("BLE SCAN", "SWEEPING BLE...", 15);
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(true);
  NimBLEScanResults r = scan->getResults(2500, false); ingestBleScanResults(r, true); scan->clearResults();
  rfStatus = String("BLE: ") + lastBle + " DEVS"; drawScanProgress("BLE SCAN", rfStatus.c_str(), 100); pulseVibro(45); uiDirty = true;
}
static void runChannelScan() {
  vibroStop(); scans.clear(); memset(chanCount, 0, sizeof(chanCount)); rfDetailActive = false; rfStatus = "CHAN SWEEP...";
  drawScanProgress("CHAN GRAPH", "SCANNING 1-13...", 20);
  if (bleInit) { NimBLEDevice::getAdvertising()->stop(); }
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true); lastWifi = max(n, 0);
  for (int i = 0; i < n; i++) { int ch = WiFi.channel(i); if (ch >= 1 && ch <= 13) chanCount[ch]++; }
  WiFi.scanDelete(); radioOff(); rfStatus = String("APS: ") + lastWifi; drawScanProgress("CHAN GRAPH", rfStatus.c_str(), 100); pulseVibro(45); uiDirty = true;
}
static void runRfToolById(int id) {
  rfCur = id; rfHoverCur = -1; rfDetailActive = false; cachedMode = (Mode)-1; mode = M_RF_RUN;
  if (id == 0) runWifiScan(); else if (id == 1) runBleScan(); else if (id == 2) { lastRadarScanAt = 0; if (scans.empty()) runBleScan(); }
  else if (id == 3) runChannelScan(); else if (id == 9) { runBleScan(); rfStatus = "CLK: READ GATT"; }
  else if (id == 16) { scans.clear(); scans.push_back({"google.com","google.com",0,0,"",0}); scans.push_back({"bbc.co.uk","bbc.co.uk",0,0,"",0}); rfStatus = "PICK HOST"; }
  else if (id == 22) runRfSummary(); else rfStatus = "READY";
  uiDirty = true;
}
static void openAppById(int id) {
  static const Mode adest[] = {
    M_CALC,M_SUBNET,M_HEX,M_FLASH,M_QR,M_POMO,M_AGENDA,M_CAMERA,M_BATGRAPH,M_TOTP,M_PASSGEN,
    M_DICE,M_METRO,M_MORSE,M_MOON,M_NAV,M_LEDTEST,M_UNIT,M_RESIST,M_SIMON,M_BREATH,
    M_CROWD,M_REACT,M_SOS,M_GEIGER,M_PARTY
  };
  if (id == 3 || id == 23) { ledcDetach(TFT_BL); ledcAttach(TFT_BL, 5000, 8); ledcWrite(TFT_BL, 0); }
  if (id == 16 || id == 23 || id == 25) ledsPwmInit();
  if (id == 22) reactState = 0;
  appHoverCur = -1; cachedMode = (Mode)-1; mode = adest[id]; uiDirty = true;
}

static bool syncNtp(bool show) {
  vibroStop(); if (show) { frame("WIFI NTP SYNC"); centre(56, 1, BRIGHT, "CONNECTING..."); flushGfx(); }
  bool ok = false;
  if (joinWifi()) {
    esp_sntp_stop(); esp_sntp_setoperatingmode(SNTP_OPMODE_POLL); esp_sntp_setservername(0, "pool.ntp.org"); esp_sntp_init(); applyTz();
    uint32_t t0 = millis();
    while (millis() - t0 < 10000) { if (esp_sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED && time(nullptr) >= 1735689600) { rfStatus = writeRtc(time(nullptr)) ? "NTP+RTC SYNCED" : "NTP OK"; timeSynced = ok = true; break; } delay(250); }
    esp_sntp_stop(); radioOff();
  }
  uiDirty = true; return ok;
}
static void sendGb(const String &msg) {
  if (!bleConn || !txChar) return;
  String m = msg + "\r\n"; bleBlueUntil = millis() + 60000UL;
  for (size_t i = 0; i < m.length(); i += 20) { size_t n = min((size_t)20, m.length() - i); txChar->setValue((const uint8_t *)m.c_str() + i, n); txChar->notify(); }
}
class SrvCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &) override { bleConn = true; bleJustConnected = true; bleBlueUntil = millis() + 60000UL; uiDirty = true; }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override { bleConn = false; bleBlueUntil = millis() + 60000UL; uiDirty = true; }
};
class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue(); rxBytes += v.size(); rxChunks++; bleBlueUntil = millis() + 60000UL;
    String chunk((const char *)v.data(), v.size());
    for (char ch : chunk) { if (ch == ';' || ch == '\n' || ch == '\r') { if (rxBuf.length()) rxBuf = ""; } else if ((rxBuf += ch).length() > 512) rxBuf = ""; }
  }
};
static void setupBle() {
  NimBLEDevice::init(DEVICE_NAME); NimBLEDevice::setMTU(247); NimBLEServer *srv = NimBLEDevice::createServer(); srv->setCallbacks(new SrvCb());
  NimBLEService *svc = srv->createService(SVC_UUID); txChar = svc->createCharacteristic(TX_UUID, NIMBLE_PROPERTY::NOTIFY);
  svc->createCharacteristic(RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR)->setCallbacks(new RxCb());
  NimBLEAdvertisementData adv; adv.setName(DEVICE_NAME); adv.addServiceUUID(NimBLEUUID(SVC_UUID));
  NimBLEDevice::getAdvertising()->setAdvertisementData(adv); NimBLEDevice::getAdvertising()->start(); bleInit = true;
}
static void updateClocks(uint32_t now) {
  if (timerRun) { uint32_t d = now - timerLast; if (d >= timerRemain) { timerRemain = 0; timerRun = false; pulseVibro(150); } else timerRemain -= d; }
  timerLast = now;
  if (swRun) swElapsed += now - swLast;
  swLast = now;
  if (pomoRun) {
    uint32_t d = now - pomoLast;
    if (d >= pomoRemain) { pomoBreak = !pomoBreak; pomoRemain = (pomoBreak ? 5 : 25) * 60000UL; pomoRun = false; pulseVibro(120); }
    else pomoRemain -= d;
  }
  pomoLast = now;
}
static void ledUpdate(uint32_t now) {
  static uint32_t last = 0; if (now - last < 120) return; last = now;
  if (now < ledPreviewUntil) { applyNotifyLeds(true, true, true, true); return; }
  if (mode == M_LEDTEST || mode == M_FLASH || mode == M_METRO || mode == M_SOS || mode == M_PARTY) return;
  if (digitalRead(CHRG_IN) == LOW) applyNotifyLeds((now % 2000) < 1200, false, false, false);
  else ledsDetachOff();
}
static void updateChargeTimer(uint32_t now, float vbat) {
  bool charging = (digitalRead(CHRG_IN) == LOW) && (mode != M_LEDTEST) && (mode != M_NAV);
  if (charging && !chargeActive) { chargeActive = true; chargeStartMs = now; if (screenSleeping) backlight(true); mode = M_CHARGE; cachedMode = (Mode)-1; uiDirty = true; }
  if (!charging && chargeActive) { chargeActive = false; lastActivity = now; if (brightIdx == 0) brightIdx = 4; backlight(true); if (mode == M_CHARGE) mode = M_WATCH; cachedMode = (Mode)-1; uiDirty = true; }
  (void)vbat;
}
static void formatChargeTime(char *out, size_t len) {
  if (chargeActive) { uint32_t el = (millis() - chargeStartMs) / 1000UL; snprintf(out, len, "CHG: %lum%02lus", (unsigned long)(el / 60), (unsigned long)(el % 60)); }
  else snprintf(out, len, "CHG: --");
}
static int daysFromCivil(int y, int m, int d) {
  y -= m <= 2; int era = (y >= 0 ? y : y - 399) / 400; unsigned yoe = y - era * 400, doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  return era * 146097 + (int)(yoe * 365 + yoe / 4 - yoe / 100 + doy) - 719468;
}
static bool writeRtc(time_t epoch) {
  struct tm t; gmtime_r(&epoch, &t); Wire.beginTransmission(RTC_ADDR); Wire.write(0x02);
  Wire.write(bin2bcd(t.tm_sec) & 0x7F); Wire.write(bin2bcd(t.tm_min) & 0x7F); Wire.write(bin2bcd(t.tm_hour) & 0x3F);
  Wire.write(bin2bcd(t.tm_mday) & 0x3F); Wire.write(bin2bcd(t.tm_wday & 0x07)); Wire.write(bin2bcd(t.tm_mon + 1) & 0x1F); Wire.write(bin2bcd((t.tm_year + 1900) % 100));
  rtcOk = Wire.endTransmission() == 0; return rtcOk;
}
static bool readRtc() {
  Wire.beginTransmission(RTC_ADDR); Wire.write(0x02);
  if (Wire.endTransmission(false) || Wire.requestFrom(RTC_ADDR, (uint8_t)7) != 7) return false;
  uint8_t sec = Wire.read(); if (sec & 0x80) return false;
  int s = bcd2bin(sec & 0x7F), mi = bcd2bin(Wire.read() & 0x7F), h = bcd2bin(Wire.read() & 0x3F), d = bcd2bin(Wire.read() & 0x3F);
  Wire.read(); int mo = bcd2bin(Wire.read() & 0x1F), y = bcd2bin(Wire.read()) + 2000;
  time_t e = (time_t)daysFromCivil(y, mo, d) * 86400 + h * 3600 + mi * 60 + s; if (e < 1700000000) return false;
  timeval tv{e, 0}; settimeofday(&tv, nullptr); applyTz(); timeSynced = rtcOk = true; return true;
}
static void recordSavedWifi(const String &ssid) {
  if (!ssid.length()) return;
  int found = -1;
  for (int i = 0; i < wifiCount; i++) if (wifiSsids[i] == ssid) { found = i; break; }
  if (found >= 0) {
    for (int i = found; i > 0; i--) wifiSsids[i] = wifiSsids[i - 1];
    wifiSsids[0] = ssid;
  } else {
    if (wifiCount < 8) wifiCount++;
    for (int i = wifiCount - 1; i > 0; i--) wifiSsids[i] = wifiSsids[i - 1];
    wifiSsids[0] = ssid;
  }
}
static void savePrefs() {
  prefs.begin("dionos", false); prefs.putBool("vib", vibOn); prefs.putInt("bri", brightIdx); prefs.putInt("lbri", ledBright);
  prefs.putInt("aoff", autoOffIdx); prefs.putInt("aslp", appSleepIdx); prefs.putInt("vstr", vibStr);
  prefs.putString("ssid", savedSsid); prefs.putString("pass", savedPass);
  prefs.putBool("antp", autoNtp); prefs.putInt("wcnt", wifiCount); prefs.putInt("theme", themeIdx); prefs.putUInt("rbest", reactBestMs);
  for (int i = 0; i < wifiCount; i++) prefs.putString((String("ws") + i).c_str(), wifiSsids[i]);
  prefs.end();
}
static void loadPrefs() {
  prefs.begin("dionos", true); vibOn = prefs.getBool("vib", true); brightIdx = prefs.getInt("bri", 4); ledBright = prefs.getInt("lbri", 2);
  autoOffIdx = prefs.getInt("aoff", 2); appSleepIdx = prefs.getInt("aslp", 2); vibStr = constrain(prefs.getInt("vstr", 1), 0, 2);
  savedSsid = prefs.getString("ssid", ""); savedPass = prefs.getString("pass", "");
  autoNtp = prefs.getBool("antp", true); wifiCount = constrain(prefs.getInt("wcnt", 0), 0, 8); themeIdx = constrain(prefs.getInt("theme", 0), 0, 8);
  reactBestMs = prefs.getUInt("rbest", 9999);
  for (int i = 0; i < wifiCount; i++) wifiSsids[i] = prefs.getString((String("ws") + i).c_str(), "");
  prefs.end();
  brightIdx = constrain(brightIdx, 1, 4); ledBright = constrain(ledBright, 0, 2); autoOffIdx = constrain(autoOffIdx, 0, 3); appSleepIdx = constrain(appSleepIdx, 0, 3);
  applyTheme(themeIdx);
}
static void radioOff() { if (wifiCloneActive) return; WiFi.disconnect(true); WiFi.mode(WIFI_OFF); if (bleInit) NimBLEDevice::getAdvertising()->start(); }
static bool joinWifi() {
  if (!savedSsid.length()) return false;
  if (bleInit) { NimBLEDevice::getAdvertising()->stop(); }
  WiFi.mode(WIFI_STA); WiFi.begin(savedSsid.c_str(), savedPass.c_str());
  uint32_t t0 = millis(); while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) delay(250);
  if (WiFi.status() == WL_CONNECTED) { wifiBlueUntil = millis() + 60000UL; return true; }
  radioOff(); return false;
}
static void sortScans() {
  std::sort(scans.begin(), scans.end(), [](const Scan &a, const Scan &b) { return a.rssi > b.rssi; });
  if (!scans.empty()) setLeds(constrain((scans[0].rssi + 90) / 12, 0, 4));
}
static void runWifiScan() {
  scans.clear(); wifiCur = 0; rfListCur = 0; rfDetailActive = false; drawScanProgress("WIFI SCAN", "SCANNING...", 20);
  if (bleInit) { NimBLEDevice::getAdvertising()->stop(); }
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true); lastWifi = max(n, 0);
  for (int i = 0; i < min(n, 12); i++) { String ssid = WiFi.SSID(i); if (ssid.length()) scans.push_back({ssid.substring(0, 12), ssid, WiFi.RSSI(i), WiFi.channel(i), WiFi.BSSIDstr(i), (int)WiFi.encryptionType(i)}); }
  WiFi.scanDelete(); radioOff(); sortScans(); rfStatus = String("APS: ") + (int)scans.size(); uiDirty = true;
}
static void runHardReset() { prefs.begin("dionos", false); prefs.clear(); prefs.end(); ESP.restart(); }

void setup() {
  bootReason = esp_reset_reason();
  ledcAttach(VIBRO, 5000, 8); ledcWrite(VIBRO, 0);
  pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, HIGH);
  for (int p : {LEVER_L, LEVER_R, LEVER_PUSH, BTN_BACK}) pinMode(p, INPUT_PULLDOWN);
  pinMode(CALIB_EN, OUTPUT); digitalWrite(CALIB_EN, LOW);
  pinMode(CHRG_IN, INPUT_PULLUP); pinMode(USB_DETECT, INPUT_PULLDOWN);
  Serial.begin(115200); analogReadResolution(12); analogSetPinAttenuation(BAT_ADC, ADC_11db);
  loadPrefs(); applyTz(); Wire.begin(I2C_SDA, I2C_SCL); readRtc();
  if (brightIdx == 0) { brightIdx = 4; savePrefs(); }
  pinMode(TFT_RST, OUTPUT); digitalWrite(TFT_RST, LOW); delay(120); digitalWrite(TFT_RST, HIGH); delay(240);
  bus->begin(8000000); canvas->begin(8000000);
  bus->beginWrite(); bus->writeCommand(0x11); bus->endWrite(); delay(10);
  tft->displayOn(); tft->invertDisplay(true); gfxReady = true; ledsDetachOff();
  gfx->fillScreen(BG); flushGfx();
  playBootIntro();
  backReleasedSinceBoot = (digitalRead(BTN_BACK) == LOW);
  lastActivity = timerLast = swLast = pomoLast = modeEnterAt = millis();
  uiDirty = true; cachedMode = (Mode)-1; render(millis()); flushGfx();
}

void loop() {
  uint32_t now = millis();
  if (!deferredBootInitDone && (now - modeEnterAt >= 1200UL)) {
    deferredBootInitDone = true; calibrateBatteryAdc(); setupBle();
    if (autoNtp && savedSsid.length() && digitalRead(CHRG_IN) == LOW) syncNtp(false);
    uiDirty = true;
  }
  updateChargeTimer(now, battVolts());
  serviceBleRadar(now);
  if (vibroOffAt && (int32_t)(now - vibroOffAt) >= 0) { vibroWrite(false); vibroOffAt = 0; }
  updateClocks(now); ledUpdate(now);

  if (metroRun && mode == M_METRO && (int32_t)(now - metroNext) >= 0) {
    pulseVibro(30); applyNotifyLeds(true, true, false, true); metroLedOffAt = now + 70UL;
    metroNext = now + (60000UL / max(30, metroBpm));
  }
  if (metroLedOffAt && (int32_t)(now - metroLedOffAt) >= 0) { ledsDetachOff(); metroLedOffAt = 0; }

  if (mode == M_BATGRAPH && (batHistN == 0 || (now % 5000UL < 100UL))) {
    if (batHistN < 48) batHist[batHistN++] = (uint8_t)battPct(battVolts());
  }

  bool backHeld = digitalRead(BTN_BACK) == HIGH;
  if (!backHeld) backReleasedSinceBoot = true;
  if (backHeld && backReleasedSinceBoot && now > 2500UL) {
    if (!backHoldStart) backHoldStart = now;
    else if (!backHoldTriggered && (now - backHoldStart >= 1800UL)) { backHoldTriggered = true; shutdownSystemNow(); }
  } else { backHoldStart = 0; backHoldTriggered = false; }

  uint32_t activeTimeout = AUTO_OFF[autoOffIdx];
  if (isAppOrRfMode(mode)) { uint32_t appFloor = APP_SLEEP_MS[appSleepIdx]; if (appFloor == 0) activeTimeout = 0; else if (activeTimeout == 0 || appFloor > activeTimeout) activeTimeout = appFloor; }
  if (!ringing && mode != M_CHARGE && mode != M_PARTY && mode != M_SOS && mode != M_OTA && !screenSleeping && activeTimeout && now - lastActivity >= activeTimeout) backlight(false);

  bool rep = false;
  for (int dir = 0; dir < 2; dir++) {
    Btn &b = dir == 0 ? bL : bR; int step = dir == 0 ? 1 : -1;
    if (!btnRepeat(b, now, rep)) continue;
    bool wasSleeping = wakeTouch(now); if (ringing) { ringing = false; continue; } if (wasSleeping) continue;
    if (!rep) pulseVibro(20);
    switch (mode) {
      case M_MENU: menuCur = wrap(menuCur + step, countOf(MENU)); break;
      case M_CLOCKS: clockCur = wrap(clockCur + step, countOf(CLOCKS)); break;
      case M_REPLY: replyCur = wrap(replyCur + step, countOf(REPLIES)); break;
      case M_RF_CAT: rfCatCur = wrap(rfCatCur + step, 4); break;
      case M_RF_MENU: rfCatIdx = wrap(rfCatIdx + step, RF_CAT_COUNTS[rfCatCur]); break;
      case M_APP_CAT: appCatCur = wrap(appCatCur + step, 5); break;
      case M_APPS: appCatIdx = wrap(appCatIdx + step, APP_CAT_COUNTS[appCatCur]); break;
      case M_OPTIONS: optCur = wrap(optCur + step, 14); break;
      case M_THEMES: themeCur = wrap(themeCur + step, 9); applyTheme(themeCur); break;
      case M_CALC: calcCur = wrap(calcCur - step, (int)strlen(CALC_KEYS)); break;
      case M_SUBNET: if (subnetStep < 4) subnetOct[subnetStep] = constrain(subnetOct[subnetStep] - step * (rep ? 10 : 1), 0, 255); else subnetCidr = constrain(subnetCidr - step, 0, 32); break;
      case M_HEX: hexVal = constrain(hexVal - step * (rep ? 16 : 1), 0, 65535); break;
      case M_METRO: metroBpm = constrain(metroBpm - step * (rep ? 5 : 1), 30, 240); break;
      case M_MORSE: if (morseQuiz) morseGuess = wrap(morseGuess + step, 26); else morseLetter = wrap(morseLetter + step, 26); break;
      case M_RESIST: { int mx = resistSel == 2 ? 7 : 10; resistBand[resistSel] = wrap(resistBand[resistSel] - step, mx); break; }
      case M_RF_RUN: if (!scans.empty() && !rfDetailActive) rfListCur = wrap(rfListCur + step, scans.size()); break;
      case M_WIFI_PICK: if (!scans.empty()) wifiCur = wrap(wifiCur + step, scans.size()); break;
      case M_WIFI_PASS: wifiPassCur = wrap(wifiPassCur + step, WIFI_PASS_PRESET_N); break;
      case M_WIFI_SAVED: if (wifiCount > 0) wifiSavedCur = wrap(wifiSavedCur + step, wifiCount); break;
      default: break;
    }
    uiDirty = true;
  }

  if (btnEdge(bPush, now)) {
    bool wasSleeping = wakeTouch(now);
    if (!wasSleeping) {
      pulseVibro(30);
      switch (mode) {
        case M_WATCH: case M_CHARGE: mode = M_MENU; break;
        case M_MENU: { static const Mode dest[] = {M_CLOCKS,M_PHONE,M_APP_CAT,M_TIME,M_SYS,M_RF_CAT,M_ALERTS,M_WATCH,M_OPTIONS}; if (menuCur == 7) sendGb("{\"t\":\"findPhone\",\"n\":true}"); mode = dest[menuCur]; break; }
        case M_APP_CAT: appCatIdx = 0; appHoverCur = -1; appDescActive = false; cachedMode = (Mode)-1; mode = M_APPS; break;
        case M_RF_CAT: rfCatIdx = 0; rfHoverCur = -1; rfDescActive = false; cachedMode = (Mode)-1; mode = M_RF_MENU; break;
        case M_CLOCKS: mode = clockCur == 0 ? M_TIMER : clockCur == 1 ? M_STOPWATCH : M_ALARM; break;
        case M_TIMER: timerRun = !timerRun; timerLast = now; break;
        case M_STOPWATCH: swRun = !swRun; swLast = now; break;
        case M_ALARM: alarmOn = !alarmOn; savePrefs(); break;
        case M_PHONE: musPlaying = !musPlaying; sendGb(musPlaying ? "{\"t\":\"music\",\"n\":\"play\"}" : "{\"t\":\"music\",\"n\":\"pause\"}"); break;
        case M_ALERTS: alertReply = true; replyCur = 0; cachedMode = (Mode)-1; mode = M_REPLY; break;
        case M_REPLY:
          if (replyCur < 5) sendGb(String("{\"t\":\"reply\",\"msg\":\"") + REPLIES[replyCur] + "\"}");
          mode = M_WATCH; break;
        case M_CAMERA:
          camFlashUntil = now + 220UL;
          sendGb("{\"t\":\"cam\",\"n\":\"snap\"}");
          pulseVibro(60); break;
        case M_TIME: if (savedSsid.length()) syncNtp(true); else { runWifiScan(); mode = M_WIFI_PICK; } break;
        case M_WIFI_PICK:
          if (!scans.empty()) {
            pendingWifiSsid = scans[wifiCur].full;
            pendingWifiEnc = scans[wifiCur].enc;
            if (pendingWifiEnc == 0) {
              savedSsid = pendingWifiSsid; savedPass = ""; recordSavedWifi(savedSsid); savePrefs();
              rfStatus = "OPEN SAVED"; mode = M_TIME;
            } else {
              wifiPassCur = 0; cachedMode = (Mode)-1; mode = M_WIFI_PASS;
            }
          }
          break;
        case M_WIFI_PASS: {
          const char *preset = WIFI_PASS_PRESETS[wifiPassCur];
          savedSsid = pendingWifiSsid;
          savedPass = (strcmp(preset, "CLEAR") == 0) ? String("") : String(preset);
          recordSavedWifi(savedSsid); savePrefs();
          rfStatus = savedPass.length() ? "PASS SAVED" : "NO PASS";
          mode = M_TIME; break;
        }
        case M_WIFI_SAVED:
          if (wifiCount > 0) {
            savedSsid = wifiSsids[wifiSavedCur];
            rfStatus = "SELECTED"; mode = M_TIME;
          }
          break;
        case M_RF_MENU: runRfToolById(RF_CAT_ITEMS[rfCatCur][rfCatIdx]); break;
        case M_RF_RUN:
          if (rfCur == 0 && !scans.empty()) { rfDetailActive = !rfDetailActive; cachedMode = (Mode)-1; }
          else if (rfCur == 2) { lastRadarScanAt = 0; runBleScan(); }
          else if (rfCur == 9 && !scans.empty()) runGattProbeTarget(scans[rfListCur]);
          else if (rfCur == 16 && !scans.empty()) runDnsLookupTarget(scans[rfListCur].full);
          break;
        case M_APPS: openAppById(APP_CAT_ITEMS[appCatCur][appCatIdx]); break;
        case M_CROWD: runBleScan(); mode = M_CROWD; break;
        case M_SOS: sosStrobe = !sosStrobe; break;
        case M_OTA: runGitHubOta(); break;
        case M_REACT:
          if (reactState == 0 || reactState == 3 || reactState == 4) { reactState = 1; reactGoAt = now + 1500UL + (esp_random() % 2800UL); }
          else if (reactState == 1) reactState = 4;
          else if (reactState == 2) { reactResultMs = now - reactGoAt; if (reactResultMs < reactBestMs) { reactBestMs = reactResultMs; savePrefs(); } reactState = 3; }
          break;
        case M_METRO: {
          uint32_t dt = now - metroTapLast;
          if (metroTapLast && dt >= 250UL && dt <= 2000UL) { metroBpm = constrain((int)(60000UL / dt), 30, 240); metroRun = true; metroNext = now + (60000UL / metroBpm); }
          else { metroRun = !metroRun; metroNext = now; }
          metroTapLast = now; applyNotifyLeds(true, true, false, true); metroLedOffAt = now + 70UL;
          break;
        }
        case M_MORSE:
          if (morseQuiz) { pulseVibro(morseGuess == morseLetter ? 50 : 140); morseQuiz = false; }
          else { pulseVibro(70); morseQuiz = true; morseGuess = morseLetter; }
          break;
        case M_CALC: { char k = CALC_KEYS[calcCur]; if (k == 'C') { calcExpr = ""; calcResult = ""; } else if (k == '<') { if (calcExpr.length()) calcExpr.remove(calcExpr.length() - 1); } else if (k == '=') { calcResult = calcExpr; } else calcExpr += k; break; }
        case M_SUBNET: subnetStep = wrap(subnetStep + 1, 5); break;
        case M_POMO: pomoRun = !pomoRun; pomoLast = now; break;
        case M_PASSGEN: { static const char *CS = "ABCDEFGHJKLMNPQRSTUVWXYZabcdefghijkmnpqrstuvwxyz23456789!@#$%"; genPass = ""; for (int i = 0; i < 20; i++) genPass += CS[esp_random() % strlen(CS)]; break; }
        case M_DICE: diceVal = 1 + esp_random() % 6; coinVal = esp_random() % 2; pulseVibro(40); break;
        case M_RESIST: resistSel = wrap(resistSel + 1, 3); break;
        case M_LEDTEST: ledBright = wrap(ledBright + 1, 3); savePrefs(); break;
        case M_THEMES: applyTheme(themeCur); savePrefs(); mode = M_OPTIONS; break;
        case M_OPTIONS:
          if (optCur == 0) { runWifiScan(); mode = M_WIFI_PICK; }
          else if (optCur == 1) { wifiSavedCur = 0; cachedMode = (Mode)-1; mode = M_WIFI_SAVED; }
          else if (optCur == 2) { autoNtp = !autoNtp; savePrefs(); }
          else if (optCur == 3) { themeCur = themeIdx; cachedMode = (Mode)-1; mode = M_THEMES; }
          else if (optCur == 4) { vibOn = !vibOn; savePrefs(); }
          else if (optCur == 5) { vibStr = wrap(vibStr + 1, 3); savePrefs(); pulseVibro(60); }
          else if (optCur == 6) { brightIdx = wrap(brightIdx + 1, 5); savePrefs(); backlight(brightIdx > 0); }
          else if (optCur == 7) { ledBright = wrap(ledBright + 1, 3); savePrefs(); ledPreviewUntil = now + 1500; }
          else if (optCur == 8) { autoOffIdx = wrap(autoOffIdx + 1, 4); savePrefs(); }
          else if (optCur == 9) { appSleepIdx = wrap(appSleepIdx + 1, 4); savePrefs(); }
          else if (optCur == 10) { otaStatus = "CLK: START"; otaPct = -1; cachedMode = (Mode)-1; mode = M_OTA; }
          else if (optCur == 11) runHardReset();
          else if (optCur == 12) ESP.restart();
          else { backlight(false); mode = M_WATCH; }
          break;
        default: break;
      }
      uiDirty = true;
    }
  }

  if (btnEdge(bBack, now) && !backHoldTriggered) {
    bool wasSleeping = wakeTouch(now);
    if (!wasSleeping) {
      pulseVibro(20);
      if (mode == M_WIFI_PASS) { cachedMode = (Mode)-1; mode = M_WIFI_PICK; }
      else if (mode == M_WIFI_SAVED && wifiCount > 0) {
        for (int i = wifiSavedCur; i < wifiCount - 1; i++) wifiSsids[i] = wifiSsids[i + 1];
        wifiCount--;
        if (wifiSavedCur >= wifiCount) wifiSavedCur = max(0, wifiCount - 1);
        savePrefs(); cachedMode = (Mode)-1;
      }
      else if (mode == M_REPLY) mode = M_ALERTS;
      else if (mode == M_OTA && !otaBusy) mode = M_OPTIONS;
      else if (mode == M_PHONE) mode = M_MENU;
      else if (mode == M_RF_RUN && rfDetailActive) { rfDetailActive = false; cachedMode = (Mode)-1; }
      else if (mode == M_THEMES) { applyTheme(themeCur); savePrefs(); mode = M_OPTIONS; }
      else if (mode == M_TIMER || mode == M_STOPWATCH || mode == M_ALARM) mode = M_CLOCKS;
      else if (mode == M_CLOCKS || mode == M_OPTIONS || mode == M_APP_CAT || mode == M_RF_CAT) mode = M_MENU;
      else if (mode == M_WIFI_PICK || mode == M_WIFI_SAVED) mode = M_OPTIONS;
      else if (mode == M_FLASH || mode == M_SOS) { backlight(true); allLedsOff(); mode = M_APPS; }
      else if (isAppOrRfMode(mode) && mode != M_APPS && mode != M_RF_RUN) { metroRun = false; probeTopLedsDigital(0, false); allLedsOff(); mode = M_APPS; appHoverSince = now; appHoverCur = appCur; appDescActive = false; }
      else if (mode == M_APPS) mode = M_APP_CAT;
      else if (mode == M_RF_RUN) { mode = M_RF_MENU; setLeds(0); }
      else if (mode == M_RF_MENU) mode = M_RF_CAT;
      else mode = mode != M_WATCH ? M_WATCH : M_MENU;
      uiDirty = true;
    }
  }

  if (now - lastTick >= 60) { render(now); lastTick = now; if (canvasHash() != fbHash) flushGfx(); }
  if (screenSleeping && !bleConn && !vibroOffAt && !wifiCloneActive) {
    if (!advStoppedForSleep) { if (bleInit) { NimBLEDevice::getAdvertising()->stop(); } radioOff(); advStoppedForSleep = true; }
  } else if (advStoppedForSleep && bleInit && !bleConn && !screenSleeping) {
    NimBLEDevice::getAdvertising()->start(); advStoppedForSleep = false;
  }
  delay(screenSleeping ? 50 : 10);
}
