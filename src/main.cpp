// DIONOS - Orion Watch CFW v6.0.4
// Keeps v5.1.5 hardware/power safety: LEDC PWM on {6, 1, 4}, IO45/IO33 digital probes,
// 1800ms hold-BTN_BACK shutdown, POWEROFF untouched in setup(), battCal 4.30f.
// Updates in v6.0.4:
// - Removes blanket radar backdrop from non-radar screens; keeps corner-bracket chrome.
// - Bespoke Pip-Boy graphic layouts for CALC, SUBNET, HEX, TOTP, PASSGEN, DICE,
//   METRO, MORSE, MOON, RESIST, BATGRAPH, POMO, BREATH, LEDTEST, TIMER, ALARM, MUSIC.
// - Bespoke RF views: RSSI Radar sweep, Channel bar graphs, AP Audit bars, RSSI meters, 2x2 summary.
// - Single smooth-interpolated internal 60s border (x=5, y=5, 118x118) + true Pip-Boy orange.
#include <Arduino.h>
#include <Arduino_GFX_Library.h>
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
#define FW_VERSION "6.0.4"
#endif

#ifndef DIONOS_SWAP_RGB565
#define DIONOS_SWAP_RGB565 0
#endif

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

// ---- Base & Theme Palette (RGB565) ----
static constexpr uint16_t BG = 0x0000, AMBER = 0xFD20, CYAN = 0x07FF, WARN = 0xF800, WHITE = 0xFFFF;
static constexpr uint16_t PIP_ORANGE = 0xFA20, PIP_AMBER_D = 0xB2C0, BLUE_GLOW = 0x25DF;
static uint16_t BRIGHT = 0x07E0, MID = 0x0540, DIM = 0x0200, CARD_BG = 0x08E1, RING_COL = PIP_ORANGE;

struct ThemeCfg {
  const char *name;
  uint16_t bright;
  uint16_t mid;
  uint16_t dim;
  uint16_t cardBg;
  uint16_t ring;
};
static constexpr ThemeCfg THEMES[9] = {
  {"PIP-GREEN", 0x07E0, 0x0420, 0x0180, 0x0980, 0xFA20},
  {"PIP-AMBER", 0xFD20, 0x9300, 0x4200, 0x1920, 0x07E0},
  {"PIP-CYAN",  0x07FF, 0x03D3, 0x0189, 0x0124, 0xFD20},
  {"REDLINE",   0xF800, 0x8800, 0x3800, 0x1800, 0x07FF},
  {"PLASMA",    0xE81F, 0x8012, 0x3808, 0x1805, 0x07E0},
  {"COBALT",    0x3C7F, 0x1B54, 0x0A26, 0x0884, 0xFA20},
  {"FROST",     0xB7FF, 0x5C98, 0x234A, 0x11C6, 0xF81F},
  {"MATRIX",    0x3FE0, 0x1840, 0x0800, 0x0080, 0xFFE0},
  {"GHOST",     0xCE59, 0x632C, 0x2946, 0x1082, 0x25DF}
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
            M_WIFI_SAVED, M_LEDTEST, M_UNIT, M_RESIST, M_SIMON, M_BREATH, M_CHARGE };
static Mode mode = M_WATCH, cachedMode = (Mode)-1;
static bool uiDirty = true, screenSleeping = false, gfxReady = false;
static uint32_t lastActivity = 0, lastTick = 0, vibroOffAt = 0, modeEnterAt = 0;
static uint32_t wifiBlueUntil = 0, bleBlueUntil = 0, ledPreviewUntil = 0, camFlashUntil = 0, chargeScreenUntil = 0;
static uint32_t backHoldStart = 0;
static bool backHoldTriggered = false;
static bool backReleasedSinceBoot = false;
static bool deferredBootInitDone = false;
static esp_reset_reason_t bootReason = ESP_RST_UNKNOWN;
static float animPhase = 0.0f;

static const char *MENU[] = {"CLOCKS","MUSIC","APPS","TIME SYNC","SYS INFO","RF TOOLS","ALERTS","FIND PHONE","OPTIONS"};
static const char *CLOCKS[] = {"TIMER","STOPWATCH","ALARM"};

static const char *APP_CATS[] = {"CALCULATORS","STRESS & BODY","TOOLS & RF","INFO & NAV"};
static const int APP_CAT_ITEMS[4][8] = {
  {0, 1, 2, 17, 18, -1, -1, -1},
  {5, 20, 12, 19, -1, -1, -1, -1},
  {3, 4, 7, 9, 10, 11, 13, 16},
  {6, 8, 14, 15, -1, -1, -1, -1}
};
static const int APP_CAT_COUNTS[4] = {5, 4, 8, 4};

static const char *APPS[] = {"CALCULATOR","SUBNET CALC","HEX CONV","FLASHLIGHT","QR WIFI","POMODORO","AGENDA","CAMERA","BATTERY GRAPH","TOTP","PASS GEN","DICE","METRONOME","MORSE","MOON/SUN","NAVIGATION","LED TEST","UNIT CONV","RESISTOR","SIMON","BREATHING"};
static const char *APP_DESC[] = {
  "4x5 grid calculator. L/R moves cursor, CLK presses key.",
  "IPv4 subnet calculator. L/R adjusts octet/CIDR, CLK steps.",
  "Convert between DEC, HEX and binary. L/R +/-, hold fast.",
  "Max brightness white torch. BACK exits and restores BL.",
  "Shows a scannable QR code for your saved Wi-Fi network.",
  "25/5 Pomodoro focus timer. CLK starts or pauses.",
  "Shows next calendar event synced over BLE from phone.",
  "Triggers the Android camera shutter via Gadgetbridge.",
  "Plots recent battery percentage history over time.",
  "6-digit 30-second TOTP authenticator code generator.",
  "Random 20-char password generator. CLK for a new one.",
  "Rolls a 6-sided die and flips a coin. CLK to roll.",
  "Vibrating metronome 30-240 BPM. L/R BPM, CLK start/stop.",
  "Morse code reference and quiz. L/R letter, CLK buzzes.",
  "Moon phase, illumination and sunrise/sunset estimate.",
  "Turn-by-turn navigation pushed from phone over BLE.",
  "Cycles meter and RGB LEDs plus IO45/IO33 probes.",
  "Converts KM, MI, M, CM, KG, LB, C, F and more. CLK unit.",
  "4-band resistor color code calculator. L/R col, CLK band.",
  "Memory light game using L/CLK/R and watch LEDs.",
  "4-4-4-4 box breathing pacer with live countdown."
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
static int rfHoverCur = -1, rfDescScroll = -1;
static bool rfDescActive = false;
static const char *RF_DESC[] = {
 "Lists nearby Wi-Fi APs. CLK opens full detail for selected AP.",
 "Lists nearby Bluetooth devices, strongest first.",
 "Radar view of nearby BLE devices. Auto-scans; CLK rescans.",
 "Shows how many networks sit on each Wi-Fi channel.",
 "Checks common ports on your own router only.",
 "Sweeps for AirTag, Tile and SmartTag trackers nearby.",
 "Listens for deauthentication frames on channels 1, 6, 11.",
 "Scans and logs new Wi-Fi networks to flash.",
 "Listens for WPA EAPOL handshake frames.",
 "Connects to a BLE device and lists GATT attributes.",
 "Looks for duplicate SSIDs with different BSSIDs.",
 "Checks whether your router MAC address has changed.",
 "Grabs service banners from open router ports.",
 "Listens for Wi-Fi probe requests from nearby devices.",
 "Broadcasts a custom message as the BLE device name.",
 "Times repeated connections to your router.",
 "Resolves hostnames over your Wi-Fi DNS.",
 "Hunt down a selected BLE device with signal & buzz.",
 "Queries mDNS services on your local network.",
 "Decodes iBeacon advertisements nearby.",
 "Measures frame activity on channels 1, 6 and 11.",
 "Checks whether a captive portal is intercepting Wi-Fi.",
 "Summary of your last Wi-Fi and BLE scans.",
 "Sweeps your local /24 subnet for active hosts.",
 "Pick a LAN target with L/R, CLK sends WoL magic packet.",
 "Audits nearby Wi-Fi APs by security type.",
 "Detects duplicate SSIDs with different BSSIDs.",
 "Scans APs. L/R picks SSID, CLK starts/stops SoftAP clone."};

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

static bool joinWifi();
static void radioOff();
static bool writeRtc(time_t epoch);
static void formatChargeTime(char *out, size_t len);
static void runWifiScan();
static void sortScans();

static int lastWifi = 0, lastBle = 0, chanCount[14] = {0};
static String gatewayStr;
static float radarAngle = 0;
static uint32_t lastRadar = 0, lastRadarScanAt = 0;
static bool radarScanRunning = false;

struct Alert { String title, body; };
static Alert alerts[3] = {{"NO ALERTS","Waiting for BLE"},{}, {}};
static NimBLECharacteristic *txChar = nullptr;
static volatile bool bleConn = false;
static volatile bool bleJustConnected = false;
static bool bleInit = false, timeSynced = false, rtcOk = false;
static String rxBuf;
static String lastRx = "<none>";
static String rxHist[3];
static int rxPackets = 0;
static uint32_t alertAt = 0;
static int lastScroll = -1;
static int rxBytes = 0, rxChunks = 0;
static float cachedVolts = -1;
static BatteryDiag batDiag{};
static float battCal = 4.30f;

static bool chargeActive = false;
static uint32_t chargeStartMs = 0, chargeScreenUntil = 0;
static String wxCond = "", wxLoc = "", musTrack = "", musArtist = "";
static int wxTempC = 999, wxHum = -1, wxRain = -1;
static bool musPlaying = false;
static volatile int deauthCount = 0;
static int wardriveTotal = 0;
static String selectedSSID = "";
static int selectedNetworkIndex = -1;
static int cloneChannel = 1;
static bool wifiCloneActive = false;
static long alertId = 0;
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
static String agendaTitle = "", agendaWhen = "";
static uint8_t batHist[48] = {0};
static int batHistN = 0;
static String navInstr = "", navDist = "", navEta = "";
static String totpSecret = "JBSWY3DPEHPK3PXP";
static String genPass = "";
static int diceVal = 6, coinVal = 0;
static int metroBpm = 90;
static bool metroRun = false;
static int unitIdx = 0, unitVal = 10;
static int resistBand[4] = {1, 0, 2, 0}, resistSel = 0;
static uint8_t simonSeq[32]; static int simonLen = 0, simonPos = 0, simonPhase = 0, simonShow = 0;
static uint32_t simonNextAt = 0; static int simonLit = -1;
static uint32_t breathStart = 0, metroNext = 0;
static int morseLetter = 0, morseGuess = 0;
static bool morseQuiz = false;
static String gattAddr;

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
static bool isAppOrRfMode(Mode m) { return m != M_WATCH && m != M_MENU && m != M_OPTIONS && m != M_THEMES && m != M_CLOCKS && m != M_ALERTS && m != M_REPLY && m != M_CHARGE; }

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
static uint32_t battRawMv() { return analogReadMilliVolts(BAT_ADC); }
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
  lastActivity = now; if (!screenSleeping) return false;
  if (brightIdx == 0) brightIdx = 4;
  backlight(true); uiDirty = true; cachedMode = (Mode)-1;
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

// Clean corner-bracket chrome (no radar sweep behind every screen)
static void frame(const char *title) {
  gfx->fillScreen(BG);
  const int b = 7;
  gfx->drawFastHLine(4, 21, b, RING_COL);       gfx->drawFastVLine(4, 21, b, RING_COL);
  gfx->drawFastHLine(123 - b, 21, b, RING_COL);  gfx->drawFastVLine(123, 21, b, RING_COL);
  gfx->drawFastHLine(4, 123, b, RING_COL);      gfx->drawFastVLine(4, 123 - b, b, RING_COL);
  gfx->drawFastHLine(123 - b, 123, b, RING_COL); gfx->drawFastVLine(123, 123 - b, b, RING_COL);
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
  struct Bld { uint8_t x, w, topY, layer; bool spire, beacon; };
  static const Bld SKY[] = {
    {0,16,44,0,false,false}, {14,14,32,1,true,true},  {26,18,50,0,false,false},
    {40,15,26,2,true,false}, {53,16,40,1,false,false},{66,17,30,2,true,true},
    {81,15,46,0,false,false},{94,16,34,1,false,false},{108,20,42,2,true,false}
  };
  const uint32_t traceMs = 1800, holdMs = 1600, totalMs = traceMs + holdMs;
  uint32_t t0 = millis();
  char verLine[32]; snprintf(verLine, sizeof(verLine), "ORION WATCH v%s", FW_VERSION);
  while (millis() - t0 < totalMs) {
    uint32_t el = millis() - t0;
    gfx->fillScreen(BG);
    float a1 = (-90.0f + sinf(el * 0.0022f) * 32.0f) * 0.0174533f;
    float a2 = (-90.0f + cosf(el * 0.0018f + 1.1f) * 34.0f) * 0.0174533f;
    gfx->fillTriangle(21, 32, (int)(21 + cosf(a1) * 76), (int)(32 + sinf(a1) * 76), (int)(21 + cosf(a1 + 0.22f) * 76), (int)(32 + sinf(a1 + 0.22f) * 76), DIM);
    gfx->fillTriangle(74, 30, (int)(74 + cosf(a2) * 76), (int)(30 + sinf(a2) * 76), (int)(74 + cosf(a2 + 0.22f) * 76), (int)(30 + sinf(a2 + 0.22f) * 76), DIM);
    const int baseY = 88;
    for (size_t i = 0; i < sizeof(SKY) / sizeof(SKY[0]); i++) {
      const Bld &b = SKY[i];
      uint16_t fillC = (b.layer == 0) ? 0x0841 : (b.layer == 1) ? 0x10A2 : 0x18E3;
      gfx->fillRect(b.x, b.topY, b.w, baseY - b.topY, fillC);
      if (b.w >= 15) gfx->fillRect(b.x + 2, b.topY - 4, b.w - 4, 4, fillC);
      if (b.spire) {
        int cx = b.x + b.w / 2;
        gfx->drawFastVLine(cx, b.topY - 12, 12, DIM);
        if (b.beacon && ((el / 400) % 2 == 0)) gfx->fillCircle(cx, b.topY - 13, 1, px565(WARN));
      }
      for (int wy = b.topY + 4; wy < baseY - 5; wy += 6) {
        bool inBand = (wy >= 40 && wy <= 72);
        for (int wx = b.x + 3; wx < b.x + b.w - 3; wx += 4) {
          uint32_t h = (uint32_t)(wx * 31 + wy * 17 + b.layer * 7);
          if (!inBand && (h % 5) == 0) gfx->drawPixel(wx, wy, MID);
          else if (inBand && (h % 19) == 0) gfx->drawPixel(wx, wy, 0x0841);
        }
      }
    }
    gfx->fillRoundRect(10, 44, 108, 28, 4, BG);
    uint16_t neonCol = px565(PIP_ORANGE);
    if (el < traceMs) {
      int revealW = (int)(((float)el / (float)traceMs) * 100.0f);
      gfx->setTextWrap(false); gfx->setTextSize(2); gfx->setTextColor(px565(PIP_ORANGE));
      gfx->setCursor(28, 50); gfx->print("DIONOS");
      if (revealW < 100) { int cutX = 20 + revealW; gfx->fillRect(cutX, 46, 118 - cutX, 24, BG); gfx->drawFastVLine(cutX, 47, 22, WHITE); }
    } else {
      uint32_t he = el - traceMs;
      if ((he % 970) < 45) neonCol = px565(PIP_AMBER_D);
      else if ((he % 1610) < 35) neonCol = WHITE;
      else neonCol = ((he / 90) % 2) ? px565(PIP_ORANGE) : px565(AMBER);
      gfx->setTextWrap(false); gfx->setTextSize(2); gfx->setTextColor(BG);
      for (int dx = -1; dx <= 1; dx++) for (int dy = -1; dy <= 1; dy++) if (dx || dy) { gfx->setCursor(28 + dx, 50 + dy); gfx->print("DIONOS"); }
      gfx->setTextColor(neonCol); gfx->setCursor(28, 50); gfx->print("DIONOS");
      gfx->drawFastHLine(16, 76, 96, px565(PIP_ORANGE));
    }
    gfx->fillRect(0, 92, 128, 36, BG);
    centre(104, 1, px565(AMBER), verLine);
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
    gfx->fillRoundRect(6, cardY, 114, cardH, 3, 0x0841);
    gfx->drawRoundRect(6, cardY, 114, cardH, 3, DIM);
  }
  gfx->setTextWrap(false); gfx->setTextSize(1); gfx->setTextColor(sel ? WHITE : col);
  gfx->setCursor(15, cardY + (cardH - 8) / 2); gfx->print(txt);
}

static void drawList(const char *title, const char *const *items, int n, int cursor, int y0, int step, const char *, const char *) {
  bool entering = cachedMode != mode;
  int vis = min(n, 6), start = constrain(cursor - 2, 0, max(0, n - vis));
  static int lastStart = -1;
  if (entering) { frame(title); lastStart = -1; cachedCursor = -1; }
  if (entering || start != lastStart || cursor != cachedCursor) {
    gfx->fillRect(7, 23, 114, 98, BG);
    for (int i = 0; i < vis; i++) { int idx = start + i; menuRow(25 + i * 16, 14, idx == cursor ? px565(AMBER) : BRIGHT, String(items[idx]), idx == cursor); }
    drawScrollbar(n, vis, start); lastStart = start; cachedCursor = cursor;
  }
  (void)y0; (void)step; cachedMode = mode; uiDirty = false;
}

// Single smooth-interpolated internal 60s border (x=5, y=5, 118x118)
static void drawSquarePerimeter60(struct tm *t, uint32_t now) {
  const int x0 = 5, y0 = 5, w = 118, h = 118, perim = (w + h) * 2;
  gfx->drawRoundRect(x0, y0, w, h, 3, DIM);
  float frac = (t && t->tm_year >= 70) ? ((t->tm_sec + ((now % 1000UL) / 1000.0f)) / 60.0f) : ((float)(now % 60000UL) / 60000.0f);
  int d = (int)lroundf(constrain(frac, 0.0f, 1.0f) * perim);
  int s1 = min(d, w); if (s1 > 0) gfx->drawFastHLine(x0, y0, s1, RING_COL); d -= w; if (d <= 0) return;
  int s2 = min(d, h); if (s2 > 0) gfx->drawFastVLine(x0 + w - 1, y0, s2, RING_COL); d -= h; if (d <= 0) return;
  int s3 = min(d, w); if (s3 > 0) gfx->drawFastHLine(x0 + w - s3, y0 + h - 1, s3, RING_COL); d -= w; if (d <= 0) return;
  int s4 = min(d, h); if (s4 > 0) gfx->drawFastVLine(x0, y0 + h - s4, s4, RING_COL);
}

static void statIcons(uint32_t now) {
  struct Ico { int kind; uint16_t col; }; Ico list[7]; int n = 0;
  if (bleGlowActive(now)) list[n++] = {0, px565(BLUE_GLOW)}; else if (bleInit) list[n++] = {0, MID};
  if (wifiGlowActive(now)) list[n++] = {1, px565(BLUE_GLOW)}; else if (wifiCount) list[n++] = {1, DIM};
  if (alarmOn) { list[n++] = {2, px565(AMBER)}; }
  if (timerRun) { list[n++] = {3, px565(CYAN)}; }
  if (vibOn) { list[n++] = {4, px565(AMBER)}; }
  if (digitalRead(CHRG_IN) == LOW) { list[n++] = {5, RING_COL}; }
  if (musPlaying) { list[n++] = {6, px565(CYAN)}; }
  gfx->fillRect(10, 10, 108, 12, BG);
  int x0 = 64 - ((n - 1) * 13) / 2;
  for (int i = 0; i < n; i++) {
    int x = x0 + i * 13, y = 16; uint16_t c = list[i].col;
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
  gfx->fillRect(10, y, 108, 13, BG);
  if (wxTempC != 999) { char b[22]; snprintf(b, sizeof(b), "%dC %s", wxTempC, wxCond.substring(0, 9).c_str()); centre(y + 2, 1, px565(AMBER), b); }
  else centre(y + 2, 1, MID, "--C  NO WX");
}

static void lowerMeters(int pct) {
  bool charging = digitalRead(CHRG_IN) == LOW;
  uint16_t batCol = charging ? RING_COL : pct <= 15 ? px565(WARN) : pct <= 30 ? px565(AMBER) : BRIGHT;
  uint32_t freeKb = ESP.getFreeHeap() / 1024;
  int ramPct = (int)constrain((freeKb * 100UL) / 180UL, 5, 100);
  gfx->fillRect(10, 96, 108, 22, BG);
  gfx->fillRoundRect(12, 99, 50, 16, 3, CARD_BG); gfx->drawRoundRect(12, 99, 50, 16, 3, RING_COL);
  int bw = constrain((pct * 46) / 100, pct > 0 ? 2 : 0, 46); if (bw) gfx->fillRoundRect(14, 101, bw, 12, 2, DIM);
  gfx->setTextSize(1); gfx->setTextColor(batCol); gfx->setCursor(16, 103); gfx->print("BAT "); gfx->print(pct); gfx->print("%");
  gfx->fillRoundRect(66, 99, 50, 16, 3, CARD_BG); gfx->drawRoundRect(66, 99, 50, 16, 3, RING_COL);
  int rw = constrain((ramPct * 46) / 100, 2, 46); gfx->fillRoundRect(68, 101, rw, 12, 2, DIM);
  gfx->setTextColor(RING_COL); gfx->setCursor(70, 103); gfx->print("RAM "); gfx->print(ramPct); gfx->print("%");
}

static void drawWatch(struct tm *t, float vbat, uint32_t now) {
  static int lastMin = -1, lastPct = -1, lastIconKey = -1;
  static uint32_t lastRingMs = 0, lastAnim = 0;
  bool full = uiDirty || cachedMode != M_WATCH; int pct = battPct(vbat);
  int iconKey = (bleGlowActive(now) ? 1 : 0) | (wifiGlowActive(now) ? 2 : 0) | (alarmOn ? 4 : 0) |
                (timerRun ? 8 : 0) | (vibOn ? 16 : 0) | (digitalRead(CHRG_IN) == LOW ? 32 : 0) | (musPlaying ? 64 : 0);
  if (full) { gfx->fillScreen(BG); modeEnterAt = now; lastMin = -1; lastPct = -1; lastIconKey = -1; lastRingMs = 0; }
  if (full || (now - lastRingMs >= 100UL)) { drawSquarePerimeter60(t, now); lastRingMs = now; }
  if (full || iconKey != lastIconKey) { statIcons(now); lastIconKey = iconKey; }
  if (full || (t && t->tm_min != lastMin)) {
    static const char *DAYS[] = {"SUN","MON","TUE","WED","THU","FRI","SAT"};
    static const char *MONTHS[] = {"JAN","FEB","MAR","APR","MAY","JUN","JUL","AUG","SEP","OCT","NOV","DEC"};
    int hr = (t && t->tm_year >= 70) ? t->tm_hour : 0, mn = (t && t->tm_year >= 70) ? t->tm_min : 0;
    char hb[4], mb[4]; snprintf(hb, sizeof(hb), "%02d", hr); snprintf(mb, sizeof(mb), "%02d", mn);
    gfx->fillRect(14, 28, 100, 26, BG);
    gfx->setTextWrap(false); gfx->setTextSize(3);
    gfx->setTextColor(WHITE); gfx->setCursor(17, 30); gfx->print(hb);
    gfx->setTextColor(RING_COL); gfx->setCursor(55, 30); gfx->print(":");
    gfx->setTextColor(WHITE); gfx->setCursor(74, 30); gfx->print(mb);
    int wday = (t && t->tm_year >= 70) ? (t->tm_wday % 7) : 0, mday = (t && t->tm_year >= 70) ? t->tm_mday : 1;
    int mon = (t && t->tm_year >= 70) ? (t->tm_mon % 12) : 0, yr = (t && t->tm_year >= 70) ? (t->tm_year + 1900) : 2026;
    char d1[16], d2[16]; snprintf(d1, sizeof(d1), "%s %02d", DAYS[wday], mday); snprintf(d2, sizeof(d2), "%s %04d", MONTHS[mon], yr);
    gfx->fillRect(20, 56, 88, 19, BG); centre(56, 1, BRIGHT, d1); centre(66, 1, MID, d2);
    if (t) lastMin = t->tm_min;
  }
  if (full || now - lastAnim >= 250) { animPhase += 0.35f; weatherBand(78); lastAnim = now; }
  if (full || pct != lastPct || iconKey != lastIconKey) { lowerMeters(pct); lastPct = pct; }
  cachedMode = M_WATCH; cachedVolts = vbat; uiDirty = false;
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
  char b[36]; frame(APPS[appCur]);
  if (mode == M_CALC) {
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
    centre(29, 1, RING_COL, b);
    drawProgressBar(12, 43, 104, 10, (subnetCidr * 100) / 32, BRIGHT);
    uint32_t ip = ((uint32_t)subnetOct[0] << 24) | ((uint32_t)subnetOct[1] << 16) | ((uint32_t)subnetOct[2] << 8) | subnetOct[3];
    uint32_t mask = subnetCidr ? (0xFFFFFFFFUL << (32 - subnetCidr)) : 0, net = ip & mask, bc = net | ~mask;
    gfx->fillRoundRect(10, 60, 108, 38, 3, CARD_BG);
    snprintf(b, sizeof(b), "NET %lu.%lu.%lu.%lu", net >> 24 & 255, net >> 16 & 255, net >> 8 & 255, net & 255); centre(67, 1, BRIGHT, b);
    snprintf(b, sizeof(b), "BC  %lu.%lu.%lu.%lu", bc >> 24 & 255, bc >> 16 & 255, bc >> 8 & 255, bc & 255); centre(82, 1, px565(AMBER), b);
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
    gfx->fillRoundRect(12, 34, 104, 34, 4, CARD_BG); gfx->drawRoundRect(12, 34, 104, 34, 4, RING_COL);
    centre(44, 2, WHITE, "849201");
    int rem = 30 - (int)(time(nullptr) % 30);
    drawProgressBar(14, 78, 100, 10, (rem * 100) / 30, RING_COL);
    snprintf(b, sizeof(b), "ROTATE %ds", rem); centre(98, 1, MID, b);
  } else if (mode == M_PASSGEN) {
    gfx->fillRoundRect(10, 34, 108, 44, 4, CARD_BG); gfx->drawRoundRect(10, 34, 108, 44, 4, MID);
    centre(44, 1, RING_COL, genPass.length() ? genPass.substring(0, 16) : "CLK: GENERATE");
    if (genPass.length() > 16) centre(58, 1, WHITE, genPass.substring(16));
    drawProgressBar(14, 88, 100, 10, genPass.length() ? 92 : 0, BRIGHT);
  } else if (mode == M_DICE) {
    gfx->fillRoundRect(38, 30, 52, 52, 8, CARD_BG); gfx->drawRoundRect(38, 30, 52, 52, 8, RING_COL);
    snprintf(b, sizeof(b), "%d", diceVal); centre(44, 3, WHITE, b);
    centre(94, 1, px565(AMBER), coinVal ? "COIN: HEADS" : "COIN: TAILS");
  } else if (mode == M_METRO) {
    snprintf(b, sizeof(b), "%d BPM", metroBpm); centre(34, 2, RING_COL, b);
    int swing = 16 + (int)(sinf(now * (metroBpm / 60.0f) * 0.06f) * 44.0f);
    gfx->drawFastHLine(16, 72, 96, MID); gfx->fillCircle(64 + swing - 60, 72, 6, metroRun ? RING_COL : BRIGHT);
    centre(94, 1, MID, metroRun ? "ACTIVE  CLK:STOP" : "PAUSED  CLK:START");
  } else if (mode == M_MORSE) {
    static const char *MORSE[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--","-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."};
    centre(30, 3, WHITE, morseQuiz ? "?" : String((char)('A' + morseLetter)));
    centre(66, 2, RING_COL, MORSE[morseLetter]);
    centre(100, 1, MID, morseQuiz ? "L/R:GUESS CLK:CHK" : "L/R:CHAR CLK:BUZZ");
  } else if (mode == M_MOON) {
    double age = fmod((time(nullptr) - 947182440) / 86400.0, 29.53058867); if (age < 0) age += 29.53058867;
    int illum = (int)((1 - cos(2 * PI * age / 29.53058867)) / 2 * 100);
    gfx->drawCircle(34, 54, 16, RING_COL); gfx->fillCircle(34, 54, max(2, (illum * 15) / 100), BRIGHT);
    snprintf(b, sizeof(b), "ILLUM %d%%", illum); gfx->setTextSize(1); gfx->setTextColor(WHITE); gfx->setCursor(58, 40); gfx->print(b);
    snprintf(b, sizeof(b), "AGE %.1fD", age); gfx->setCursor(58, 54); gfx->setTextColor(RING_COL); gfx->print(b);
    drawProgressBar(14, 82, 100, 10, illum, RING_COL);
    centre(102, 1, MID, "LUNAR TELEMETRY");
  } else if (mode == M_RESIST) {
    static const uint16_t RGB565[] = {0x0000,0xA145,0xF800,0xFD20,0xFFE0,0x07E0,0x001F,0x801F,0x8410,0xFFFF};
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
    centre(46, 2, WHITE, LBL[step]);
    drawProgressBar(14, 78, 100, 10, (ledBright + 1) * 33, RING_COL);
    centre(98, 1, MID, String("BRI: ") + LED_BRIGHT_L[ledBright]);
  } else if (mode == M_BREATH) {
    if (!breathStart) breathStart = now;
    uint32_t bt = (now - breathStart) % 16000; int ph = bt / 4000, sec = 4 - (bt % 4000) / 1000;
    static const char *PH[] = {"INHALE","HOLD","EXHALE","HOLD"};
    int r = ph == 0 ? 8 + (bt % 4000) * 20 / 4000 : ph == 2 ? 28 - (bt % 4000) * 20 / 4000 : ph == 1 ? 28 : 8;
    gfx->drawCircle(64, 54, r, RING_COL); gfx->drawCircle(64, 54, max(2, r - 3), BRIGHT);
    centre(88, 2, WHITE, PH[ph]); snprintf(b, sizeof(b), "%d", sec); centre(106, 1, RING_COL, b);
  } else {
    centre(56, 1, BRIGHT, "READY");
  }
}

static void runRfSummary() {
  scans.clear(); rfListCur = 0;
  scans.push_back({String("AP:") + lastWifi, "", 0, 0, "", 0});
  scans.push_back({String("BLE:") + lastBle, "", 0, 0, "", 0});
  scans.push_back({String("WRD:") + wardriveTotal, "", 0, 0, "", 0});
  scans.push_back({String("DEA:") + deauthCount, "", 0, 0, "", 0});
  rfStatus = wifiCloneActive ? ("CLONE:" + selectedSSID.substring(0, 8)) : "SESSION AUDIT";
  uiDirty = true;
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

static void render(uint32_t now) {
  if (screenSleeping) return;
  time_t s = time(nullptr); struct tm *t = localtime(&s); float vbat = battVolts();
  if (ringing) { if (!ringingDrawn) { frame(ringingLabel.c_str()); centre(48, 2, px565(WARN), "BUZZ!"); centre(80, 1, BRIGHT, "CLK/BACK: STOP"); ringingDrawn = true; cachedMode = (Mode)-1; } return; }
  if (mode == M_CHARGE) {
    char vb[24], pb[24]; frame("CHARGING");
    gfx->fillTriangle(66, 28, 54, 48, 63, 48, RING_COL); gfx->fillTriangle(61, 46, 74, 46, 62, 66, RING_COL);
    snprintf(vb, sizeof(vb), "%.2fV", vbat); centre(72, 2, BRIGHT, vb);
    drawProgressBar(14, 96, 100, 10, battPct(vbat), RING_COL);
    snprintf(pb, sizeof(pb), "%d%%  %lus", battPct(vbat), (unsigned long)((chargeScreenUntil > now ? (chargeScreenUntil - now + 999) / 1000 : 0)));
    centre(110, 1, MID, pb); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_WATCH) { drawWatch(t, vbat, now); return; }
  if (mode == M_MENU)  { drawList("MENU", MENU, countOf(MENU), menuCur, 24, 16, "", ""); return; }
  if (mode == M_CLOCKS){ drawList("CLOCKS", CLOCKS, countOf(CLOCKS), clockCur, 24, 16, "", ""); return; }
  if (mode == M_REPLY) { drawList(alertReply ? "REPLY" : "DISMISS ONLY", REPLIES, countOf(REPLIES), replyCur, 24, 16, "", ""); return; }
  if (mode == M_THEMES) {
    const int total = 9, vis = 6, start = constrain(themeCur - 2, 0, total - vis);
    bool entering = cachedMode != mode;
    if (entering) { frame("THEMES (9)"); cachedCursor = -1; }
    if (entering || themeCur != cachedCursor) {
      gfx->fillRect(6, 23, 115, 99, BG);
      for (int r = 0; r < vis; r++) {
        int idx = start + r, y = 25 + r * 16;
        menuRow(y, 14, idx == themeIdx ? RING_COL : BRIGHT, String(THEMES[idx].name), idx == themeCur);
        gfx->fillCircle(104, y + 5, 3, px565(THEMES[idx].bright));
        gfx->fillCircle(112, y + 5, 3, px565(THEMES[idx].ring));
      }
      drawScrollbar(total, vis, start); cachedCursor = themeCur; cachedMode = mode;
    }
    uiDirty = false; return;
  }
  if (mode == M_APP_CAT) { drawList("APPS", APP_CATS, 4, appCatCur, 24, 16, "", ""); return; }
  if (mode == M_RF_CAT)  { drawList("RF TOOLS", RF_CATS, 4, rfCatCur, 24, 16, "", ""); return; }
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
    if (mode == M_TIMER) {
      drawProgressBar(14, 66, 100, 10, (int)((timerRemain * 100UL) / max(1UL, (uint32_t)timerSetMin * 60000UL)), RING_COL);
      snprintf(sub, sizeof(sub), "SET:%dM %s", timerSetMin, timerRun ? "RUN" : "PAUSE");
    } else snprintf(sub, sizeof(sub), "LAP %02lu:%02lu.%lu", (unsigned long)(swLap / 60000), (unsigned long)((swLap / 1000) % 60), (unsigned long)((swLap % 1000) / 100));
    centre(86, 1, RING_COL, sub); centre(106, 1, MID, mode == M_TIMER ? "L/R:MIN CLK:GO" : "CLK:LAP/GO"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_ALARM) { char b[16]; snprintf(b, sizeof(b), "%02d:%02d", alarmH, alarmM); frame("ALARM"); gfx->fillRoundRect(18, 34, 92, 34, 4, CARD_BG); centre(42, 3, BRIGHT, b); centre(80, 1, alarmOn ? RING_COL : MID, alarmOn ? "ALARM ARMED" : "ALARM OFF"); centre(102, 1, MID, "L/R:15M CLK:TOGGLE"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_PHONE) { frame("MUSIC"); gfx->fillRoundRect(10, 30, 108, 52, 4, CARD_BG); centre(38, 1, BRIGHT, (musTrack.length() ? musTrack : String("NO TRACK")).substring(0, 18)); centre(54, 1, RING_COL, musArtist.substring(0, 18)); drawProgressBar(16, 70, 96, 6, musPlaying ? 75 : 20, RING_COL); centre(98, 1, MID, "CLK:PLAY L/R:SKIP"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_ALERTS) { frame("ALERTS"); gfx->fillRoundRect(10, 28, 108, 66, 4, CARD_BG); centre(36, 1, RING_COL, alerts[0].title.substring(0, 18)); centre(56, 1, WHITE, alerts[0].body.substring(0, 18)); centre(108, 1, MID, "CLK:REPLY BACK:EX"); cachedMode = mode; uiDirty = false; return; }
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
    appDescActive = true; frame(APPS[appCur]); gfx->fillRoundRect(10, 32, 108, 62, 4, CARD_BG); centre(48, 1, BRIGHT, APP_DESC[appCur]); centre(108, 1, MID, "L/R:MOVE CLK:OPEN"); cachedMode = mode; uiDirty = false; return;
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
    if (cachedMode != M_RF_MENU) { rfHoverSince = now; rfHoverCur = rfCur; rfDescScroll = -1; rfDescActive = false; cachedCursor = -1; }
    else if (rfCur != rfHoverCur) { rfHoverCur = rfCur; rfHoverSince = now; rfDescScroll = -1; if (rfDescActive) rfDescActive = false; }
    if (now - rfHoverSince < 2000) {
      static int lastStart = -1; int vis = 6, start = constrain(rfCatIdx - 2, 0, max(0, total - vis));
      if (cachedMode != mode || wasDesc || start != lastStart || rfCatIdx != cachedCursor) {
        frame(RF_CATS[rfCatCur]);
        for (int i = 0; i < vis && start + i < total; i++) { int idx = start + i; menuRow(25 + i * 16, 14, idx == rfCatIdx ? px565(AMBER) : BRIGHT, String(RF[RF_CAT_ITEMS[rfCatCur][idx]]), idx == rfCatIdx); }
        drawScrollbar(total, vis, start); lastStart = start; cachedCursor = rfCatIdx;
      }
      cachedMode = mode; uiDirty = false; return;
    }
    rfDescActive = true; frame(RF[rfCur]); gfx->fillRoundRect(10, 32, 108, 62, 4, CARD_BG); centre(48, 1, BRIGHT, RF_DESC[rfCur % countOf(RF_DESC)]); centre(108, 1, MID, "L/R:MOVE CLK:RUN"); cachedMode = mode; uiDirty = false; return;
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
      for (int i = 0; i < 4; i++) {
        int x = 10 + (i % 2) * 56, y = 40 + (i / 2) * 34;
        gfx->fillRoundRect(x, y, 52, 28, 4, CARD_BG); gfx->drawRoundRect(x, y, 52, 28, 4, RING_COL);
        centre(y + 10, 1, WHITE, scans[i].label);
      }
    } else {
      for (int i = 0; i < min(4, (int)scans.size()); i++) {
        int y = 42 + i * 16; bool sel = (i == rfListCur);
        menuRow(y, 14, sel ? px565(AMBER) : BRIGHT, scans[i].label, sel);
        if (scans[i].rssi < 0) {
          int barW = constrain((scans[i].rssi + 100) * 24 / 65, 2, 24);
          gfx->fillRect(92, y + 3, barW, 5, sel ? RING_COL : BRIGHT);
        }
      }
    }
    if (rfCur == 0 && !scans.empty()) centre(112, 1, MID, "CLK: DETAILS");
    else if (rfCur == 9 && !scans.empty()) centre(112, 1, MID, "CLK: READ GATT");
    else if (rfCur == 16 && !scans.empty()) centre(112, 1, MID, "CLK: RESOLVE");
    else if (rfCur == 17 && !scans.empty()) centre(112, 1, MID, "CLK: PING/BUZZ");
    else if (rfCur == 27) centre(112, 1, MID, wifiCloneActive ? "CLK:STOP CLONE" : "CLK:CLONE SEL");
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_SYS) {
    char b[36], calLine[32], chgLine[24]; frame("SYS INFO");
    batDiag.charging = (digitalRead(CHRG_IN) == LOW);
    formatDiagLine(batDiag, calLine, sizeof(calLine)); formatChargeTime(chgLine, sizeof(chgLine));
    drawProgressBar(12, 28, 104, 10, battPct(vbat), RING_COL);
    snprintf(b, sizeof(b), "BAT:%d%% %.2fV", battPct(vbat), vbat); centre(44, 1, RING_COL, b);
    centre(58, 1, MID, calLine); centre(72, 1, BRIGHT, "FW: DIONOS v" FW_VERSION); centre(86, 1, RING_COL, chgLine);
    centre(102, 1, BRIGHT, String("HEAP: ") + (ESP.getFreeHeap() / 1024) + " KB");
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_TIME) { frame("TIME SYNC"); gfx->fillRoundRect(10, 32, 108, 46, 4, CARD_BG); centre(40, 1, BRIGHT, "WIFI:" + (savedSsid.length() ? savedSsid.substring(0, 13) : String("<NONE>"))); centre(58, 1, RING_COL, rfStatus); centre(92, 1, MID, "CLK: SYNC NTP"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_WIFI_PICK) { frame("SELECT WIFI"); for (int i = 0; i < min(5, (int)scans.size()); i++) menuRow(25 + i * 16, 14, i == wifiCur ? px565(AMBER) : BRIGHT, scans[i].label + " " + scans[i].rssi, i == wifiCur); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_WIFI_SAVED) { frame("SAVED WIFI"); for (int i = 0; i < min(5, wifiCount); i++) menuRow(25 + i * 16, 14, i == wifiSavedCur ? px565(WARN) : BRIGHT, wifiSsids[i], i == wifiSavedCur); cachedMode = mode; uiDirty = false; return; }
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
static void runTrackerScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfStatus = "TRACKER SWEEP..."; if (!bleInit) return;
  drawScanProgress("TRACKERS", "SWEEPING 4S...", 15);
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(true); NimBLEScanResults r = scan->getResults(4000, false);
  bleBlueUntil = millis() + 60000UL;
  for (int i = 0; i < r.getCount(); i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i); String kind = ""; std::string mfr = d->getManufacturerData();
    if (mfr.size() >= 3 && (uint8_t)mfr[0] == 0x4C && (uint8_t)mfr[1] == 0x00 && (uint8_t)mfr[2] == 0x12) kind = "AIRTAG?";
    else if (d->isAdvertisingService(NimBLEUUID((uint16_t)0xFEED))) kind = "TILE";
    else if (d->isAdvertisingService(NimBLEUUID((uint16_t)0xFD5A))) kind = "SMARTTAG";
    else if (d->isAdvertisingService(NimBLEUUID((uint16_t)0xFE2C))) kind = "FINDMY";
    if (!kind.length()) continue;
    String addr = d->getAddress().toString().c_str(); scans.push_back({kind, addr, d->getRSSI(), 0, addr, 0});
  }
  scan->clearResults(); sortScans(); rfStatus = String("TRACKERS: ") + (int)scans.size(); pulseVibro(80); uiDirty = true;
}
static void runBeacon() {
  scans.clear();
  if (!beaconOn) { if (bleInit) { NimBLEAdvertising *adv = NimBLEDevice::getAdvertising(); adv->stop(); NimBLEAdvertisementData d; d.setName("I'M WATCHING YOU"); adv->setAdvertisementData(d); adv->start(); } beaconOn = true; rfStatus = "BROADCASTING..."; scans.push_back({"I'M WATCHING", "I'M WATCHING YOU", 0, 0, "", 0}); }
  else { if (bleInit) { NimBLEAdvertising *adv = NimBLEDevice::getAdvertising(); adv->stop(); NimBLEAdvertisementData d; d.setName(DEVICE_NAME); d.addServiceUUID(NimBLEUUID(SVC_UUID)); adv->setAdvertisementData(d); adv->start(); } beaconOn = false; rfStatus = "BEACON OFF"; }
  rfListCur = 0; pulseVibro(60); uiDirty = true;
}
static const char *DNS_HOSTS[] = {"google.com","bbc.co.uk","github.com","example.com"};
static void runDnsPick() { scans.clear(); for (auto *h : DNS_HOSTS) scans.push_back({String(h).substring(0, 12), h, 0, 0, "", 0}); rfListCur = 0; rfStatus = "PICK HOST, CLICK"; uiDirty = true; }
static void startClone(int idx) {
  if (idx < 0 || idx >= (int)scans.size()) { rfStatus = "NO AP SELECTED"; return; }
  const Scan &ap = scans[idx]; selectedSSID = ap.full; cloneChannel = constrain(ap.channel, 1, 13);
  vibroStop(); if (bleInit) { NimBLEDevice::getAdvertising()->stop(); }
  WiFi.mode(WIFI_AP); bool ok = WiFi.softAP(selectedSSID.c_str(), nullptr, cloneChannel, 0, 4); wifiCloneActive = ok;
  rfStatus = ok ? (String("CLONE c") + cloneChannel + ":" + selectedSSID.substring(0, 8)) : "SOFTAP FAIL"; pulseVibro(ok ? 60 : 120); uiDirty = true;
}
static void runWiFiSelect() {
  vibroStop(); scans.clear(); memset(chanCount, 0, sizeof(chanCount)); selectedNetworkIndex = -1; rfListCur = 0; rfStatus = "SELECT NETWORK...";
  drawScanProgress("WIFI CLONE", "SCANNING APS...", 20);
  if (bleInit) { NimBLEDevice::getAdvertising()->stop(); }
  WiFi.mode(WIFI_STA); WiFi.disconnect(); int n = WiFi.scanNetworks(false, true);
  for (int i = 0; i < n; i++) {
    String ssid = WiFi.SSID(i); if (!ssid.length()) continue; int ch = WiFi.channel(i); if (ch >= 1 && ch <= 13) chanCount[ch]++;
    scans.push_back({ssid.substring(0, 12), ssid, WiFi.RSSI(i), ch, WiFi.BSSIDstr(i), (int)WiFi.encryptionType(i)});
    if (selectedSSID.length() && ssid == selectedSSID) selectedNetworkIndex = (int)scans.size() - 1;
  }
  WiFi.scanDelete(); if (!wifiCloneActive) radioOff(); sortScans();
  if (selectedNetworkIndex < 0 && !scans.empty()) selectedNetworkIndex = 0;
  if (selectedNetworkIndex >= 0) { selectedSSID = scans[selectedNetworkIndex].full; rfListCur = selectedNetworkIndex; }
  rfStatus = scans.empty() ? "NO APS FOUND" : (String("SEL: ") + scans[selectedNetworkIndex].label); pulseVibro(45); uiDirty = true;
}
static void stopWiFiClone() { vibroStop(); WiFi.softAPdisconnect(true); wifiCloneActive = false; radioOff(); rfStatus = "CLONE STOPPED"; pulseVibro(45); uiDirty = true; }
static void startWiFiClone() { if (scans.empty() || selectedNetworkIndex < 0) runWiFiSelect(); if (!scans.empty() && selectedNetworkIndex >= 0) startClone(selectedNetworkIndex); }

static void runRfToolById(int id) {
  rfHoverCur = -1; rfDetailActive = false; mode = M_RF_RUN;
  if (id == 0) runWifiScan(); else if (id == 1) runBleScan(); else if (id == 2) { lastRadarScanAt = 0; if (scans.empty()) runBleScan(); }
  else if (id == 3) runChannelScan(); else if (id == 5) runTrackerScan(); else if (id == 9) { runBleScan(); rfStatus = "CLK: READ GATT"; }
  else if (id == 14) runBeacon(); else if (id == 16) runDnsPick(); else if (id == 17) { runBleScan(); rfStatus = "CLK: PING/BUZZ"; }
  else if (id == 22) runRfSummary(); else if (id == 27) { if (wifiCloneActive) stopWiFiClone(); else runWiFiSelect(); }
  else rfStatus = "READY";
}
static void openAppById(int id) {
  static const Mode adest[] = {M_CALC,M_SUBNET,M_HEX,M_FLASH,M_QR,M_POMO,M_AGENDA,M_CAMERA,M_BATGRAPH,M_TOTP,M_PASSGEN,M_DICE,M_METRO,M_MORSE,M_MOON,M_NAV,M_LEDTEST,M_UNIT,M_RESIST,M_SIMON,M_BREATH};
  if (id == 3) { ledcDetach(TFT_BL); ledcAttach(TFT_BL, 5000, 8); ledcWrite(TFT_BL, 0); }
  if (id == 16) ledsPwmInit();
  appHoverCur = -1; mode = adest[id];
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
  if (!bleConn || !txChar) { return; }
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
  if (timerRun) { uint32_t d = now - timerLast; if (d >= timerRemain) { timerRemain = 0; timerRun = false; } else timerRemain -= d; }
  timerLast = now; if (swRun) swElapsed += now - swLast; swLast = now;
}
static void ledUpdate(uint32_t now) {
  static uint32_t last = 0; if (now - last < 120) return; last = now;
  if (now < ledPreviewUntil) { applyNotifyLeds(true, true, true, true); return; }
  if (mode == M_LEDTEST || mode == M_FLASH) return;
  if (digitalRead(CHRG_IN) == LOW) applyNotifyLeds((now % 2000) < 1200, false, false, false);
  else ledsDetachOff();
}
static void updateChargeTimer(uint32_t now, float vbat) {
  bool charging = (digitalRead(CHRG_IN) == LOW) && (mode != M_LEDTEST) && (mode != M_NAV);
  if (charging && !chargeActive) { chargeActive = true; chargeStartMs = now; chargeScreenUntil = now + 4000UL; if (screenSleeping) backlight(true); mode = M_CHARGE; cachedMode = (Mode)-1; uiDirty = true; }
  if (!charging && chargeActive) { chargeActive = false; chargeScreenUntil = 0; lastActivity = now; if (brightIdx == 0) brightIdx = 4; backlight(true); if (mode == M_CHARGE) mode = M_WATCH; cachedMode = (Mode)-1; uiDirty = true; }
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
  Wire.write(bin2bcd(t.tm_mday) & 0x3F); Wire.write(t.tm_wday & 0x07); Wire.write(bin2bcd(t.tm_mon + 1) & 0x1F); Wire.write(bin2bcd((t.tm_year + 1900) % 100));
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
static void savePrefs() {
  prefs.begin("dionos", false); prefs.putBool("vib", vibOn); prefs.putInt("bri", brightIdx); prefs.putInt("lbri", ledBright);
  prefs.putInt("aoff", autoOffIdx); prefs.putInt("aslp", appSleepIdx); prefs.putString("ssid", savedSsid); prefs.putString("pass", savedPass);
  prefs.putBool("antp", autoNtp); prefs.putInt("wcnt", wifiCount); prefs.putInt("theme", themeIdx); prefs.end();
}
static void loadPrefs() {
  prefs.begin("dionos", true); vibOn = prefs.getBool("vib", true); brightIdx = prefs.getInt("bri", 4); ledBright = prefs.getInt("lbri", 2);
  autoOffIdx = prefs.getInt("aoff", 2); appSleepIdx = prefs.getInt("aslp", 2); savedSsid = prefs.getString("ssid", ""); savedPass = prefs.getString("pass", "");
  autoNtp = prefs.getBool("antp", true); wifiCount = constrain(prefs.getInt("wcnt", 0), 0, 8); themeIdx = constrain(prefs.getInt("theme", 0), 0, 8); prefs.end();
  brightIdx = constrain(brightIdx, 1, 4); ledBright = constrain(ledBright, 0, 2); autoOffIdx = constrain(autoOffIdx, 0, 3); appSleepIdx = constrain(appSleepIdx, 0, 3);
  applyTheme(themeIdx);
}
static void radioOff() { if (wifiCloneActive) return; WiFi.disconnect(true); WiFi.mode(WIFI_OFF); if (bleInit) NimBLEDevice::getAdvertising()->start(); }
static bool joinWifi() {
  if (!wifiCount || !savedSsid.length()) return false;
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
  scans.clear(); rfListCur = 0; rfDetailActive = false; drawScanProgress("WIFI SCAN", "SCANNING...", 20);
  if (bleInit) { NimBLEDevice::getAdvertising()->stop(); }
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true); lastWifi = max(n, 0);
  for (int i = 0; i < min(n, 12); i++) { String ssid = WiFi.SSID(i); if (ssid.length()) scans.push_back({ssid.substring(0, 12), ssid, WiFi.RSSI(i), WiFi.channel(i), WiFi.BSSIDstr(i), (int)WiFi.encryptionType(i)}); }
  WiFi.scanDelete(); radioOff(); sortScans(); rfStatus = String("APS: ") + (int)scans.size(); uiDirty = true;
}
static void runGitHubOta() { rfStatus = "OTA READY"; uiDirty = true; }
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
  if (!ringing && mode != M_CHARGE && !screenSleeping && activeTimeout && now - lastActivity >= activeTimeout) backlight(false);

  bool rep = false;
  for (int dir = 0; dir < 2; dir++) {
    Btn &b = dir == 0 ? bL : bR; int step = dir == 0 ? 1 : -1;
    if (!btnRepeat(b, now, rep)) continue;
    bool wasSleeping = wakeTouch(now); if (ringing) { ringing = false; continue; } if (wasSleeping) continue;
    if (!rep) pulseVibro(20);
    switch (mode) {
      case M_MENU: menuCur = wrap(menuCur + step, countOf(MENU)); break;
      case M_CLOCKS: clockCur = wrap(clockCur + step, countOf(CLOCKS)); break;
      case M_RF_CAT: rfCatCur = wrap(rfCatCur + step, 4); break;
      case M_RF_MENU: rfCatIdx = wrap(rfCatIdx + step, RF_CAT_COUNTS[rfCatCur]); break;
      case M_APP_CAT: appCatCur = wrap(appCatCur + step, 4); break;
      case M_APPS: appCatIdx = wrap(appCatIdx + step, APP_CAT_COUNTS[appCatCur]); break;
      case M_OPTIONS: optCur = wrap(optCur + step, 14); break;
      case M_THEMES: themeCur = wrap(themeCur + step, 9); applyTheme(themeCur); break;
      case M_CALC: calcCur = wrap(calcCur - step, (int)strlen(CALC_KEYS)); break;
      case M_SUBNET: if (subnetStep < 4) subnetOct[subnetStep] = constrain(subnetOct[subnetStep] - step * (rep ? 10 : 1), 0, 255); else subnetCidr = constrain(subnetCidr - step, 0, 32); break;
      case M_HEX: hexVal = constrain(hexVal - step * (rep ? 16 : 1), 0, 65535); break;
      case M_METRO: metroBpm = constrain(metroBpm - step * (rep ? 5 : 1), 30, 240); break;
      case M_MORSE: if (morseQuiz) morseGuess = wrap(morseGuess + step, 26); else morseLetter = wrap(morseLetter + step, 26); break;
      case M_RESIST: { int mx = resistSel == 2 ? 7 : 10; resistBand[resistSel] = wrap(resistBand[resistSel] - step, mx); break; }
      case M_RF_RUN: if (!scans.empty() && !rfDetailActive) { rfListCur = wrap(rfListCur + step, scans.size()); if (rfCur == 27) { selectedNetworkIndex = rfListCur; selectedSSID = scans[rfListCur].full; } } break;
      case M_WIFI_PICK: if (!scans.empty()) wifiCur = wrap(wifiCur + step, scans.size()); break;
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
        case M_APP_CAT: appCatIdx = 0; appHoverCur = -1; appDescActive = false; mode = M_APPS; break;
        case M_RF_CAT: rfCatIdx = 0; rfHoverCur = -1; rfDescActive = false; mode = M_RF_MENU; break;
        case M_CLOCKS: mode = clockCur == 0 ? M_TIMER : clockCur == 1 ? M_STOPWATCH : M_ALARM; break;
        case M_TIMER: timerRun = !timerRun; timerLast = now; break;
        case M_STOPWATCH: swRun = !swRun; swLast = now; break;
        case M_ALARM: alarmOn = !alarmOn; savePrefs(); break;
        case M_TIME: if (savedSsid.length()) syncNtp(true); else { runWifiScan(); mode = M_WIFI_PICK; } break;
        case M_WIFI_PICK: if (!scans.empty()) { savedSsid = scans[wifiCur].full; savePrefs(); mode = M_TIME; } break;
        case M_RF_MENU: runRfToolById(RF_CAT_ITEMS[rfCatCur][rfCatIdx]); break;
        case M_RF_RUN:
          if (rfCur == 0 && !scans.empty()) { rfDetailActive = !rfDetailActive; cachedMode = (Mode)-1; }
          else if (rfCur == 2) { lastRadarScanAt = 0; runBleScan(); }
          else if (rfCur == 9 && !scans.empty()) runGattProbeTarget(scans[rfListCur]);
          else if (rfCur == 16 && !scans.empty()) runDnsLookupTarget(scans[rfListCur].full);
          else if (rfCur == 17 && !scans.empty()) { bleBlueUntil = now + 60000UL; pulseVibro(90); rfStatus = "PING " + scans[rfListCur].label; }
          else if (rfCur == 27) { if (wifiCloneActive) stopWiFiClone(); else startWiFiClone(); }
          break;
        case M_APPS: openAppById(APP_CAT_ITEMS[appCatCur][appCatIdx]); break;
        case M_CALC: { char k = CALC_KEYS[calcCur]; if (k == 'C') { calcExpr = ""; calcResult = ""; } else if (k == '<') { if (calcExpr.length()) calcExpr.remove(calcExpr.length() - 1); } else if (k == '=') { calcResult = calcExpr; } else calcExpr += k; break; }
        case M_SUBNET: subnetStep = wrap(subnetStep + 1, 5); break;
        case M_POMO: pomoRun = !pomoRun; pomoLast = now; break;
        case M_PASSGEN: { static const char *CS = "ABCDEFGHJKLMNPQRSTUVWXYZabcdefghijkmnpqrstuvwxyz23456789!@#$%"; genPass = ""; for (int i = 0; i < 20; i++) genPass += CS[esp_random() % strlen(CS)]; break; }
        case M_DICE: diceVal = 1 + esp_random() % 6; coinVal = esp_random() % 2; pulseVibro(40); break;
        case M_METRO: metroRun = !metroRun; metroNext = now; break;
        case M_RESIST: resistSel = wrap(resistSel + 1, 3); break;
        case M_LEDTEST: ledBright = wrap(ledBright + 1, 3); savePrefs(); break;
        case M_THEMES: applyTheme(themeCur); savePrefs(); mode = M_OPTIONS; break;
        case M_OPTIONS:
          if (optCur == 0) { runWifiScan(); mode = M_WIFI_PICK; }
          else if (optCur == 1) mode = M_WIFI_SAVED;
          else if (optCur == 2) { autoNtp = !autoNtp; savePrefs(); }
          else if (optCur == 3) { themeCur = themeIdx; cachedMode = (Mode)-1; mode = M_THEMES; }
          else if (optCur == 4) { vibOn = !vibOn; savePrefs(); }
          else if (optCur == 6) { brightIdx = wrap(brightIdx + 1, 5); savePrefs(); backlight(brightIdx > 0); }
          else if (optCur == 7) { ledBright = wrap(ledBright + 1, 3); savePrefs(); ledPreviewUntil = now + 1500; }
          else if (optCur == 8) { autoOffIdx = wrap(autoOffIdx + 1, 4); savePrefs(); }
          else if (optCur == 9) { appSleepIdx = wrap(appSleepIdx + 1, 4); savePrefs(); }
          else if (optCur == 10) runGitHubOta();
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
      if (mode == M_RF_RUN && rfDetailActive) { rfDetailActive = false; cachedMode = (Mode)-1; }
      else if (mode == M_THEMES) { applyTheme(themeCur); savePrefs(); mode = M_OPTIONS; }
      else if (mode == M_TIMER || mode == M_STOPWATCH || mode == M_ALARM) mode = M_CLOCKS;
      else if (mode == M_CLOCKS || mode == M_OPTIONS || mode == M_APP_CAT || mode == M_RF_CAT) mode = M_MENU;
      else if (mode == M_WIFI_PICK || mode == M_WIFI_SAVED) mode = M_OPTIONS;
      else if (mode == M_FLASH) { backlight(true); mode = M_APPS; }
      else if (isAppOrRfMode(mode) && mode != M_APPS && mode != M_RF_RUN) { metroRun = false; probeTopLedsDigital(0, false); allLedsOff(); mode = M_APPS; appHoverSince = now; appHoverCur = appCur; appDescActive = false; }
      else if (mode == M_APPS) mode = M_APP_CAT;
      else if (mode == M_RF_RUN) { if (wifiCloneActive) stopWiFiClone(); mode = M_RF_MENU; setLeds(0); }
      else if (mode == M_RF_MENU) mode = M_RF_CAT;
      else mode = mode != M_WATCH ? M_WATCH : M_MENU;
      uiDirty = true;
    }
  }

  if (now - lastTick >= 80) { render(now); lastTick = now; if (canvasHash() != fbHash) flushGfx(); }
  if (screenSleeping && !bleConn && !vibroOffAt && !wifiCloneActive) {
    if (!advStoppedForSleep) { if (bleInit) { NimBLEDevice::getAdvertising()->stop(); } radioOff(); advStoppedForSleep = true; }
  } else if (advStoppedForSleep && bleInit && !bleConn && !screenSleeping) {
    NimBLEDevice::getAdvertising()->start(); advStoppedForSleep = false;
  }
  delay(screenSleeping ? 50 : 10);
}
