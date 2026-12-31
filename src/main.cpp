// DIONOS - Orion Watch CFW v6.0.0
// Keeps LEDC PWM strictly on {6, 1, 4} (GPIO34 removed; GPIO4 blue enabled).
// Probes IO45 and IO33 digitally in M_LEDTEST without ledcAttach(), restoring INPUT on exit.
// Prevents M_LEDTEST / M_NAV from being hijacked by M_CHARGE re-wake; removes wakeTouch() M_CHARGE hijack.
// Adds 1800ms hold-BTN_BACK shutdown: pulses POWEROFF HIGH for 200ms, releases to INPUT, then ESP.restart() fallback.
// Clears ST7735 framebuffer to BG before backlight(true) to prevent white-screen flashes on cold boot.
// Leaves POWEROFF untouched in setup() to match v5.0.5 power-rail behavior; restores battCal 4.30f (3.50f..5.00f).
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
#define FW_VERSION "6.0.0"
#endif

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

static constexpr uint16_t BG = 0x0000, AMBER = 0xFD20, CYAN = 0x07FF, WARN = 0xF800, WHITE = 0xFFFF;
static constexpr uint16_t PIP_ORANGE = 0xFA20, PIP_AMBER_D = 0xB2C0, BLUE_GLOW = 0x25DF;
static uint16_t BRIGHT = 0x07E0, MID = 0x0540, DIM = 0x0200, RING_COL = PIP_ORANGE;

struct ThemeCfg {
  const char *name;
  uint16_t bright;
  uint16_t mid;
  uint16_t dim;
  uint16_t ring;
};
static constexpr ThemeCfg THEMES[9] = {
  {"PIP-GREEN", 0x07E0, 0x0540, 0x0200, 0xFA20},
  {"PIP-AMBER", 0xFD20, 0xA320, 0x4980, 0x07E0},
  {"PIP-CYAN",  0x07FF, 0x0453, 0x0209, 0xFD20},
  {"REDLINE",   0xF800, 0x9800, 0x4000, 0x07FF},
  {"PLASMA",    0xE81F, 0x9015, 0x4009, 0x07E0},
  {"COBALT",    0x3C7F, 0x1E56, 0x0C2A, 0xFA20},
  {"FROST",     0xB7FF, 0x6D9B, 0x2C6C, 0xF81F},
  {"MATRIX",    0x3FE0, 0x1A60, 0x0920, 0xFFE0},
  {"GHOST",     0xCE59, 0x73AE, 0x3186, 0x25DF}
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
static const char *APP_CAT_DESC[] = {
  "Calculator, subnet, hex, unit converter and resistor.",
  "Pomodoro, breathing, metronome and Simon memory.",
  "Flashlight, QR Wi-Fi, camera shutter, TOTP, password, dice, Morse, LED test.",
  "Agenda, battery graph, moon/sun and turn-by-turn nav."
};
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
static const char *RF_CAT_DESC[] = {
  "Wi-Fi scan, channel graph, wardrive, rogue AP, evil twin, clone.",
  "BLE scan, RSSI radar, trackers, GATT, beacon, finder, iBeacon.",
  "Gateway ports, banners, ping, DNS, mDNS, captive, LAN, WoL.",
  "Deauth watch, WPA handshake, probe sniff, channel busy, AP audit."
};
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
static bool chargeHitNearFull = false;
static uint32_t chargeStartMs = 0;
static uint32_t chargeFullSinceMs = 0;
static uint32_t lastChargeSec = 0;
static bool chargeSessionDone = false;

static String wxCond = "", wxLoc = "", musTrack = "", musArtist = "";
static int wxTempC = 999, wxHum = -1, wxRain = -1;
static uint32_t wxAt = 0;
static bool musPlaying = false;
static volatile int deauthCount = 0;
static int wardriveTotal = 0;
static volatile int eapolCount = 0;
static char probeNames[8][33];
static volatile int probeFound = 0;
static bool beaconOn = false;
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
static uint32_t batHistAt = 0;
static bool finderStage = false;
static String callName = "", navInstr = "", navDist = "", navEta = "";
static String totpSecret = "JBSWY3DPEHPK3PXP";
static String genPass = "";
static int diceVal = 6, coinVal = 0;
static int metroBpm = 90;
static bool metroRun = false;
static int unitIdx = 0, unitVal = 10;
static int resistBand[4] = {1, 0, 2, 0}, resistSel = 0;
static uint8_t simonSeq[32]; static int simonLen = 0, simonPos = 0, simonPhase = 0, simonShow = 0;
static uint32_t simonNextAt = 0; static int simonLit = -1;
static uint32_t breathStart = 0;
static uint32_t metroNext = 0;
static int morseLetter = 0, morseGuess = 0;
static bool morseQuiz = false;
static volatile int chanFrames = 0;
static bool gattStage = false;
static String gattAddr;

static int wrap(int v, int n) { return (v % n + n) % n; }
static uint8_t bin2bcd(int v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }
static int bcd2bin(uint8_t v) { return ((v >> 4) * 10) + (v & 0x0F); }
static void applyTz() { setenv("TZ", UK_TZ, 1); tzset(); }
static void applyTheme(int idx) {
  themeIdx = constrain(idx, 0, 8);
  const ThemeCfg &tc = THEMES[themeIdx];
  BRIGHT = tc.bright; MID = tc.mid; DIM = tc.dim; RING_COL = tc.ring;
  cachedMode = (Mode)-1; cachedCursor = -1; uiDirty = true;
}
static bool bleGlowActive(uint32_t now) {
  return bleConn || (bleBlueUntil && (int32_t)(now - bleBlueUntil) < 0);
}
static bool wifiGlowActive(uint32_t now) {
  return WiFi.status() == WL_CONNECTED || wifiCloneActive || (wifiBlueUntil && (int32_t)(now - wifiBlueUntil) < 0);
}
static bool btnEdgePin(int pin) {
  static bool prev[48] = {false};
  bool raw = digitalRead(pin) == HIGH;
  bool edge = raw && !prev[pin];
  prev[pin] = raw;
  return edge;
}
static bool isJunkWxLoc(const String &s) {
  String t = s; t.trim(); t.toLowerCase();
  if (!t.length() || t.indexOf("current") >= 0 || t == "null") return true;
  bool allNum = true;
  for (unsigned int i = 0; i < t.length(); i++) if (!isDigit(t[i]) && t[i] != ' ') { allNum = false; break; }
  return allNum;
}
static bool isAppOrRfMode(Mode m) {
  return m != M_WATCH && m != M_MENU && m != M_OPTIONS && m != M_THEMES && m != M_CLOCKS && m != M_ALERTS && m != M_REPLY && m != M_CHARGE;
}

static float calibrateBatteryAdc() {
  batDiag.charging = (digitalRead(CHRG_IN) == LOW);
  batDiag.battCal = battCal;
  if (batDiag.charging) { batDiag.valid = false; return battCal; }

  digitalWrite(CALIB_EN, HIGH);
  delay(25);
  for (int i = 0; i < 4; i++) (void)analogReadMilliVolts(BAT_ADC);

  uint32_t sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(BAT_ADC);
  digitalWrite(CALIB_EN, LOW);

  float refPinV = (sum / 32.0f) / 1000.0f;
  batDiag.refPinV = refPinV;
  if (refPinV > 0.35f && refPinV < 1.20f) {
    float newCal = 2.50f / refPinV;
    if (newCal >= 3.50f && newCal <= 5.00f) {
      battCal = newCal;
      batDiag.battCal = battCal;
      batDiag.valid = true;
      return battCal;
    }
  }
  batDiag.valid = false;
  return battCal;
}
static uint32_t battRawMv() { return analogReadMilliVolts(BAT_ADC); }
static float battVolts() {
  static float filtV = -1.0f;
  uint32_t sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(BAT_ADC);
  float rawV = (sum / 32.0f) / 1000.0f * battCal;
  if (filtV < 0.0f) filtV = rawV;
  else filtV = (filtV * 0.90f) + (rawV * 0.10f);
  return filtV;
}
static int battPct(float v) {
  static int shownPct = -1;
  static uint32_t lastStepAt = 0;
  static bool wasCharging = false;
  bool charging = (digitalRead(CHRG_IN) == LOW) || (v > 4.25f);
  uint32_t now = millis();
  auto voltToPct = [](float volt) -> int {
    static const struct { float v; int p; } C[] = {
      {3.30f,0},{3.50f,10},{3.60f,20},{3.70f,35},{3.80f,50},
      {3.90f,65},{4.00f,80},{4.08f,90},{4.16f,100}};
    if (volt <= C[0].v) return 0;
    for (int i = 1; i < 9; i++) {
      if (volt <= C[i].v) {
        float f = (volt - C[i-1].v) / (C[i].v - C[i-1].v);
        return (int)(C[i-1].p + f * (C[i].p - C[i-1].p) + 0.5f);
      }
    }
    return 100;
  };
  int rawPct = (v <= 4.25f) ? voltToPct(v) : 100;
  if (shownPct < 0) { shownPct = rawPct; lastStepAt = now; wasCharging = charging; return shownPct; }
  if (charging != wasCharging) { wasCharging = charging; lastStepAt = now; return shownPct; }
  if (charging) {
    if (rawPct > shownPct && (now - lastStepAt >= 5000UL)) { shownPct++; lastStepAt = now; }
    else if (rawPct < shownPct && (now - lastStepAt >= 15000UL)) { shownPct--; lastStepAt = now; }
  } else {
    if (rawPct < shownPct && (now - lastStepAt >= 30000UL)) { shownPct--; lastStepAt = now; }
  }
  return shownPct;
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
  if (ledPwmAttached) {
    for (int p : {6, 1, 4}) ledcDetach(p);
    ledPwmAttached = false;
  }
  pinMode(6, OUTPUT); digitalWrite(6, LOW);
  pinMode(1, OUTPUT); digitalWrite(1, HIGH);
  pinMode(4, OUTPUT); digitalWrite(4, HIGH);
}
static void ledsPwmInit() {
  if (ledPwmAttached) return;
  for (int p : {6, 1, 4}) ledcAttach(p, 5000, 8);
  ledPwmAttached = true;
  ledcWrite(6, 0);
  ledcWrite(1, 255);
  ledcWrite(4, 255);
}
static void writeMeterLeds(int level) {
  uint8_t d = LED_PWM_LVL[constrain(ledBright, 0, 2)];
  ledcWrite(6, level >= 1 ? d : 0);
}
static void applyNotifyLeds(bool r, bool g, bool b, bool br) {
  if (!r && !g && !b && !br) { ledsDetachOff(); return; }
  ledsPwmInit();
  uint8_t inv = (uint8_t)(255 - LED_PWM_LVL[constrain(ledBright, 0, 2)]);
  ledcWrite(1, r ? inv : 255);
  ledcWrite(4, (g || b) ? inv : 255);
  writeMeterLeds(br ? 1 : 0);
}
static void setLeds(int level, bool allowDetach = true) {
  if (level <= 0 && allowDetach) { ledsDetachOff(); return; }
  ledsPwmInit();
  writeMeterLeds(constrain(level, 0, 4));
}
static void setRgb(bool r, bool g, bool b) {
  if (!r && !g && !b) {
    if (ledPwmAttached) { ledcWrite(1, 255); ledcWrite(4, 255); }
    return;
  }
  ledsPwmInit();
  uint8_t inv = (uint8_t)(255 - LED_PWM_LVL[constrain(ledBright, 0, 2)]);
  ledcWrite(1, r ? inv : 255);
  ledcWrite(4, (g || b) ? inv : 255);
}
static void allLedsOff() { ledsDetachOff(); }

static void probeTopLedsDigital(int step, bool active) {
  static int lastPin = -1;
  int targetPin = -1;
  if (active && mode == M_LEDTEST) {
    if (step == 4) targetPin = 45;
    if (step == 5) targetPin = 33;
  }
  if (lastPin != -1 && lastPin != targetPin) { pinMode(lastPin, INPUT); lastPin = -1; }
  if (targetPin != -1) { pinMode(targetPin, OUTPUT); digitalWrite(targetPin, LOW); lastPin = targetPin; }
  if (!active) { pinMode(45, INPUT); pinMode(33, INPUT); lastPin = -1; }
}

static const int BL_DUTY[] = {255, 205, 150, 80, 0};
static void backlight(bool on) {
  if (on && brightIdx > 0) {
    if (gfxReady) { bus->beginWrite(); bus->writeCommand(0x11); bus->endWrite(); delay(8); tft->displayOn(); tft->invertDisplay(true); }
    ledcDetach(TFT_BL);
    ledcAttach(TFT_BL, 5000, 8);
    ledcWrite(TFT_BL, BL_DUTY[brightIdx]);
    screenSleeping = false;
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
  backlight(true); uiDirty = true; cachedMode = (Mode)-1;
  if (advStoppedForSleep && bleInit && !bleConn) { NimBLEDevice::getAdvertising()->start(); advStoppedForSleep = false; }
  return true;
}

static void shutdownSystemNow() {
  probeTopLedsDigital(0, false);
  vibroStop();
  allLedsOff();
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
  backlight(false);
  pinMode(POWEROFF, OUTPUT);
  digitalWrite(POWEROFF, HIGH);
  delay(200);
  pinMode(POWEROFF, INPUT);
  delay(100);
  ESP.restart();
}

static uint32_t fbHash = 0;
static uint32_t canvasHash() {
  uint16_t *fb = canvas->getFramebuffer();
  if (!fb) return 0;
  uint32_t h = 2166136261UL;
  for (int i = 0; i < 128 * 128; i += 4) { h ^= fb[i]; h *= 16777619UL; }
  return h;
}
static void flushGfx() { if (gfxReady) { canvas->flush(); fbHash = canvasHash(); } }

static void centre(int y, uint8_t size, uint16_t col, const String &txt) {
  gfx->setTextWrap(false); gfx->setTextSize(size); gfx->setTextColor(col, BG);
  int16_t x1, y1; uint16_t w, h;
  gfx->getTextBounds(txt.c_str(), 0, y, &x1, &y1, &w, &h);
  gfx->setCursor(max(4, (128 - (int)w) / 2), y); gfx->print(txt);
}
static void frame(const char *title) {
  gfx->fillScreen(BG);
  gfx->drawRoundRect(1, 1, 126, 126, 5, BRIGHT);
  gfx->drawRoundRect(3, 3, 122, 122, 4, MID);
  gfx->fillRect(5, 5, 118, 14, DIM);
  gfx->drawFastHLine(4, 19, 120, BRIGHT);
  centre(8, 1, AMBER, title);
}
static void drawScanProgress(const char *title, const char *status, int pct) {
  lastActivity = millis(); frame(title); centre(44, 1, AMBER, status);
  pct = constrain(pct, 0, 100);
  gfx->drawRect(14, 66, 100, 12, MID);
  int w = (pct * 96) / 100; if (w > 0) gfx->fillRect(16, 68, w, 8, BRIGHT);
  char pb[12]; snprintf(pb, sizeof(pb), "%d%%", pct); centre(86, 1, BRIGHT, pb); flushGfx();
}
static void drawScrollbar(int total, int vis, int start) {
  if (total <= vis) return;
  int trackTop = 23, trackH = 92;
  gfx->drawFastVLine(123, trackTop, trackH, DIM);
  int thumbH = max(10, trackH * vis / total);
  int thumbY = trackTop + (trackH - thumbH) * start / max(1, total - vis);
  gfx->fillRect(122, thumbY, 3, thumbH, AMBER);
}

// v6.0.0 Boot Intro: raised 3-layer skyline, dimmed windows in logo band,
// sweeping spotlights, 1800ms laser trace, permanently orange neon-flickering DIONOS.
static void playBootIntro() {
  backlight(true);
  struct Seg { uint8_t x0, y0, x1, y1; };
  static const Seg STROKES[] = {
    {14,49, 14,69}, {14,49, 22,49}, {22,49, 26,54}, {26,54, 26,64}, {26,64, 22,69}, {22,69, 14,69},
    {33,49, 39,49}, {36,49, 36,69}, {33,69, 39,69},
    {49,49, 55,49}, {55,49, 58,53}, {58,53, 58,65}, {58,65, 55,69}, {55,69, 49,69}, {49,69, 46,65}, {46,65, 46,53}, {46,53, 49,49},
    {65,69, 65,49}, {65,49, 77,69}, {77,69, 77,49},
    {87,49, 93,49}, {93,49, 96,53}, {96,53, 96,65}, {96,65, 93,69}, {93,69, 87,69}, {87,69, 84,65}, {84,65, 84,53}, {84,53, 87,49},
    {114,53,111,49}, {111,49,106,49}, {106,49,103,53}, {103,53,103,57}, {103,57,113,60}, {113,60,114,65}, {114,65,111,69}, {111,69,106,69}, {106,69,103,65}
  };
  static const int NUM_SEGS = sizeof(STROKES) / sizeof(STROKES[0]);
  struct Bld { uint8_t x, w, topY, layer; bool spire; };
  static const Bld SKY[] = {
    {0,16,44,0,false},{14,14,32,1,true},{26,18,50,0,false},{40,15,26,2,true},
    {53,16,40,1,false},{66,17,30,2,true},{81,15,46,0,false},{94,16,34,1,false},{108,20,42,2,true}
  };
  const uint32_t traceMs = 1800, holdMs = 1400, totalMs = traceMs + holdMs;
  const int emitterX = 64, emitterY = 124;
  uint32_t t0 = millis();
  char verLine[32]; snprintf(verLine, sizeof(verLine), "ORION WATCH v%s", FW_VERSION);

  while (millis() - t0 < totalMs) {
    uint32_t el = millis() - t0;
    gfx->fillScreen(BG);

    // Sweeping rooftop spotlights (kept soft behind logo band)
    float a1 = (-90.0f + sinf(el * 0.0022f) * 32.0f) * 0.0174533f;
    float a2 = (-90.0f + cosf(el * 0.0018f + 1.1f) * 34.0f) * 0.0174533f;
    gfx->fillTriangle(21, 32, (int)(21 + cosf(a1) * 72), (int)(32 + sinf(a1) * 72), (int)(21 + cosf(a1 + 0.24f) * 72), (int)(32 + sinf(a1 + 0.24f) * 72), DIM);
    gfx->fillTriangle(74, 30, (int)(74 + cosf(a2) * 72), (int)(30 + sinf(a2) * 72), (int)(74 + cosf(a2 + 0.24f) * 72), (int)(30 + sinf(a2 + 0.24f) * 72), DIM);

    // Raised 3-layer skyscraper skyline (ends y=90 so bottom stays dark)
    const int baseY = 90;
    for (size_t i = 0; i < sizeof(SKY) / sizeof(SKY[0]); i++) {
      const Bld &b = SKY[i];
      uint16_t fillC = (b.layer == 0) ? 0x0841 : (b.layer == 1) ? 0x10A2 : 0x18E3;
      gfx->fillRect(b.x, b.topY, b.w, baseY - b.topY, fillC);
      if (b.spire) gfx->drawFastVLine(b.x + b.w / 2, b.topY - 12, 12, DIM);
      for (int wy = b.topY + 4; wy < baseY - 5; wy += 6) {
        bool inBand = (wy >= 40 && wy <= 72);
        for (int wx = b.x + 3; wx < b.x + b.w - 3; wx += 4) {
          uint32_t h = (uint32_t)(wx * 31 + wy * 17 + b.layer * 7);
          if (!inBand && (h % 5) == 0) gfx->drawPixel(wx, wy, MID);
          else if (inBand && (h % 19) == 0) gfx->drawPixel(wx, wy, DIM);
        }
      }
    }

    // Dark scrim behind DIONOS wordmark
    gfx->fillRect(10, 44, 108, 28, BG);

    uint16_t neonCol = PIP_ORANGE;
    if (el < traceMs) {
      float f = (float)el / (float)traceMs * NUM_SEGS;
      int done = (int)f; float frac = f - done;
      for (int i = 0; i < done && i < NUM_SEGS; i++) {
        gfx->drawLine(STROKES[i].x0 + 1, STROKES[i].y0 + 1, STROKES[i].x1 + 1, STROKES[i].y1 + 1, PIP_AMBER_D);
        gfx->drawLine(STROKES[i].x0, STROKES[i].y0, STROKES[i].x1, STROKES[i].y1, PIP_ORANGE);
      }
      if (done < NUM_SEGS) {
        const Seg &s = STROKES[done];
        int tx = s.x0 + (int)((s.x1 - s.x0) * frac), ty = s.y0 + (int)((s.y1 - s.y0) * frac);
        gfx->drawLine(s.x0, s.y0, tx, ty, PIP_ORANGE);
        gfx->drawLine(emitterX, emitterY, tx, ty, AMBER);
        gfx->fillCircle(tx, ty, 2, WHITE);
      }
    } else {
      uint32_t he = el - traceMs;
      if ((he % 970) < 45) neonCol = PIP_AMBER_D;
      else if ((he % 1610) < 35) neonCol = WHITE;
      else neonCol = ((he / 90) % 2) ? PIP_ORANGE : AMBER;
      for (int i = 0; i < NUM_SEGS; i++) {
        gfx->drawLine(STROKES[i].x0 - 1, STROKES[i].y0, STROKES[i].x1 - 1, STROKES[i].y1, BG);
        gfx->drawLine(STROKES[i].x0 + 1, STROKES[i].y0, STROKES[i].x1 + 1, STROKES[i].y1, BG);
        gfx->drawLine(STROKES[i].x0, STROKES[i].y0 - 1, STROKES[i].x1, STROKES[i].y1 - 1, BG);
        gfx->drawLine(STROKES[i].x0, STROKES[i].y0 + 1, STROKES[i].x1, STROKES[i].y1 + 1, BG);
        gfx->drawLine(STROKES[i].x0, STROKES[i].y0, STROKES[i].x1, STROKES[i].y1, neonCol);
      }
      gfx->drawFastHLine(16, 76, 96, PIP_AMBER_D);
    }

    // Dark bottom fade for crisp readability
    gfx->fillRect(0, 96, 128, 32, BG);
    centre(104, 1, AMBER, verLine);
    flushGfx(); delay(35);
  }
}

static void menuRow(int y, int h, uint16_t col, const String &txt, bool sel) {
  uint16_t bg = sel ? DIM : BG;
  gfx->fillRect(6, y - 2, 114, h, bg);
  if (sel) {
    gfx->drawFastVLine(6, y - 2, h, AMBER); gfx->drawFastHLine(6, y - 2, 5, AMBER); gfx->drawFastHLine(6, y - 2 + h - 1, 5, AMBER);
    gfx->setTextSize(1); gfx->setTextColor(AMBER, bg); gfx->setCursor(10, y); gfx->print(">");
  }
  gfx->setTextSize(1); gfx->setTextColor(col, bg);
  int16_t x1, y1; uint16_t w, th;
  gfx->getTextBounds(txt.c_str(), 0, y, &x1, &y1, &w, &th);
  gfx->setCursor(max(18, (128 - (int)w) / 2), y); gfx->print(txt);
}
static void drawList(const char *title, const char *const *items, int n, int cursor, int y0, int step, const char *, const char *) {
  bool entering = cachedMode != mode;
  auto row = [&](int i) { menuRow(y0 + i * step, step - 1, i == cursor ? AMBER : BRIGHT, String(items[i]), i == cursor); };
  if (entering) { frame(title); for (int i = 0; i < n; i++) row(i); }
  else if (cursor != cachedCursor) { if (cachedCursor >= 0) row(cachedCursor); row(cursor); }
  cachedCursor = cursor; cachedMode = mode; uiDirty = false;
}
static void rainHud(int y, float v) {
  gfx->fillRect(6, y - 4, 116, 26, BG);
  bool stale = wxAt && millis() - wxAt > 35UL * 60000UL;
  String c = wxCond; c.toLowerCase(); bool has = wxTempC != 999;
  uint16_t main = !has ? DIM : stale ? MID : BRIGHT;
  auto cloud = [&](uint16_t col) {
    gfx->fillCircle(28, y + 6, 6, col); gfx->fillCircle(37, y + 3, 8, col);
    gfx->fillCircle(46, y + 6, 6, col); gfx->fillRect(22, y + 6, 30, 6, col);
  };
  if (has && (c.indexOf("clear") >= 0 || c.indexOf("sun") >= 0)) {
    gfx->fillCircle(37, y + 8, 7, AMBER);
    for (int i = 0; i < 8; i++) { float a = i * 0.785f + animPhase * 0.22f; gfx->drawLine(37 + cosf(a) * 10, y + 8 + sinf(a) * 10, 37 + cosf(a) * 13, y + 8 + sinf(a) * 13, AMBER); }
  } else {
    cloud(main);
    if (has && (c.indexOf("rain") >= 0 || c.indexOf("drizzle") >= 0 || c.indexOf("shower") >= 0))
      for (int i = 0; i < 4; i++) { int dropY = y + 14 + ((int)(animPhase * 2.4f) + i * 2) % 5; gfx->drawLine(25 + i * 8, dropY, 22 + i * 8, dropY + 4, BRIGHT); }
  }
  (void)v;
  if (has) {
    char numBuf[12]; snprintf(numBuf, sizeof(numBuf), "%d", wxTempC);
    gfx->setTextWrap(false); gfx->setTextSize(2); gfx->setTextColor(AMBER, BG);
    gfx->setCursor(62, y); gfx->print(numBuf);
    int16_t x1, y1; uint16_t nw, nh;
    gfx->getTextBounds(numBuf, 62, y, &x1, &y1, &nw, &nh);
    int degX = 62 + (int)nw + 4;
    gfx->drawCircle(degX, y + 2, 2, AMBER);
    gfx->setCursor(degX + 5, y + 2); gfx->setTextSize(1); gfx->print("c");
  } else {
    gfx->setTextWrap(false); gfx->setTextSize(2); gfx->setTextColor(AMBER, BG);
    gfx->setCursor(62, y); gfx->print("--");
    gfx->drawCircle(90, y + 2, 2, AMBER);
    gfx->setCursor(95, y + 2); gfx->setTextSize(1); gfx->print("c");
  }
  if (wxHum >= 0) { char hb[16]; snprintf(hb, sizeof(hb), "HUM:%d%%", wxHum); gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(62, y + 16); gfx->print(hb); }
  else if (!isJunkWxLoc(wxLoc)) { gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(62, y + 16); gfx->print(wxLoc.substring(0, 9)); }
}

static void updateChargeTimer(uint32_t now, float vbat) {
  bool charging = (digitalRead(CHRG_IN) == LOW) && (mode != M_LEDTEST) && (mode != M_NAV);
  if (charging && !chargeActive) {
    chargeActive = true; chargeHitNearFull = false; chargeSessionDone = false;
    chargeStartMs = now; chargeFullSinceMs = 0; chargeScreenUntil = now + 4000UL;
    if (screenSleeping) backlight(true);
    mode = M_CHARGE; cachedMode = (Mode)-1; uiDirty = true;
  }
  if (charging && chargeActive) {
    if (vbat >= 4.05f) chargeHitNearFull = true;
    if (vbat >= 4.15f) {
      if (!chargeFullSinceMs) chargeFullSinceMs = now;
      else if (!chargeSessionDone && (now - chargeFullSinceMs >= 30000UL)) {
        lastChargeSec = (now - chargeStartMs) / 1000UL; chargeSessionDone = true;
      }
    } else chargeFullSinceMs = 0;
  }
  if (!charging && chargeActive) {
    if (!chargeSessionDone && chargeHitNearFull && (now - chargeStartMs >= 60000UL)) {
      lastChargeSec = (now - chargeStartMs) / 1000UL;
    }
    chargeActive = false; chargeHitNearFull = false; chargeFullSinceMs = 0; chargeScreenUntil = 0;
    lastActivity = now;
    if (brightIdx == 0) brightIdx = 4;
    backlight(true);
    if (mode == M_CHARGE) mode = M_WATCH;
    cachedMode = (Mode)-1; uiDirty = true;
  }
}
static void formatChargeTime(char *out, size_t len) {
  if (chargeActive) {
    uint32_t el = (millis() - chargeStartMs) / 1000UL;
    snprintf(out, len, "CHG: %lum%02lus", (unsigned long)(el / 60), (unsigned long)(el % 60));
  } else if (lastChargeSec > 0) {
    snprintf(out, len, "CHG: %lum%02lus", (unsigned long)(lastChargeSec / 60), (unsigned long)(lastChargeSec % 60));
  } else snprintf(out, len, "CHG: --");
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
static void applyEpoch(time_t e) {
  if (e < 1700000000) return;
  timeval tv{e, 0}; settimeofday(&tv, nullptr); applyTz();
  rfStatus = writeRtc(e) ? "RTC+BLE SYNCED" : "BLE SYNC (NO RTC)"; timeSynced = true; uiDirty = true;
}
static void savePrefs() {
  prefs.begin("dionos", false);
  prefs.putBool("vib", vibOn); prefs.putInt("bri", brightIdx); prefs.putInt("lbri", ledBright);
  prefs.putInt("aoff", autoOffIdx); prefs.putInt("aslp", appSleepIdx);
  prefs.putString("ssid", savedSsid); prefs.putString("pass", savedPass); prefs.putBool("antp", autoNtp);
  prefs.putInt("wcnt", wifiCount); prefs.putInt("theme", themeIdx);
  for (int i = 0; i < 8; i++) { char k[5]; snprintf(k,5,"ws%d",i); prefs.putString(k, wifiSsids[i]); snprintf(k,5,"wp%d",i); prefs.putString(k, wifiPasses[i]); }
  prefs.putBool("alm_en", alarmOn); prefs.putInt("alm_h", alarmH); prefs.putInt("alm_m", alarmM);
  prefs.putInt("tmr_m", timerSetMin); prefs.putInt("vstr", vibStr);
  prefs.end();
}
static void loadPrefs() {
  prefs.begin("dionos", true);
  vibOn = prefs.getBool("vib", true); brightIdx = prefs.getInt("bri", 4); ledBright = prefs.getInt("lbri", 2);
  autoOffIdx = prefs.getInt("aoff", 2); appSleepIdx = prefs.getInt("aslp", 2);
  savedSsid = prefs.getString("ssid", ""); savedPass = prefs.getString("pass", ""); autoNtp = prefs.getBool("antp", true);
  wifiCount = constrain(prefs.getInt("wcnt", 0), 0, 8);
  themeIdx = constrain(prefs.getInt("theme", 0), 0, 8);
  for (int i = 0; i < 8; i++) { char k[5]; snprintf(k,5,"ws%d",i); wifiSsids[i] = prefs.getString(k, ""); snprintf(k,5,"wp%d",i); wifiPasses[i] = prefs.getString(k, ""); }
  alarmOn = prefs.getBool("alm_en", false); alarmH = prefs.getInt("alm_h", 7); alarmM = prefs.getInt("alm_m", 0);
  timerSetMin = prefs.getInt("tmr_m", 5); vibStr = prefs.getInt("vstr", 1);
  prefs.end();
  brightIdx = constrain(brightIdx, 0, 4); ledBright = constrain(ledBright, 0, 2); vibStr = constrain(vibStr, 0, 2);
  autoOffIdx = constrain(autoOffIdx, 0, 3); appSleepIdx = constrain(appSleepIdx, 0, 3);
  alarmH = constrain(alarmH, 0, 23); alarmM = constrain(alarmM, 0, 59); timerSetMin = constrain(timerSetMin, 1, 180);
  timerRemain = (uint32_t)timerSetMin * 60000UL;
  if (!wifiCount && savedSsid.length()) { wifiSsids[0] = savedSsid; wifiPasses[0] = savedPass; wifiCount = 1; }
  if (wifiCount) { savedSsid = wifiSsids[0]; savedPass = wifiPasses[0]; }
  applyTheme(themeIdx);
}
static void rememberWifi(const String &ssid, const String &pass) {
  int at = -1;
  for (int i = 0; i < wifiCount; i++) if (wifiSsids[i] == ssid) at = i;
  if (at < 0) { at = min(wifiCount, 7); if (wifiCount < 8) wifiCount++; }
  for (int i = at; i > 0; i--) { wifiSsids[i] = wifiSsids[i-1]; wifiPasses[i] = wifiPasses[i-1]; }
  wifiSsids[0] = ssid; wifiPasses[0] = pass; savedSsid = ssid; savedPass = pass; savePrefs();
}
static void radioOff() {
  if (wifiCloneActive) return;
  WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
  if (bleInit) NimBLEDevice::getAdvertising()->start();
}
static bool joinWifi() {
  vibroStop();
  if (!wifiCount) { rfStatus = "NO WIFI SAVED"; return false; }
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  for (int n = 0; n < wifiCount; n++) {
    rfStatus = "JOIN " + wifiSsids[n].substring(0, 12);
    WiFi.disconnect(true); delay(100);
    WiFi.begin(wifiSsids[n].c_str(), wifiPasses[n].c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) delay(250);
    if (WiFi.status() == WL_CONNECTED) {
      wifiBlueUntil = millis() + 60000UL;
      if (n) rememberWifi(wifiSsids[n], wifiPasses[n]);
      return true;
    }
  }
  rfStatus = "WIFI CONN FAIL"; radioOff(); return false;
}
static void sortScans() {
  std::sort(scans.begin(), scans.end(), [](const Scan &a, const Scan &b) { return a.rssi > b.rssi; });
  if (!scans.empty()) setLeds(constrain((scans[0].rssi + 90) / 12, 0, 4));
}
static void runWifiScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfDetailActive = false; rfStatus = "SCANNING 2.4G...";
  drawScanProgress("WIFI SCAN", "SCANNING 2.4G...", 15);
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true); lastWifi = max(n, 0);
  drawScanProgress("WIFI SCAN", "PARSING APS...", 65);
  for (int i = 0; i < n; i++) {
    String ssid = WiFi.SSID(i); if (!ssid.length()) continue;
    auto it = std::find_if(scans.begin(), scans.end(), [&](const Scan &s) { return s.full == ssid; });
    Scan e{ssid.substring(0, 12), ssid, WiFi.RSSI(i), WiFi.channel(i), WiFi.BSSIDstr(i), (int)WiFi.encryptionType(i)};
    if (it == scans.end()) scans.push_back(e); else if (e.rssi > it->rssi) *it = e;
  }
  WiFi.scanDelete(); radioOff(); sortScans();
  if ((int)scans.size() > 12) scans.resize(12);
  rfStatus = String("FOUND: ") + (int)scans.size() + " APS";
  drawScanProgress("WIFI SCAN", rfStatus.c_str(), 100);
  pulseVibro(45); uiDirty = true;
}

static bool confirmUpdatePrompt(const String &curVer, const String &newVer) {
  bool yes = true;
  while (true) {
    frame("OTA CHECK");
    centre(28, 1, MID, "CUR: v" + curVer); centre(44, 1, AMBER, "NEW: v" + newVer); centre(62, 1, BRIGHT, "UPDATE NOW?");
    gfx->fillRect(16, 80, 42, 20, yes ? DIM : BG); gfx->drawRect(16, 80, 42, 20, yes ? BRIGHT : MID);
    gfx->setTextSize(1); gfx->setTextColor(yes ? BRIGHT : MID, yes ? DIM : BG); gfx->setCursor(28, 86); gfx->print("YES");
    gfx->fillRect(70, 80, 42, 20, !yes ? DIM : BG); gfx->drawRect(70, 80, 42, 20, !yes ? WARN : MID);
    gfx->setTextColor(!yes ? WARN : MID, !yes ? DIM : BG); gfx->setCursor(85, 86); gfx->print("NO");
    centre(114, 1, MID, "L/R:SEL CLK:OK"); flushGfx();
    if (btnEdgePin(LEVER_L) || btnEdgePin(LEVER_R)) { yes = !yes; pulseVibro(20); }
    if (btnEdgePin(LEVER_PUSH)) { pulseVibro(30); return yes; }
    if (btnEdgePin(BTN_BACK)) { pulseVibro(20); return false; }
    delay(25);
  }
}
static void runGitHubOta() {
  vibroStop(); String curVer = dionosNormalizeVer(OTA_CFG.fwVersion);
  frame("OTA CHECK"); centre(38, 1, AMBER, "CONNECTING..."); centre(56, 1, MID, "CUR: v" + curVer); flushGfx();
  if (!joinWifi()) { rfStatus = "OTA WIFI FAIL"; uiDirty = true; return; }
  NetworkClientSecure client; client.setInsecure();
  String newVer = dionosNormalizeVer(dionosFetchLatestTag(client, OTA_CFG.latestApi));
  if (!newVer.length()) {
    radioOff(); rfStatus = "TAG CHECK FAIL"; frame("OTA CHECK"); centre(52, 1, WARN, "CHECK FAILED"); flushGfx(); delay(1400); uiDirty = true; return;
  }
  if (newVer == curVer) {
    radioOff(); rfStatus = "UP TO DATE"; frame("OTA CHECK"); centre(46, 1, BRIGHT, "NO UPDATE"); centre(64, 1, MID, "v" + curVer + " LATEST"); flushGfx(); delay(1600); uiDirty = true; return;
  }
  if (!confirmUpdatePrompt(curVer, newVer)) { radioOff(); rfStatus = "OTA CANCELLED"; uiDirty = true; return; }
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS); httpUpdate.rebootOnUpdate(true);
  int lastPct = -1;
  httpUpdate.onProgress([&](int cur, int total) {
    int pct = total > 0 ? (cur * 100) / total : 0; if (pct == lastPct) return; lastPct = pct;
    frame("OTA DOWNLOAD"); centre(32, 1, AMBER, "v" + curVer + " -> v" + newVer);
    char pb[12]; snprintf(pb, sizeof(pb), "%d%%", pct); centre(52, 2, BRIGHT, pb);
    gfx->drawRect(14, 84, 100, 12, MID); gfx->fillRect(15, 85, constrain(pct, 0, 98), 10, BRIGHT); flushGfx();
  });
  t_httpUpdate_return ret = httpUpdate.update(client, OTA_CFG.binUrl);
  radioOff(); frame("GITHUB OTA");
  if (ret == HTTP_UPDATE_FAILED) { rfStatus = "OTA ERR " + String(httpUpdate.getLastError()); centre(56, 1, WARN, "OTA FAILED"); pulseVibro(150); }
  else if (ret == HTTP_UPDATE_NO_UPDATES) { rfStatus = "NO OTA UPDATE"; centre(56, 1, AMBER, "NO UPDATE"); }
  else { rfStatus = "OTA OK"; centre(56, 1, BRIGHT, "REBOOTING..."); }
  flushGfx(); delay(1500); uiDirty = true;
}
static void runHardReset() {
  uint32_t start = millis(); bool yes = false;
  while (true) {
    uint32_t elapsed = millis() - start; bool unlocked = elapsed >= 3000;
    int remain = unlocked ? 0 : (int)((3000 - elapsed + 999) / 1000);
    frame("HARD RESET"); centre(26, 1, WARN, "WIPE ALL DATA?"); centre(42, 1, MID, "DEFAULTS & WIFI");
    if (!unlocked) { char cb[20]; snprintf(cb, sizeof(cb), "WAIT %dS...", remain); centre(64, 2, AMBER, cb); centre(108, 1, DIM, "CONTROLS LOCKED"); }
    else {
      gfx->fillRect(16, 68, 42, 20, yes ? DIM : BG); gfx->drawRect(16, 68, 42, 20, yes ? WARN : MID);
      gfx->setTextSize(1); gfx->setTextColor(yes ? WARN : MID, yes ? DIM : BG); gfx->setCursor(28, 74); gfx->print("YES");
      gfx->fillRect(70, 68, 42, 20, !yes ? DIM : BG); gfx->drawRect(70, 68, 42, 20, !yes ? BRIGHT : MID);
      gfx->setTextColor(!yes ? BRIGHT : MID, !yes ? DIM : BG); gfx->setCursor(85, 74); gfx->print("NO");
      centre(108, 1, MID, "L/R:SEL CLK:OK");
    }
    flushGfx();
    if (unlocked) {
      if (btnEdgePin(LEVER_L) || btnEdgePin(LEVER_R)) { yes = !yes; pulseVibro(20); }
      if (btnEdgePin(LEVER_PUSH)) {
        if (yes) {
          prefs.begin("dionos", false); prefs.clear(); prefs.end();
          prefs.begin("wardrive", false); prefs.clear(); prefs.end();
          frame("HARD RESET"); centre(54, 1, WARN, "WIPING..."); flushGfx(); pulseVibro(150); delay(800); ESP.restart();
        }
        pulseVibro(20); mode = M_WATCH; cachedMode = (Mode)-1; uiDirty = true; return;
      }
      if (btnEdgePin(BTN_BACK)) { pulseVibro(20); uiDirty = true; return; }
    }
    delay(40);
  }
}

static void ingestBleScanResults(const NimBLEScanResults &r, bool showProgress) {
  lastBle = r.getCount();
  if (lastBle > 0) bleBlueUntil = millis() + 60000UL;
  if (showProgress) drawScanProgress("BLE SCAN", "SORTING DEVS...", 70);
  scans.clear();
  for (int i = 0; i < lastBle; i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i);
    String name = d->getName().c_str(); if (!name.length()) name = d->getAddress().toString().c_str();
    scans.push_back({name.substring(0, 12), name, d->getRSSI(), 0, d->getAddress().toString().c_str(), 0});
  }
  sortScans();
  if ((int)scans.size() > 12) scans.resize(12);
}

static void serviceBleRadar(uint32_t now) {
  if (!bleInit || mode != M_RF_RUN || rfCur != 2 || screenSleeping) return;
  NimBLEScan *scan = NimBLEDevice::getScan();
  if (!radarScanRunning && !scan->isScanning() && (now - lastRadarScanAt >= 2600UL)) {
    lastRadarScanAt = now;
    radarScanRunning = true;
    scan->setActiveScan(true);
    if (!scan->start(1200, [](NimBLEScanResults r) {
      ingestBleScanResults(r, false);
      NimBLEDevice::getScan()->clearResults();
      radarScanRunning = false;
    }, false)) {
      radarScanRunning = false;
    }
  }
}

static void runBleScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfDetailActive = false; rfStatus = "BLE SWEEP..."; if (!bleInit) return;
  drawScanProgress("BLE SCAN", "SWEEPING BLE...", 15);
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(true);
  NimBLEScanResults r = scan->getResults(2500, false);
  ingestBleScanResults(r, true);
  scan->clearResults();
  rfStatus = String("BLE: ") + lastBle + " DEVS"; drawScanProgress("BLE SCAN", rfStatus.c_str(), 100); pulseVibro(45); uiDirty = true;
}
static void runChannelScan() {
  vibroStop(); scans.clear(); memset(chanCount, 0, sizeof(chanCount)); rfDetailActive = false; rfStatus = "CHAN SWEEP...";
  drawScanProgress("CHAN GRAPH", "SCANNING 1-13...", 20);
  if (bleInit) NimBLEDevice::getAdvertising()->stop(); WiFi.mode(WIFI_STA); WiFi.disconnect();
  int n = WiFi.scanNetworks(false, true); lastWifi = max(n, 0);
  drawScanProgress("CHAN GRAPH", "COUNTING APS...", 75);
  for (int i = 0; i < n; i++) { int ch = WiFi.channel(i); if (ch >= 1 && ch <= 13) chanCount[ch]++; }
  WiFi.scanDelete(); radioOff(); rfStatus = String("APS: ") + lastWifi; drawScanProgress("CHAN GRAPH", rfStatus.c_str(), 100); pulseVibro(45); uiDirty = true;
}
static void runGatewayPorts() {
  vibroStop(); scans.clear(); gatewayStr = ""; rfStatus = "JOINING WIFI..."; uiDirty = true;
  drawScanProgress("GW PORTS", "JOINING WIFI...", 10); if (!joinWifi()) { uiDirty = true; return; }
  IPAddress gw = WiFi.gatewayIP(); gatewayStr = gw.toString();
  static const int PORTS[] = {53,80,443,22,23,8080,8443,1900,5000,7547};
  static const char *NAMES[] = {"DNS","HTTP","HTTPS","SSH","TELNET","HTTP-ALT","HTTPS-ALT","UPNP","UPNP-ALT","TR069"};
  for (int i = 0; i < 10; i++) {
    char pb[20]; snprintf(pb, sizeof(pb), "PORT %d", PORTS[i]); drawScanProgress("GW PORTS", pb, 15 + (i * 80) / 10);
    WiFiClient c; if (c.connect(gw, PORTS[i], 350)) { scans.push_back({String(PORTS[i]) + " " + NAMES[i], String(PORTS[i]), 0, 0}); c.stop(); } delay(20);
  }
  radioOff(); rfStatus = String("OPEN: ") + (int)scans.size() + " PORTS"; drawScanProgress("GW PORTS", rfStatus.c_str(), 100); pulseVibro(45); uiDirty = true;
}
static void runTrackerScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfStatus = "TRACKER SWEEP..."; if (!bleInit) return;
  drawScanProgress("TRACKERS", "SWEEPING 4S...", 15);
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(true); NimBLEScanResults r = scan->getResults(4000, false);
  bleBlueUntil = millis() + 60000UL;
  drawScanProgress("TRACKERS", "FILTERING TAGS...", 70);
  for (int i = 0; i < r.getCount(); i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i); String kind = ""; std::string mfr = d->getManufacturerData();
    if (mfr.size() >= 3 && (uint8_t)mfr[0] == 0x4C && (uint8_t)mfr[1] == 0x00 && (uint8_t)mfr[2] == 0x12) kind = "AIRTAG?";
    else if (d->isAdvertisingService(NimBLEUUID((uint16_t)0xFEED))) kind = "TILE";
    else if (d->isAdvertisingService(NimBLEUUID((uint16_t)0xFD5A))) kind = "SMARTTAG";
    else if (d->isAdvertisingService(NimBLEUUID((uint16_t)0xFE2C))) kind = "FINDMY";
    if (!kind.length()) continue;
    String addr = d->getAddress().toString().c_str(); scans.push_back({kind, addr, d->getRSSI(), 0, addr, 0});
  }
  scan->clearResults(); sortScans(); rfStatus = String("TRACKERS: ") + (int)scans.size(); drawScanProgress("TRACKERS", rfStatus.c_str(), 100);
  if (!scans.empty()) pulseVibro(80); uiDirty = true;
}
static void IRAM_ATTR deauthCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  uint8_t fc = ((const wifi_promiscuous_pkt_t *)buf)->payload[0];
  if (fc == 0xC0 || fc == 0xA0) deauthCount++;
}
static void sniffChannels(const char *title, void (*cb)(void *, wifi_promiscuous_pkt_type_t), int secsEach) {
  if (bleInit) NimBLEDevice::getAdvertising()->stop(); WiFi.mode(WIFI_STA); WiFi.disconnect();
  esp_wifi_set_promiscuous(true); esp_wifi_set_promiscuous_rx_cb(cb);
  const int chans[3] = {1, 6, 11};
  for (int i = 0; i < 3; i++) {
    char cb2[20]; snprintf(cb2, sizeof(cb2), "LISTEN CH %d", chans[i]); drawScanProgress(title, cb2, 15 + i * 30);
    esp_wifi_set_channel(chans[i], WIFI_SECOND_CHAN_NONE); delay(secsEach * 1000);
  }
  esp_wifi_set_promiscuous(false); radioOff();
}
static void runDeauthWatch() { vibroStop(); scans.clear(); deauthCount = 0; sniffChannels("DEAUTH WATCH", &deauthCb, 3); rfStatus = String("DEAUTH FRAMES: ") + deauthCount; drawScanProgress("DEAUTH WATCH", rfStatus.c_str(), 100); if (deauthCount > 5) pulseVibro(90); uiDirty = true; }
static void runWardrive() {
  runWifiScan(); prefs.begin("wardrive", false); String log = prefs.getString("log", ""); wardriveTotal = prefs.getInt("total", 0);
  char ts[20]; time_t nowSec = time(nullptr); struct tm *t = localtime(&nowSec);
  snprintf(ts, sizeof(ts), "%02d/%02d %02d:%02d", t->tm_mday, t->tm_mon + 1, t->tm_hour, t->tm_min);
  for (auto &e : scans) { if (log.indexOf(e.bssid) >= 0) continue; log += String(ts) + " " + e.full + " " + e.bssid + " c" + e.channel + " " + e.rssi + "\n"; wardriveTotal++; }
  if (log.length() > 1800) log = log.substring(log.length() - 1800);
  prefs.putString("log", log); prefs.putInt("total", wardriveTotal); prefs.end(); rfStatus = String("LOGGED TOTAL: ") + wardriveTotal; uiDirty = true;
}
static void IRAM_ATTR eapolCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_DATA) return;
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  for (int i = 24; i + 1 < p->rx_ctrl.sig_len && i < 80; i++) if (p->payload[i] == 0x88 && p->payload[i + 1] == 0x8E) { eapolCount++; return; }
}
static void runHandshake() { vibroStop(); scans.clear(); eapolCount = 0; sniffChannels("HANDSHAKE", &eapolCb, 4); rfStatus = String("EAPOL FRAMES: ") + eapolCount; drawScanProgress("HANDSHAKE", rfStatus.c_str(), 100); if (eapolCount >= 2) pulseVibro(90); uiDirty = true; }
static void IRAM_ATTR probeCb(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (type != WIFI_PKT_MGMT) return;
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  if (p->payload[0] != 0x40 || p->rx_ctrl.sig_len < 26 || p->payload[24] != 0) return;
  int sl = p->payload[25]; if (sl < 1 || sl > 32 || 26 + sl > p->rx_ctrl.sig_len) return;
  char name[33]; memcpy(name, p->payload + 26, sl); name[sl] = 0;
  for (int i = 0; i < probeFound; i++) if (strcmp(probeNames[i], name) == 0) return;
  if (probeFound < 8) { strcpy(probeNames[probeFound], name); probeFound++; }
}
static void runProbeSniff() {
  vibroStop(); scans.clear(); probeFound = 0; memset(probeNames, 0, sizeof(probeNames)); sniffChannels("PROBE SNIFF", &probeCb, 3);
  for (int i = 0; i < probeFound; i++) scans.push_back({String(probeNames[i]).substring(0, 12), probeNames[i], 0, 0, "", 0});
  rfListCur = 0; rfStatus = String("SSIDS HEARD: ") + probeFound; drawScanProgress("PROBE SNIFF", rfStatus.c_str(), 100); pulseVibro(45); uiDirty = true;
}
static void runRogueAp() {
  vibroStop(); std::vector<Scan> dups; drawScanProgress("ROGUE AP", "SCANNING 2.4G...", 20);
  if (bleInit) NimBLEDevice::getAdvertising()->stop(); WiFi.mode(WIFI_STA); WiFi.disconnect(); int n = WiFi.scanNetworks(false, true);
  drawScanProgress("ROGUE AP", "CHECKING BSSID...", 70);
  for (int i = 0; i < n; i++) for (int j = i + 1; j < n; j++)
    if (WiFi.SSID(i) == WiFi.SSID(j) && WiFi.SSID(i).length() && WiFi.BSSIDstr(i) != WiFi.BSSIDstr(j)) {
      bool seen = false; for (auto &d : dups) if (d.bssid == WiFi.BSSIDstr(j)) seen = true;
      if (!seen) dups.push_back({WiFi.SSID(j).substring(0, 12), WiFi.SSID(j), WiFi.RSSI(j), WiFi.channel(j), WiFi.BSSIDstr(j), 0});
    }
  WiFi.scanDelete(); radioOff(); scans = dups; rfListCur = 0;
  rfStatus = dups.empty() ? "NO DUPLICATE SSIDS" : String("DUP SSIDS: ") + (int)dups.size();
  drawScanProgress("ROGUE AP", rfStatus.c_str(), 100); if (!dups.empty()) pulseVibro(90); uiDirty = true;
}
static String gatewayMac() {
  IPAddress gw = WiFi.gatewayIP(); WiFiClient c; c.connect(gw, 80, 800); c.stop(); delay(300);
  for (int i = 0; i < ARP_TABLE_SIZE; i++) {
    ip4_addr_t *ip; netif *nif; eth_addr *mac;
    if (etharp_get_entry(i, &ip, &nif, &mac) && ip && ip4_addr1(ip) == gw[0] && ip4_addr2(ip) == gw[1] && ip4_addr3(ip) == gw[2] && ip4_addr4(ip) == gw[3]) {
      char b[18]; snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", mac->addr[0], mac->addr[1], mac->addr[2], mac->addr[3], mac->addr[4], mac->addr[5]);
      return String(b);
    }
  }
  return "";
}
static void runArpWatch() {
  vibroStop(); scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true; drawScanProgress("ARP WATCH", "JOINING WIFI...", 20);
  if (!joinWifi()) { uiDirty = true; return; }
  drawScanProgress("ARP WATCH", "READING GW MAC...", 65); String mac = gatewayMac(), gw = WiFi.gatewayIP().toString(); radioOff();
  if (!mac.length()) { rfStatus = "GW MAC NOT FOUND"; uiDirty = true; return; }
  prefs.begin("dionos", false); String saved = prefs.getString("gwmac", ""); if (!saved.length()) { prefs.putString("gwmac", mac); saved = mac; } prefs.end();
  scans.push_back({"GW " + gw, gw, 0, 0, mac, 0}); scans.push_back({mac.substring(0, 12), mac, 0, 0, mac, 0});
  rfListCur = 0; rfStatus = (saved == mac) ? "GW MAC UNCHANGED" : "GW MAC CHANGED!"; drawScanProgress("ARP WATCH", rfStatus.c_str(), 100); if (saved != mac) pulseVibro(150); uiDirty = true;
}
static void runBanners() {
  vibroStop(); scans.clear(); gatewayStr = ""; rfStatus = "JOINING WIFI..."; uiDirty = true; drawScanProgress("BANNERS", "JOINING WIFI...", 10);
  if (!joinWifi()) { uiDirty = true; return; }
  IPAddress gw = WiFi.gatewayIP(); gatewayStr = gw.toString();
  static const int PORTS[] = {21,22,23,53,80,443,8080,8443,1900,5000,7547};
  for (int i = 0; i < 11; i++) {
    char pb[20]; snprintf(pb, sizeof(pb), "GRAB %d", PORTS[i]); drawScanProgress("BANNERS", pb, 15 + (i * 80) / 11);
    WiFiClient c; if (!c.connect(gw, PORTS[i], 400)) continue;
    if (PORTS[i] == 80 || PORTS[i] == 8080) c.print("HEAD / HTTP/1.0\r\n\r\n");
    String banner; uint32_t t0 = millis();
    while (millis() - t0 < 700) { while (c.available() && banner.length() < 60) { char ch = c.read(); if (ch == '\n') { t0 = 0; break; } if (ch >= 32 && ch < 127) banner += ch; } if (!t0) break; delay(20); }
    c.stop(); if (!banner.length()) banner = "(silent)";
    scans.push_back({String(PORTS[i]) + " " + banner.substring(0, 8), String(PORTS[i]) + ": " + banner, 0, 0, "", 0});
  }
  radioOff(); rfListCur = 0; rfStatus = String("SERVICES: ") + (int)scans.size(); drawScanProgress("BANNERS", rfStatus.c_str(), 100); pulseVibro(45); uiDirty = true;
}
static void runGattPick() { gattStage = false; runBleScan(); rfStatus = "PICK DEVICE, CLICK"; }
static void runBeacon() {
  scans.clear();
  if (!beaconOn) { if (bleInit) { NimBLEAdvertising *adv = NimBLEDevice::getAdvertising(); adv->stop(); NimBLEAdvertisementData d; d.setName("I'M WATCHING YOU"); adv->setAdvertisementData(d); adv->start(); } beaconOn = true; rfStatus = "BROADCASTING..."; scans.push_back({"I'M WATCHING", "I'M WATCHING YOU", 0, 0}); }
  else { if (bleInit) { NimBLEAdvertising *adv = NimBLEDevice::getAdvertising(); adv->stop(); NimBLEAdvertisementData d; d.setName(DEVICE_NAME); d.addServiceUUID(NimBLEUUID(SVC_UUID)); adv->setAdvertisementData(d); adv->start(); } beaconOn = false; rfStatus = "BEACON OFF"; }
  rfListCur = 0; pulseVibro(60); uiDirty = true;
}
static void runPing() {
  scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true; drawScanProgress("PING GW", "JOINING WIFI...", 10);
  if (!joinWifi()) { uiDirty = true; return; }
  IPAddress gw = WiFi.gatewayIP(); gatewayStr = gw.toString(); int ok = 0; long mn = 99999, mx = 0, sum = 0;
  for (int i = 0; i < 10; i++) {
    char pb[20]; snprintf(pb, sizeof(pb), "PING %d/10", i + 1); drawScanProgress("PING GW", pb, 15 + i * 8);
    WiFiClient c; uint32_t t0 = millis(); if (c.connect(gw, 80, 1000)) { long dt = millis() - t0; ok++; sum += dt; mn = min(mn, dt); mx = max(mx, dt); c.stop(); } delay(100);
  }
  radioOff(); char b[32]; if (ok) snprintf(b, sizeof(b), "MIN%ld AVG%ld MAX%ld", mn, sum / ok, mx); else snprintf(b, sizeof(b), "NO REPLIES");
  scans.push_back({String(b).substring(0, 12), b, 0, 0}); rfListCur = 0; rfStatus = String("PING ") + gatewayStr; drawScanProgress("PING GW", rfStatus.c_str(), 100); pulseVibro(60); uiDirty = true;
}
static const char *DNS_HOSTS[] = {"google.com","bbc.co.uk","github.com","example.com"};
static void runDnsPick() { scans.clear(); for (auto *h : DNS_HOSTS) scans.push_back({String(h).substring(0, 12), h, 0, 0}); rfListCur = 0; rfStatus = "PICK HOST, CLICK"; uiDirty = true; }
static void runFinderPick() { finderStage = false; runBleScan(); rfStatus = "PICK DEVICE, CLICK"; }
static void runMdns() {
  scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true; drawScanProgress("MDNS BROWSE", "JOINING WIFI...", 15);
  if (!joinWifi()) { uiDirty = true; return; }
  MDNS.begin("orion"); const char *svcs[][2] = {{"http","tcp"},{"https","tcp"},{"ssh","tcp"}};
  for (int k = 0; k < 3; k++) {
    drawScanProgress("MDNS BROWSE", svcs[k][0], 30 + k * 25); int n = MDNS.queryService(svcs[k][0], svcs[k][1]);
    for (int i = 0; i < n && (int)scans.size() < 15; i++) scans.push_back({String(MDNS.hostname(i)).substring(0, 12), MDNS.hostname(i), 0, MDNS.port(i)});
  }
  MDNS.end(); radioOff(); rfListCur = 0; rfStatus = String("SERVICES: ") + (int)scans.size(); drawScanProgress("MDNS BROWSE", rfStatus.c_str(), 100); pulseVibro(60); uiDirty = true;
}
static void runIbeacon() {
  scans.clear(); rfListCur = 0; if (!bleInit) return; drawScanProgress("IBEACON", "SWEEPING 4S...", 20);
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(false); NimBLEScanResults r = scan->getResults(4000, false);
  bleBlueUntil = millis() + 60000UL;
  drawScanProgress("IBEACON", "DECODING...", 75);
  for (int i = 0; i < r.getCount(); i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i); std::string m = d->getManufacturerData();
    if (m.size() < 25 || (uint8_t)m[0] != 0x4C || (uint8_t)m[1] != 0x00 || (uint8_t)m[2] != 0x02 || (uint8_t)m[3] != 0x15) continue;
    const uint8_t *u = (const uint8_t *)m.data() + 4; int major = (u[16] << 8) | u[17], minor = (u[18] << 8) | u[19];
    scans.push_back({String("MAJ") + major + " MIN" + minor, "", d->getRSSI(), 0});
  }
  scan->clearResults(); sortScans(); rfStatus = String("IBEACONS: ") + (int)scans.size(); drawScanProgress("IBEACON", rfStatus.c_str(), 100); pulseVibro(60); uiDirty = true;
}
static void IRAM_ATTR chanCb(void *, wifi_promiscuous_pkt_type_t) { chanFrames++; }
static void runChanBusy() {
  scans.clear(); memset(chanCount, 0, sizeof(chanCount)); if (bleInit) NimBLEDevice::getAdvertising()->stop(); WiFi.mode(WIFI_STA); WiFi.disconnect();
  esp_wifi_set_promiscuous(true); esp_wifi_set_promiscuous_rx_cb(&chanCb); const int chans[3] = {1, 6, 11};
  for (int i = 0; i < 3; i++) {
    char cb2[20]; snprintf(cb2, sizeof(cb2), "MEASURE CH %d", chans[i]); drawScanProgress("CHAN BUSY", cb2, 15 + i * 30);
    chanFrames = 0; esp_wifi_set_channel(chans[i], WIFI_SECOND_CHAN_NONE); delay(3000); chanCount[chans[i]] = chanFrames;
  }
  esp_wifi_set_promiscuous(false); radioOff(); rfStatus = "FRAMES PER 3S"; drawScanProgress("CHAN BUSY", rfStatus.c_str(), 100); pulseVibro(60); uiDirty = true;
}
static void runCaptive() {
  scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true; drawScanProgress("CAPTIVE?", "JOINING WIFI...", 20);
  if (!joinWifi()) { uiDirty = true; return; }
  drawScanProgress("CAPTIVE?", "PROBING HTTP...", 65); WiFiClient c; String resp;
  if (c.connect("neverssl.com", 80, 3000)) { c.print("GET / HTTP/1.0\r\nHost: neverssl.com\r\n\r\n"); uint32_t t0 = millis(); while (millis() - t0 < 3000 && resp.length() < 200) { while (c.available()) resp += (char)c.read(); if (resp.indexOf("\r\n") > 0) break; delay(20); } c.stop(); }
  radioOff(); bool portal = resp.indexOf("200") < 0; scans.push_back({portal ? "PORTAL?" : "OPEN NET", resp.substring(0, 40), 0, 0});
  rfListCur = 0; rfStatus = portal ? "INTERCEPTED / NO NET" : "NO CAPTIVE PORTAL"; drawScanProgress("CAPTIVE?", rfStatus.c_str(), 100); pulseVibro(portal ? 90 : 50); uiDirty = true;
}
static void runLanHosts() {
  scans.clear(); rfListCur = 0; drawScanProgress("LAN HOSTS", "JOINING WIFI...", 10); if (!joinWifi()) { rfStatus = "WIFI FAIL"; uiDirty = true; return; }
  IPAddress ip = WiFi.localIP();
  for (int h = 1; h <= 30 && (int)scans.size() < 12; h++) {
    IPAddress target(ip[0], ip[1], ip[2], h); WiFiClient c;
    if (c.connect(target, 80, 120) || c.connect(target, 443, 120) || c.connect(target, 53, 120)) { scans.push_back({target.toString().substring(0, 12), target.toString(), 0, h}); c.stop(); }
    if (h % 3 == 0 || h == 30) { char b[20]; snprintf(b, sizeof(b), "SCAN .%d/30", h); drawScanProgress("LAN HOSTS", b, 15 + (h * 80) / 30); }
  }
  radioOff(); rfStatus = String("HOSTS: ") + (int)scans.size(); drawScanProgress("LAN HOSTS", rfStatus.c_str(), 100); pulseVibro(50); uiDirty = true;
}
static void runWolDiscover() {
  scans.clear(); rfListCur = 0; drawScanProgress("WAKE ON LAN", "JOINING WIFI...", 10); if (!joinWifi()) { rfStatus = "WIFI FAIL"; uiDirty = true; return; }
  IPAddress ip = WiFi.localIP(); IPAddress bc = ip; bc[3] = 255; scans.push_back({"BCAST .255", bc.toString(), 0, 9});
  IPAddress gw = WiFi.gatewayIP(); scans.push_back({"GW " + gw.toString().substring(gw.toString().lastIndexOf('.')), gw.toString(), 0, 9});
  for (int h = 1; h <= 30 && (int)scans.size() < 10; h++) {
    IPAddress target(ip[0], ip[1], ip[2], h); WiFiClient c;
    if (c.connect(target, 80, 100) || c.connect(target, 443, 100) || c.connect(target, 9, 100)) { scans.push_back({target.toString().substring(0, 12), target.toString(), 0, 9}); c.stop(); }
    if (h % 5 == 0 || h == 30) { char b[20]; snprintf(b, sizeof(b), "PROBE .%d/30", h); drawScanProgress("WAKE ON LAN", b, 20 + (h * 75) / 30); }
  }
  rfStatus = String("TARGETS: ") + (int)scans.size(); drawScanProgress("WAKE ON LAN", rfStatus.c_str(), 100); pulseVibro(45); uiDirty = true;
}
static void sendWakeOnLanTarget() {
  if (scans.empty()) { runWolDiscover(); return; }
  const Scan &t = scans[rfListCur]; uint8_t pkt[102]; memset(pkt, 0xFF, 6); uint8_t mac[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
  for (int i = 1; i <= 16; i++) memcpy(pkt + i * 6, mac, 6);
  WiFiUDP udp; IPAddress dst; dst.fromString(t.full); udp.beginPacket(dst, 9); udp.write(pkt, sizeof(pkt)); bool ok = udp.endPacket();
  rfStatus = ok ? (String("WOL -> ") + t.label) : String("WOL FAIL"); pulseVibro(ok ? 70 : 120); uiDirty = true;
}
static void runApAudit() {
  vibroStop(); scans.clear(); rfListCur = 0; drawScanProgress("AP AUDIT", "SCANNING 2.4G...", 20);
  if (bleInit) NimBLEDevice::getAdvertising()->stop(); WiFi.mode(WIFI_STA); WiFi.disconnect(); int n = WiFi.scanNetworks(false, true);
  drawScanProgress("AP AUDIT", "AUDITING...", 70); int openN = 0, wepN = 0, wpaN = 0, wpa2N = 0;
  for (int i = 0; i < n; i++) { wifi_auth_mode_t e = WiFi.encryptionType(i); if (e == WIFI_AUTH_OPEN) openN++; else if (e == WIFI_AUTH_WEP) wepN++; else if (e == WIFI_AUTH_WPA_PSK) wpaN++; else wpa2N++; }
  WiFi.scanDelete(); radioOff();
  scans.push_back({String("OPEN: ") + openN, "", 0, 0}); scans.push_back({String("WEP:  ") + wepN, "", 0, 0});
  scans.push_back({String("WPA:  ") + wpaN, "", 0, 0}); scans.push_back({String("WPA2+: ") + wpa2N, "", 0, 0});
  rfStatus = String("AUDITED: ") + max(n, 0); drawScanProgress("AP AUDIT", rfStatus.c_str(), 100); pulseVibro(50); uiDirty = true;
}
static void startClone(int idx) {
  if (idx < 0 || idx >= (int)scans.size()) { rfStatus = "NO AP SELECTED"; return; }
  const Scan &ap = scans[idx]; selectedSSID = ap.full; cloneChannel = constrain(ap.channel, 1, 13);
  vibroStop(); if (bleInit) NimBLEDevice::getAdvertising()->stop(); WiFi.mode(WIFI_AP);
  bool ok = WiFi.softAP(selectedSSID.c_str(), nullptr, cloneChannel, 0, 4); wifiCloneActive = ok;
  rfStatus = ok ? (String("CLONE c") + cloneChannel + ":" + selectedSSID.substring(0, 8)) : "SOFTAP FAIL"; pulseVibro(ok ? 60 : 120); uiDirty = true;
}
static void runWiFiSelect() {
  vibroStop(); scans.clear(); memset(chanCount, 0, sizeof(chanCount)); selectedNetworkIndex = -1; rfListCur = 0; rfStatus = "SELECT NETWORK...";
  drawScanProgress("WIFI CLONE", "SCANNING APS...", 20); if (bleInit) NimBLEDevice::getAdvertising()->stop(); WiFi.mode(WIFI_STA); WiFi.disconnect(); int n = WiFi.scanNetworks(false, true);
  drawScanProgress("WIFI CLONE", "SORTING APS...", 70);
  for (int i = 0; i < n; i++) {
    String ssid = WiFi.SSID(i); if (!ssid.length()) continue; int ch = WiFi.channel(i); if (ch >= 1 && ch <= 13) chanCount[ch]++;
    scans.push_back({ssid.substring(0, 12), ssid, WiFi.RSSI(i), ch, WiFi.BSSIDstr(i), (int)WiFi.encryptionType(i)});
    if (selectedSSID.length() && ssid == selectedSSID) selectedNetworkIndex = (int)scans.size() - 1;
  }
  WiFi.scanDelete(); if (!wifiCloneActive) radioOff(); sortScans();
  if (selectedNetworkIndex < 0 && !scans.empty()) selectedNetworkIndex = 0;
  if (selectedNetworkIndex >= 0) { selectedSSID = scans[selectedNetworkIndex].full; rfListCur = selectedNetworkIndex; }
  rfStatus = scans.empty() ? "NO APS FOUND" : (String("SEL: ") + scans[selectedNetworkIndex].label); drawScanProgress("WIFI CLONE", rfStatus.c_str(), 100); pulseVibro(45); uiDirty = true;
}
static void stopWiFiClone() { vibroStop(); WiFi.softAPdisconnect(true); wifiCloneActive = false; radioOff(); rfStatus = selectedSSID.length() ? (String("STOPPED: ") + selectedSSID.substring(0, 10)) : String("CLONE STOPPED"); pulseVibro(45); uiDirty = true; }
static void startWiFiClone() { if (scans.empty() || selectedNetworkIndex < 0) runWiFiSelect(); if (!scans.empty() && selectedNetworkIndex >= 0) startClone(selectedNetworkIndex); }
static void runWiFiClone() { if (wifiCloneActive) { stopWiFiClone(); return; } runWiFiSelect(); startWiFiClone(); }

static void runRfToolById(int id) {
  rfHoverCur = -1; rfDetailActive = false; mode = M_RF_RUN;
  if (id == 0) runWifiScan(); else if (id == 1 || id == 22) runBleScan(); else if (id == 2) { lastRadarScanAt = 0; if (scans.empty()) runBleScan(); }
  else if (id == 3) runChannelScan(); else if (id == 4) runGatewayPorts(); else if (id == 5) runTrackerScan();
  else if (id == 6) runDeauthWatch(); else if (id == 7) runWardrive(); else if (id == 8) runHandshake();
  else if (id == 9) runGattPick(); else if (id == 10 || id == 26) runRogueAp(); else if (id == 11) runArpWatch();
  else if (id == 12) runBanners(); else if (id == 13) runProbeSniff(); else if (id == 14) runBeacon();
  else if (id == 15) runPing(); else if (id == 16) runDnsPick(); else if (id == 17) runFinderPick();
  else if (id == 18) runMdns(); else if (id == 19) runIbeacon(); else if (id == 20) runChanBusy();
  else if (id == 21) runCaptive(); else if (id == 23) runLanHosts(); else if (id == 24) runWolDiscover();
  else if (id == 25) runApAudit(); else if (id == 27) runWiFiClone();
}
static void openAppById(int id) {
  static const Mode adest[] = {M_CALC,M_SUBNET,M_HEX,M_FLASH,M_QR,M_POMO,M_AGENDA,M_CAMERA,M_BATGRAPH,M_TOTP,M_PASSGEN,M_DICE,M_METRO,M_MORSE,M_MOON,M_NAV,M_LEDTEST,M_UNIT,M_RESIST,M_SIMON,M_BREATH};
  if (id == 3) { ledcDetach(TFT_BL); ledcAttach(TFT_BL, 5000, 8); ledcWrite(TFT_BL, 0); }
  if (id == 16) ledsPwmInit();
  if (id == 20) breathStart = 0;
  if (id == 19) { simonPhase = 0; simonLit = -1; }
  appHoverCur = -1; mode = adest[id];
}

static double calcEval(const String &e) {
  double acc = 0, cur = 0, frac = 0; char op = '+'; bool dot = false, any = false;
  auto apply = [&]() { if (op == '+') acc += cur; else if (op == '-') acc -= cur; else if (op == '*') acc *= cur; else if (op == '/') acc = cur ? acc / cur : 0; else if (op == '%') acc = cur ? fmod(acc, cur) : 0; };
  for (int i = 0; i <= (int)e.length(); i++) { char c = i < (int)e.length() ? e[i] : '+'; if (isDigit(c)) { any = true; if (dot) { frac /= 10; cur += (c - '0') * frac; } else cur = cur * 10 + (c - '0'); } else if (c == '.') { dot = true; frac = 1; } else { if (any || cur) apply(); op = c; cur = 0; dot = false; any = false; } }
  return acc;
}
static String totpCode() {
  uint8_t key[32]; int klen = 0, buffer = 0, bits = 0;
  for (char ch : totpSecret) { int v = ch >= 'A' && ch <= 'Z' ? ch - 'A' : (ch >= '2' && ch <= '7' ? ch - '2' + 26 : -1); if (v < 0) continue; buffer = (buffer << 5) | v; bits += 5; if (bits >= 8 && klen < 32) { bits -= 8; key[klen++] = (buffer >> bits) & 0xFF; } }
  uint64_t counter = (uint64_t)time(nullptr) / 30; uint8_t msg[8]; for (int i = 7; i >= 0; i--) { msg[i] = counter & 0xFF; counter >>= 8; }
  uint8_t hash[20], ipad[64], opad[64], inner[20]; memset(ipad, 0x36, 64); memset(opad, 0x5C, 64);
  for (int i = 0; i < klen && i < 64; i++) { ipad[i] ^= key[i]; opad[i] ^= key[i]; }
  const mbedtls_md_info_t *info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA1);
  uint8_t buf[72]; memcpy(buf, ipad, 64); memcpy(buf + 64, msg, 8); mbedtls_md(info, buf, 72, inner);
  uint8_t buf2[84]; memcpy(buf2, opad, 64); memcpy(buf2 + 64, inner, 20); mbedtls_md(info, buf2, 84, hash);
  int off = hash[19] & 0x0F; uint32_t code = ((hash[off] & 0x7F) << 24) | (hash[off + 1] << 16) | (hash[off + 2] << 8) | hash[off + 3];
  char b[8]; snprintf(b, sizeof(b), "%06lu", (unsigned long)(code % 1000000)); return String(b);
}
static bool syncNtp(bool show) {
  vibroStop(); if (show) { frame("WIFI NTP SYNC"); centre(40, 1, AMBER, savedSsid.substring(0, 16)); centre(62, 1, BRIGHT, "CONNECTING..."); flushGfx(); }
  bool ok = false;
  if (joinWifi()) {
    esp_sntp_stop(); esp_sntp_setoperatingmode(SNTP_OPMODE_POLL); esp_sntp_setservername(0, "pool.ntp.org"); esp_sntp_setservername(1, "time.cloudflare.com"); esp_sntp_set_sync_mode(SNTP_SYNC_MODE_IMMED);
    esp_sntp_init(); applyTz(); uint32_t t0 = millis();
    while (millis() - t0 < 12000) { if (esp_sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED && time(nullptr) >= 1735689600) { rfStatus = writeRtc(time(nullptr)) ? "NTP+RTC SYNCED" : "NTP OK (NO RTC)"; timeSynced = ok = true; break; } delay(250); }
    esp_sntp_stop(); if (!ok) rfStatus = "NTP TIMEOUT"; radioOff();
  }
  if (show) { frame("WIFI NTP SYNC"); centre(54, 1, ok ? BRIGHT : WARN, rfStatus); flushGfx(); pulseVibro(ok ? 60 : 120); delay(900); }
  uiDirty = true; return ok;
}
static void pushAlert(const String &title, const String &body) { ledNotifyUntil = millis() + 4000; alerts[2] = alerts[1]; alerts[1] = alerts[0]; alerts[0] = {title.length() ? title : "ALERT", body}; alertAt = millis(); lastScroll = -1; pulseVibro(90); }
static String jsonField(const String &j, const char *key) {
  String pat = String("\"") + key + "\""; int s = j.indexOf(pat); if (s < 0) return ""; s = j.indexOf(':', s + pat.length()); if (s < 0) return ""; s = j.indexOf('"', s); if (s < 0) return "";
  String out; for (int i = s + 1; i < (int)j.length(); i++) { char c = j[i]; if (c == 92 && i + 1 < (int)j.length()) { out += j[++i]; continue; } if (c == '"') break; out += c; } return out;
}
static float jsonNum(const String &j, const char *key, float dflt) {
  String pat = String("\"") + key + "\""; int s = j.indexOf(pat); if (s < 0) return dflt; s = j.indexOf(':', s + pat.length()); if (s < 0) return dflt; return j.substring(s + 1).toFloat();
}
static void sendGb(const String &msg) {
  if (!bleConn || !txChar) return; String m = msg + "\r\n";
  bleBlueUntil = millis() + 60000UL;
  for (size_t i = 0; i < m.length(); i += 20) { size_t n = min((size_t)20, m.length() - i); txChar->setValue((const uint8_t *)m.c_str() + i, n); txChar->notify(); if (i + n < m.length()) delay(15); }
}
static bool looksLikeNavAlert(const String &src, const String &title, const String &body) {
  String blob = src + " " + title + " " + body; blob.toLowerCase();
  if (blob.indexOf("maps") >= 0 || blob.indexOf("waze") >= 0 || blob.indexOf("navigation") >= 0) return true;
  if (blob.indexOf("turn ") >= 0 || blob.indexOf("roundabout") >= 0 || blob.indexOf("exit ") >= 0 || blob.indexOf("merge ") >= 0 || blob.indexOf("head ") >= 0 || blob.indexOf("onto ") >= 0) return true;
  return false;
}
static void handleBle(const String &raw) {
  String line = raw; line.trim();
  bleBlueUntil = millis() + 60000UL;
  if (line.length()) { rxHist[2]=rxHist[1]; rxHist[1]=rxHist[0]; rxHist[0]=line; lastRx = line; rxPackets++; if (mode == M_ALERTS || mode == M_SYS) uiDirty = true; }
  if (!line.length()) return;
  if (line.equalsIgnoreCase("hello")) { if (bleConn && txChar) { txChar->setValue((const uint8_t *)"hello;", 6); txChar->notify(); } return; }
  int t = line.indexOf("setTime("), e = line.indexOf(')', t);
  if (t >= 0 && e > t) { applyEpoch((time_t)line.substring(t + 8, e).toDouble()); return; }
  if (line.startsWith("GB(")) { line = line.substring(3); int lastBrace = line.lastIndexOf('}'); if (lastBrace >= 0) line = line.substring(0, lastBrace + 1); }
  String type = jsonField(line, "t"), title = jsonField(line, "title"), body = jsonField(line, "body"), src = jsonField(line, "src");
  if (type == "weather" || line.indexOf("\"temp\"") >= 0) {
    float tk = jsonNum(line, "temp", 999); if (tk < 900) wxTempC = tk > 100 ? (int)lroundf(tk - 273.15f) : (int)lroundf(tk);
    wxHum = (int)jsonNum(line, "hum", wxHum); wxRain = constrain((int)lroundf(jsonNum(line, "rain", wxRain)), -1, 100);
    String txt = jsonField(line, "txt"); if (!txt.length()) txt = jsonField(line, "cond"); if (txt.length()) wxCond = txt;
    String loc = jsonField(line, "loc"); wxLoc = isJunkWxLoc(loc) ? "" : loc; wxAt = millis(); uiDirty = true; return;
  }
  if (type == "musicinfo") { musTrack = jsonField(line, "track"); musArtist = jsonField(line, "artist"); uiDirty = true; return; }
  if (type == "musicstate") { musPlaying = jsonField(line, "state") == "play"; uiDirty = true; return; }
  if (type == "nav") {
    navInstr = jsonField(line, "instr");
    if (!navInstr.length()) navInstr = jsonField(line, "instruction");
    if (!navInstr.length()) navInstr = jsonField(line, "text");
    if (!navInstr.length()) navInstr = body;
    navDist = jsonField(line, "distance");
    if (!navDist.length()) navDist = jsonField(line, "dist");
    navEta = jsonField(line, "eta");
    if (!navInstr.length()) navInstr = "TURN UPDATE";
    mode = M_NAV; cachedMode = (Mode)-1; wakeTouch(millis()); pulseVibro(70); uiDirty = true; return;
  }
  if (type == "call") { String cmd = jsonField(line, "cmd"); callName = jsonField(line, "name"); if (!callName.length()) callName = jsonField(line, "number"); if (cmd == "incoming") { mode = M_CALL; cachedMode = (Mode)-1; wakeTouch(millis()); pulseVibro(90); } else if (cmd == "end" || cmd == "reject") if (mode == M_CALL) { mode = M_WATCH; cachedMode = (Mode)-1; } uiDirty = true; return; }
  if (!title.length()) title = src; else if (src.length()) body = src + ": " + body;
  if (title.length() || body.length()) {
    alertId = (long)jsonNum(line, "id", 0);
    alertReply = line.indexOf("\"reply\":true") >= 0;
    pushAlert(title, body);
    if (looksLikeNavAlert(src, title, body)) { navInstr = body.length() ? body : title; navDist = title; navEta = ""; mode = M_NAV; }
    else mode = M_ALERTS;
    cachedMode = (Mode)-1; wakeTouch(millis()); uiDirty = true;
  }
}
class SrvCb : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &) override { bleConn = true; bleJustConnected = true; bleBlueUntil = millis() + 60000UL; uiDirty = true; }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override { bleConn = false; bleBlueUntil = millis() + 60000UL; uiDirty = true; }
};
class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue(); rxBytes += v.size(); rxChunks++; bleBlueUntil = millis() + 60000UL;
    String chunk((const char *)v.data(), v.size());
    for (char ch : chunk) { if (ch == ';' || ch == '\n' || ch == '\r') { if (rxBuf.length()) { handleBle(rxBuf); rxBuf = ""; } } else if ((rxBuf += ch).length() > 512) rxBuf = ""; }
    if (rxBuf.startsWith("{") && rxBuf.endsWith("}")) { handleBle(rxBuf); rxBuf = ""; }
  }
};
static void setupBle() {
  NimBLEDevice::init(DEVICE_NAME); NimBLEDevice::setMTU(247); NimBLEServer *srv = NimBLEDevice::createServer(); srv->setCallbacks(new SrvCb());
  NimBLEService *svc = srv->createService(SVC_UUID); txChar = svc->createCharacteristic(TX_UUID, NIMBLE_PROPERTY::NOTIFY);
  svc->createCharacteristic(RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR)->setCallbacks(new RxCb());
  NimBLEAdvertisementData adv; adv.setName(DEVICE_NAME); adv.addServiceUUID(NimBLEUUID(SVC_UUID));
  NimBLEDevice::getAdvertising()->setAdvertisementData(adv); NimBLEDevice::getAdvertising()->start(); bleInit = true;
}
static void startRinging(uint32_t now, const char *label) { ringing = true; ringingDrawn = false; ringingLabel = label; ringEndAt = now + 15000; nextRingAt = now; wakeTouch(now); vibroWrite(true); vibroOffAt = now + 400; uiDirty = true; }
static void stopRinging() { ringing = false; vibroWrite(false); vibroOffAt = 0; uiDirty = true; }
static void updateClocks(uint32_t now) {
  if (timerRun) { uint32_t d = now - timerLast; if (d >= timerRemain) { timerRemain = 0; timerRun = false; pushAlert("TIMER", "Countdown complete"); startRinging(now, "TIMER DONE"); } else timerRemain -= d; }
  timerLast = now; if (swRun) swElapsed += now - swLast; swLast = now;
  if (pomoRun) { uint32_t d = now - pomoLast; if (d >= pomoRemain) { pomoBreak = !pomoBreak; pomoRemain = (pomoBreak ? 5 : 25) * 60000UL; pulseVibro(90); } else pomoRemain -= d; }
  pomoLast = now;
  if (timeSynced && alarmOn) { time_t s = time(nullptr); struct tm *t = localtime(&s); if (t->tm_year >= 120 && t->tm_hour == alarmH && t->tm_min == alarmM && alarmFiredDay != t->tm_yday) { alarmFiredDay = t->tm_yday; pushAlert("ALARM", "Wake buzz"); startRinging(now, "ALARM"); } }
  if (ringing) { if ((int32_t)(now - ringEndAt) >= 0) stopRinging(); else if ((int32_t)(now - nextRingAt) >= 0) { vibroWrite(true); vibroOffAt = now + 400; nextRingAt = now + 650; } }
}
static void ledUpdate(uint32_t now) {
  static uint32_t last = 0; static int lastState = -1;
  if (now - last < 100) return; last = now;
  bool charging = digitalRead(CHRG_IN) == LOW;
  if (screenSleeping) {
    if (charging) { bool on = (now % 2000) < 1200; int st = (on ? 100 : 200) | (ledBright << 4); if (st != lastState) { lastState = st; applyNotifyLeds(on, false, false, false); } }
    else if (lastState != -2) { lastState = -2; ledsDetachOff(); }
    return;
  }
  if (now < ledPreviewUntil) { applyNotifyLeds(true, true, true, true); return; }
  if (mode == M_LEDTEST || mode == M_FLASH || mode == M_SIMON || mode == M_BREATH) return;
  bool usb = digitalRead(USB_DETECT) == HIGH && battVolts() > 4.10f; int pct = battPct(battVolts());
  bool r = false, g = false, b = false, br = false; uint32_t ph = now % 2000;
  if (ringing || mode == M_CALL) { bool on = (now % 500) < 250; r = on; br = !on; }
  else if (now < ledNotifyUntil) { bool on = (now % 600) < 300; r = on; b = on; }
  else if (mode == M_RF_RUN) { g = b = (now % 800) < 400; br = true; }
  else if (charging) { r = ph < 1200; }
  else if (usb) { b = true; }
  else if (pct > 0 && pct <= 15 && (now % 120000) < 10000) { br = ph < 150 || (ph >= 300 && ph < 450); }
  else if (timerRun || pomoRun || metroRun) { r = g = b = (now % 1000) < 120; }
  else if (musPlaying) { b = ph < 1000; }
  int state = (r ? 1 : 0) | (g ? 2 : 0) | (b ? 4 : 0) | (br ? 8 : 0) | (ledBright << 4);
  if (state == lastState) return; lastState = state; applyNotifyLeds(r, g, b, br);
}
static int wrapText(int y, int maxLines, uint16_t col, String txt) {
  int lines = 0; while (txt.length() && lines < maxLines) { if ((int)txt.length() <= 20) { centre(y + lines * 11, 1, col, txt); lines++; break; } int cut = txt.lastIndexOf(' ', 20); if (cut < 8) cut = 20; centre(y + lines * 11, 1, col, txt.substring(0, cut)); txt = txt.substring(cut); txt.trim(); lines++; } return lines;
}
static void drawWifiFan(int x, int y, uint16_t col) {
  gfx->fillRect(x - 1, y + 3, 2, 2, col);
  gfx->drawLine(x - 3, y + 1, x, y - 1, col); gfx->drawLine(x, y - 1, x + 3, y + 1, col);
  gfx->drawLine(x - 5, y - 1, x - 2, y - 3, col); gfx->drawLine(x - 2, y - 3, x + 2, y - 3, col); gfx->drawLine(x + 2, y - 3, x + 5, y - 1, col);
}
static void statIcons(uint32_t now) {
  struct Ico { int kind; uint16_t col; }; Ico list[7]; int n = 0;
  if (bleGlowActive(now)) list[n++] = {0, BLUE_GLOW}; else if (bleInit) list[n++] = {0, MID};
  if (wifiGlowActive(now)) list[n++] = {1, BLUE_GLOW}; else if (wifiCount) list[n++] = {1, DIM};
  if (alarmOn) list[n++] = {2, AMBER}; if (timerRun) list[n++] = {3, CYAN}; if (vibOn) list[n++] = {4, AMBER};
  if (digitalRead(CHRG_IN) == LOW) list[n++] = {5, RING_COL}; if (musPlaying) list[n++] = {6, CYAN};

  // Lowered cleanly inside the upper arc (y=23) so they never overlap the r=56 ring
  gfx->fillRect(24, 17, 80, 12, BG);
  int x0 = 64 - ((n - 1) * 11) / 2;
  for (int i = 0; i < n; i++) {
    int x = x0 + i * 11, y = 23; uint16_t c = list[i].col;
    switch (list[i].kind) {
      case 0: gfx->drawLine(x, y - 4, x, y + 4, c); gfx->drawLine(x, y - 4, x + 2, y - 2, c); gfx->drawLine(x + 2, y - 2, x - 2, y + 2, c); gfx->drawLine(x, y + 4, x + 2, y + 2, c); break;
      case 1: drawWifiFan(x, y, c); break;
      case 2: gfx->fillCircle(x, y - 1, 2, c); gfx->fillRect(x - 3, y - 1, 7, 2, c); break;
      case 3: gfx->drawCircle(x, y, 4, c); gfx->drawLine(x, y, x, y - 2, c); gfx->drawLine(x, y, x + 2, y + 1, c); break;
      case 4: gfx->drawRect(x - 2, y - 3, 4, 6, c); gfx->drawFastVLine(x - 4, y - 1, 3, c); gfx->drawFastVLine(x + 4, y - 1, 3, c); break;
      case 5: gfx->fillTriangle(x + 1, y - 4, x - 2, y + 1, x, y + 1, c); gfx->fillTriangle(x, y, x + 2, y, x - 1, y + 4, c); break;
      case 6: gfx->fillCircle(x - 1, y + 2, 2, c); gfx->drawFastVLine(x + 1, y - 4, 6, c); break;
    }
  }
}
static void drawRing60(struct tm *t, uint32_t now) {
  int sec = (t && t->tm_year >= 70) ? t->tm_sec : (int)((now / 1000) % 60);
  const int cx = 64, cy = 64, r = 56;
  gfx->drawCircle(cx, cy, r, DIM);
  for (int i = 0; i <= sec; i++) {
    float a = (i * 6.0f - 90.0f) * 0.0174533f;
    int x = cx + (int)lroundf(cosf(a) * r), y = cy + (int)lroundf(sinf(a) * r);
    gfx->fillCircle(x, y, 1, RING_COL);
  }
}
static void lowerMeters(int pct, uint32_t now) {
  bool charging = digitalRead(CHRG_IN) == LOW;
  uint16_t batCol = charging ? RING_COL : pct <= 15 ? WARN : pct <= 30 ? AMBER : BRIGHT;
  uint32_t freeKb = ESP.getFreeHeap() / 1024;
  int ramPct = (int)constrain((freeKb * 100UL) / 180UL, 5, 100);
  (void)now;
  gfx->fillRect(28, 92, 72, 16, BG);
  gfx->drawRect(28, 93, 33, 12, MID);
  int bw = constrain((pct * 31) / 100, pct > 0 ? 1 : 0, 31);
  if (bw) gfx->fillRect(29, 94, bw, 10, DIM);
  gfx->setTextSize(1); gfx->setTextColor(batCol, BG); gfx->setCursor(31, 95); gfx->print(pct); gfx->print("%");

  gfx->drawRect(67, 93, 33, 12, MID);
  int rw = constrain((ramPct * 31) / 100, 1, 31);
  gfx->fillRect(68, 94, rw, 10, DIM);
  gfx->setTextColor(RING_COL, BG); gfx->setCursor(70, 95); gfx->print("R"); gfx->print(ramPct);
}
static void drawWatch(struct tm *t, float vbat, uint32_t now) {
  static int lastSec = -1, lastMin = -1, lastPct = -1, lastIconKey = -1; static uint32_t lastAnim = 0;
  bool full = uiDirty || cachedMode != M_WATCH; int pct = battPct(vbat);
  int sec = (t && t->tm_year >= 70) ? t->tm_sec : (int)((now / 1000) % 60);
  int iconKey = (bleGlowActive(now) ? 1 : 0) | (wifiGlowActive(now) ? 2 : 0) | (alarmOn ? 4 : 0) |
                (timerRun ? 8 : 0) | (vibOn ? 16 : 0) | (digitalRead(CHRG_IN) == LOW ? 32 : 0) | (musPlaying ? 64 : 0);
  if (full) {
    gfx->fillScreen(BG);
    modeEnterAt = now;
    lastSec = -1; lastMin = -1; lastPct = -1; lastIconKey = -1;
  }
  if (full || sec != lastSec) {
    drawRing60(t, now);
    lastSec = sec;
  }
  if (full || iconKey != lastIconKey) {
    statIcons(now);
    lastIconKey = iconKey;
  }
  if (full || (t && t->tm_min != lastMin)) {
    static const char *DAYS[] = {"SUN","MON","TUE","WED","THU","FRI","SAT"};
    static const char *MONTHS[] = {"JAN","FEB","MAR","APR","MAY","JUN","JUL","AUG","SEP","OCT","NOV","DEC"};
    int hr = (t && t->tm_year >= 70) ? t->tm_hour : 0, mn = (t && t->tm_year >= 70) ? t->tm_min : 0;
    char hb[4], mb[4]; snprintf(hb, sizeof(hb), "%02d", hr); snprintf(mb, sizeof(mb), "%02d", mn);
    gfx->fillRect(22, 33, 84, 24, BG);
    gfx->setTextWrap(false); gfx->setTextSize(3);
    gfx->setTextColor(BRIGHT, BG); gfx->setCursor(25, 35); gfx->print(hb);
    gfx->setTextColor(RING_COL, BG); gfx->setCursor(60, 35); gfx->print(":");
    gfx->setTextColor(BRIGHT, BG); gfx->setCursor(74, 35); gfx->print(mb);

    int wday = (t && t->tm_year >= 70) ? (t->tm_wday % 7) : 0;
    int mday = (t && t->tm_year >= 70) ? t->tm_mday : 1;
    int mon  = (t && t->tm_year >= 70) ? (t->tm_mon % 12) : 0;
    int yr   = (t && t->tm_year >= 70) ? (t->tm_year + 1900) : 2026;
    char d1[16], d2[16];
    snprintf(d1, sizeof(d1), "%s %02d", DAYS[wday], mday);
    snprintf(d2, sizeof(d2), "%s %04d", MONTHS[mon], yr);
    gfx->fillRect(30, 60, 68, 18, BG);
    centre(60, 1, AMBER, d1);
    centre(70, 1, MID, d2);
    if (t) lastMin = t->tm_min;
  }
  if (full || now - lastAnim >= 220) { animPhase += 0.35f; rainHud(79, vbat); lastAnim = now; }
  if (full || pct != lastPct || iconKey != lastIconKey) { lowerMeters(pct, now); lastPct = pct; }
  cachedMode = M_WATCH; cachedVolts = vbat; uiDirty = false;
}
static void drawRadar() {
  const int cx = 64, cy = 66, R = 36; gfx->drawCircle(cx, cy, 12, DIM); gfx->drawCircle(cx, cy, 24, DIM); gfx->drawCircle(cx, cy, R, MID);
  for (size_t i = 0; i < scans.size(); i++) {
    float norm = constrain((scans[i].rssi + 100) / 65.0f, 0.15f, 1.0f);
    float r = (1.0f - norm) * (R - 4), ang = i * 0.5236f + 0.25f;
    gfx->fillCircle(cx + cosf(ang) * r, cy + sinf(ang) * r, 2, scans[i].rssi > -60 ? RING_COL : BRIGHT);
  }
  gfx->drawLine(cx, cy, cx + cosf(radarAngle) * R, cy + sinf(radarAngle) * R, BRIGHT);
  radarAngle = fmodf(radarAngle + 0.35f, 6.28318f);
  char cb[20]; snprintf(cb, sizeof(cb), "DEV:%d", (int)scans.size());
  gfx->setTextSize(1); gfx->setTextColor(bleGlowActive(millis()) ? BLUE_GLOW : AMBER, BG); gfx->setCursor(8, 112); gfx->print(cb);
}

static void render(uint32_t now) {
  if (screenSleeping) return;
  time_t s = time(nullptr); struct tm *t = localtime(&s); float vbat = battVolts();
  if (ringing) { if (!ringingDrawn) { frame(ringingLabel.c_str()); centre(48, 2, WARN, "BUZZ!"); centre(80, 1, BRIGHT, "CLK/BACK: STOP"); ringingDrawn = true; cachedMode = (Mode)-1; } return; }
  if (mode == M_CHARGE) {
    char vb[24], pb[24]; frame("CHARGING");
    gfx->fillTriangle(66, 26, 54, 46, 63, 46, AMBER); gfx->fillTriangle(61, 44, 74, 44, 62, 64, AMBER);
    snprintf(vb, sizeof(vb), "%.2fV", vbat); centre(70, 2, BRIGHT, vb);
    snprintf(pb, sizeof(pb), "%d%%  SLEEP IN %lus", battPct(vbat), (unsigned long)((chargeScreenUntil > now ? (chargeScreenUntil - now + 999) / 1000 : 0)));
    centre(98, 1, MID, pb); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_WATCH) { drawWatch(t, vbat, now); return; }
  if (mode == M_MENU)  { drawList("MENU", MENU, countOf(MENU), menuCur, 22, 11, "> ", " <"); drawScrollbar(countOf(MENU), 9, 0); return; }
  if (mode == M_CLOCKS){ drawList("CLOCKS", CLOCKS, countOf(CLOCKS), clockCur, 36, 22, "> ", " <"); return; }
  if (mode == M_REPLY) { drawList(alertReply ? "REPLY" : "DISMISS ONLY", REPLIES, countOf(REPLIES), replyCur, 30, 15, "> ", " <"); return; }

  if (mode == M_THEMES) {
    const int total = 9, vis = 7, start = constrain(themeCur - 3, 0, total - vis);
    bool entering = cachedMode != mode;
    if (entering) { frame("THEMES (9)"); cachedCursor = -1; }
    if (entering || themeCur != cachedCursor) {
      gfx->fillRect(5, 21, 118, 100, BG);
      for (int r = 0; r < vis; r++) {
        int idx = start + r;
        int y = 25 + r * 13;
        menuRow(y, 11, idx == themeIdx ? RING_COL : (idx == themeCur ? AMBER : BRIGHT), String(THEMES[idx].name), idx == themeCur);
        gfx->fillRect(104, y + 1, 6, 7, THEMES[idx].bright);
        gfx->fillRect(111, y + 1, 6, 7, THEMES[idx].ring);
      }
      drawScrollbar(total, vis, start);
      cachedCursor = themeCur; cachedMode = mode;
    }
    uiDirty = false; return;
  }

  if (mode == M_APP_CAT) {
    drawList("APPS", APP_CATS, 4, appCatCur, 28, 20, "> ", " <");
    gfx->fillRect(8, 108, 112, 14, BG);
    centre(111, 1, MID, APP_CAT_DESC[appCatCur]);
    return;
  }
  if (mode == M_RF_CAT) {
    drawList("RF TOOLS", RF_CATS, 4, rfCatCur, 28, 20, "> ", " <");
    gfx->fillRect(8, 108, 112, 14, BG);
    centre(111, 1, MID, RF_CAT_DESC[rfCatCur]);
    return;
  }

  if (mode == M_CAMERA) {
    frame("CAMERA"); bool flashing = now < camFlashUntil;
    gfx->drawRoundRect(34, 34, 60, 44, 6, flashing ? WHITE : BRIGHT); gfx->fillCircle(64, 56, flashing ? 16 : 12, flashing ? WHITE : BG);
    gfx->drawCircle(64, 56, 12, AMBER); gfx->fillCircle(64, 56, 5, BRIGHT);
    centre(92, 1, bleConn ? AMBER : WARN, bleConn ? "CLK: SHUTTER" : "BLE NOT LINKED"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_TIMER || mode == M_STOPWATCH) {
    uint32_t ms = mode == M_TIMER ? timerRemain : swElapsed; char big[16], sub[28];
    snprintf(big, sizeof(big), "%02lu:%02lu.%lu", (unsigned long)(ms / 60000), (unsigned long)((ms / 1000) % 60), (unsigned long)((ms % 1000) / 100));
    if (mode == M_TIMER) snprintf(sub, sizeof(sub), "SET:%dM %s", timerSetMin, timerRun ? "RUN" : "PAUSE");
    else snprintf(sub, sizeof(sub), "LAP %02lu:%02lu.%lu", (unsigned long)(swLap / 60000), (unsigned long)((swLap / 1000) % 60), (unsigned long)((swLap % 1000) / 100));
    frame(mode == M_TIMER ? "TIMER" : "STOPWATCH"); centre(42, 2, BRIGHT, big); centre(74, 1, AMBER, sub);
    centre(98, 1, MID, mode == M_TIMER ? "L/R:MIN CLK:GO" : "CLK:LAP/GO"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_ALARM) { char b[16]; snprintf(b, sizeof(b), "%02d:%02d", alarmH, alarmM); frame("ALARM"); centre(38, 3, BRIGHT, b); centre(76, 1, alarmOn ? AMBER : MID, alarmOn ? "STATE: ON" : "STATE: OFF"); centre(98, 1, MID, "L/R:15M CLK:ON/OFF"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_PHONE) { frame("MUSIC"); centre(34, 1, bleConn ? BRIGHT : WARN, bleConn ? "LINKED" : "NO LINK"); centre(56, 1, musPlaying ? AMBER : MID, (musTrack.length() ? musTrack : String("NO MUSIC")).substring(0, 20)); centre(70, 1, BRIGHT, musArtist.substring(0, 20)); centre(92, 1, AMBER, musPlaying ? "PLAYING" : "PAUSED"); centre(108, 1, MID, "CLK:PLAY L/R:TRK"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_ALERTS) { frame("ALERTS"); int used = wrapText(26, 2, AMBER, alerts[0].title); wrapText(26 + used * 11 + 6, 6, BRIGHT, alerts[0].body); centre(112, 1, MID, "CLK:REPLY BACK:EX"); cachedMode = mode; uiDirty = false; return; }

  if (mode == M_APPS) {
    int total = APP_CAT_COUNTS[appCatCur];
    appCatIdx = constrain(appCatIdx, 0, total - 1);
    appCur = APP_CAT_ITEMS[appCatCur][appCatIdx];
    bool wasDesc = appDescActive;
    if (cachedMode != M_APPS) { appHoverSince = now; appHoverCur = appCur; appDescActive = false; cachedCursor = -1; }
    else if (appCur != appHoverCur) { appHoverCur = appCur; appHoverSince = now; if (appDescActive) appDescActive = false; }
    if (now - appHoverSince < 2000) {
      static int lastStart = -1; int vis = 9, start = constrain(appCatIdx - 4, 0, max(0, total - vis));
      auto drawRow = [&](int i) { int id = APP_CAT_ITEMS[appCatCur][i]; menuRow(23 + (i - start) * 11, 10, i == appCatIdx ? AMBER : BRIGHT, String(APPS[id]), i == appCatIdx); };
      if (cachedMode != mode) { frame(APP_CATS[appCatCur]); lastStart = -1; cachedCursor = -1; wasDesc = false; }
      if (wasDesc) { gfx->fillRect(5, 21, 118, 100, BG); lastStart = -1; cachedCursor = -1; }
      if (start != lastStart) { gfx->fillRect(5, 21, 118, 100, BG); for (int i = 0; i < vis && start + i < total; i++) drawRow(start + i); lastStart = start; cachedCursor = appCatIdx; }
      else if (appCatIdx != cachedCursor) { if (cachedCursor >= start && cachedCursor < start + vis) drawRow(cachedCursor); drawRow(appCatIdx); cachedCursor = appCatIdx; }
      drawScrollbar(total, vis, start); cachedMode = mode; uiDirty = false; return;
    }
    appDescActive = true; frame(APPS[appCur]); wrapText(30, 6, BRIGHT, APP_DESC[appCur]); centre(112, 1, MID, "L/R:MOVE CLK:OPEN"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_OPTIONS) {
    String lines[14] = {
      "WIFI SETUP", String("SAVED WIFI: ") + wifiCount, String("AUTO NTP: ") + (autoNtp ? "ON" : "OFF"),
      String("THEME: ") + THEMES[themeIdx].name,
      String("VIB: ") + (vibOn ? "ON" : "OFF"), String("VIB STR: ") + VIB_STR_L[vibStr],
      String("BACKLIGHT: ") + BRIGHT_L[brightIdx], String("LED BRI: ") + LED_BRIGHT_L[ledBright],
      String("SLEEP: ") + AUTO_OFF_L[autoOffIdx], String("APP SLEEP: ") + APP_SLEEP_L[appSleepIdx],
      "OTA UPDATE", "HARD RESET", "REBOOT WATCH", "SLEEP NOW"
    };
    uint32_t key = (autoNtp ? 1U : 0U) | (vibOn ? 2U : 0U) | ((uint32_t)autoOffIdx << 4) | ((uint32_t)appSleepIdx << 6) | ((uint32_t)themeIdx << 12) | ((uint32_t)vibStr << 20) | ((uint32_t)brightIdx << 24) | ((uint32_t)ledBright << 28);
    static int lastStart = -1; const int total = 14, vis = 7; int start = constrain(optCur - 3, 0, total - vis);
    bool entering = cachedMode != mode;
    if (entering) { frame("OPTIONS"); lastStart = -1; cachedCursor = -1; }
    if (entering || key != cachedStateKey || start != lastStart) {
      gfx->fillRect(5, 21, 118, 100, BG);
      for (int r = 0; r < vis; r++) { int idx = start + r; menuRow(25 + r * 13, 11, idx == 13 ? WARN : idx == optCur ? AMBER : BRIGHT, lines[idx], idx == optCur); }
      drawScrollbar(total, vis, start); lastStart = start; cachedCursor = optCur; cachedStateKey = key;
    } else if (optCur != cachedCursor) {
      if (cachedCursor >= start && cachedCursor < start + vis) menuRow(25 + (cachedCursor - start) * 13, 11, cachedCursor == 13 ? WARN : BRIGHT, lines[cachedCursor], false);
      menuRow(25 + (optCur - start) * 13, 11, optCur == 13 ? WARN : AMBER, lines[optCur], true); cachedCursor = optCur;
    }
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_WIFI_PASS) {
    static String lastTail; static int lastCur = -1;
    if (cachedMode != mode) { frame("PASS ENTRY"); centre(24, 1, MID, selectedSsid.substring(0, 16)); gfx->drawRect(8, 38, 112, 16, MID); centre(109, 1, MID, "CLK:ADD  BACK:EX"); lastTail = "\x01"; lastCur = -1; }
    String tail = enteredPass.length() > 16 ? enteredPass.substring(enteredPass.length() - 16) : enteredPass;
    if (tail != lastTail) { gfx->fillRect(9, 39, 110, 14, BG); centre(42, 1, BRIGHT, tail.length() ? tail : "<EMPTY>"); lastTail = tail; }
    if (passCur != lastCur) {
      String tok = passCur == PASS_DEL ? "[DEL]" : passCur == PASS_OK ? "[OK / SAVE]" : PASS_CHARS[passCur] == ' ' ? "[SPACE]" : String("[ ") + PASS_CHARS[passCur] + " ]";
      gfx->fillRect(8, 62, 112, 22, BG); centre(66, 2, AMBER, tok);
      char pos[24]; snprintf(pos, sizeof(pos), "LEN:%d  %d/%d", (int)enteredPass.length(), passCur + 1, PASS_TOTAL);
      gfx->fillRect(8, 92, 112, 12, BG); centre(93, 1, BRIGHT, pos); lastCur = passCur;
    }
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_RF_MENU) {
    int total = RF_CAT_COUNTS[rfCatCur];
    rfCatIdx = constrain(rfCatIdx, 0, total - 1);
    rfCur = RF_CAT_ITEMS[rfCatCur][rfCatIdx];
    bool wasDesc = rfDescActive;
    if (cachedMode != M_RF_MENU) { rfHoverSince = now; rfHoverCur = rfCur; rfDescScroll = -1; rfDescActive = false; cachedCursor = -1; }
    else if (rfCur != rfHoverCur) { rfHoverCur = rfCur; rfHoverSince = now; rfDescScroll = -1; if (rfDescActive) rfDescActive = false; }
    if (now - rfHoverSince < 2000) {
      static int lastStart = -1; int vis = 9, start = constrain(rfCatIdx - 4, 0, max(0, total - vis));
      auto drawRow = [&](int i) { int id = RF_CAT_ITEMS[rfCatCur][i]; menuRow(23 + (i - start) * 11, 10, i == rfCatIdx ? AMBER : BRIGHT, String(RF[id]), i == rfCatIdx); };
      if (cachedMode != mode) { frame(RF_CATS[rfCatCur]); lastStart = -1; cachedCursor = -1; wasDesc = false; }
      if (wasDesc) { gfx->fillRect(5, 21, 118, 100, BG); lastStart = -1; cachedCursor = -1; }
      if (start != lastStart) { gfx->fillRect(5, 21, 118, 100, BG); for (int i = 0; i < vis && start + i < total; i++) drawRow(start + i); lastStart = start; cachedCursor = rfCatIdx; }
      else if (rfCatIdx != cachedCursor) { if (cachedCursor >= start && cachedCursor < start + vis) drawRow(cachedCursor); drawRow(rfCatIdx); cachedCursor = rfCatIdx; }
      drawScrollbar(total, vis, start); cachedMode = mode; uiDirty = false; return;
    }
    rfDescActive = true; frame(RF[rfCur]); wrapText(30, 6, BRIGHT, RF_DESC[rfCur % countOf(RF_DESC)]); centre(112, 1, MID, "L/R:MOVE CLK:RUN"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_RF_RUN && rfCur == 2) {
    if (uiDirty || cachedMode != mode) { frame("RSSI RADAR"); cachedMode = mode; uiDirty = false; }
    if (now - lastRadar >= 90) { gfx->fillRect(8, 24, 112, 98, BG); drawRadar(); lastRadar = now; }
    return;
  }
  if (mode == M_CALC) {
    frame("CALC"); centre(24, 1, BRIGHT, calcExpr.length() ? calcExpr.substring(max(0, (int)calcExpr.length() - 18)) : "0"); centre(36, 1, AMBER, calcResult.length() ? String("= ") + calcResult : " ");
    for (int i = 0; i < 19; i++) { int cx = 8 + (i % 4) * 29, cy = 50 + (i / 4) * 14, cw = (i == 18) ? 56 : 27; bool sel = i == calcCur; gfx->fillRect(cx, cy, cw, 12, sel ? DIM : BG); gfx->drawRect(cx, cy, cw, 12, sel ? AMBER : MID); gfx->setTextSize(1); gfx->setTextColor(sel ? AMBER : BRIGHT, sel ? DIM : BG); gfx->setCursor(cx + cw / 2 - 3, cy + 2); gfx->print(CALC_KEYS[i]); }
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_QR) {
    frame("QR WIFI");
    if (savedSsid.length()) {
      String payload = "WIFI:T:WPA;S:" + savedSsid + ";P:" + savedPass + ";;"; esp_qrcode_config_t cfg = ESP_QRCODE_CONFIG_DEFAULT();
      cfg.display_func = [](esp_qrcode_handle_t qr) {
        int size = esp_qrcode_get_size(qr), scale = max(1, 92 / size), off = (128 - size * scale) / 2;
        gfx->fillRect(off - 4, 24, size * scale + 8, size * scale + 8, WHITE);
        for (int y = 0; y < size; y++) for (int x = 0; x < size; x++) if (esp_qrcode_get_module(qr, x, y)) gfx->fillRect(off + x * scale, 28 + y * scale, scale, scale, BG);
      };
      cfg.max_qrcode_version = 10; cfg.qrcode_ecc_level = ESP_QRCODE_ECC_MED; esp_qrcode_generate(&cfg, payload.c_str()); centre(116, 1, MID, savedSsid.substring(0, 18));
    } else centre(56, 1, MID, "NO WIFI SAVED");
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_FLASH) { gfx->fillScreen(WHITE); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_SUBNET || mode == M_HEX || mode == M_POMO || mode == M_AGENDA || mode == M_BATGRAPH || mode == M_TOTP || mode == M_PASSGEN || mode == M_DICE || mode == M_METRO || mode == M_MORSE || mode == M_MOON || mode == M_NAV || mode == M_LEDTEST || mode == M_UNIT || mode == M_RESIST || mode == M_SIMON || mode == M_BREATH) {
    char b[40]; frame(APPS[appCur]);
    if (mode == M_SUBNET) { snprintf(b, sizeof(b), "%d.%d.%d.%d/%d", subnetOct[0], subnetOct[1], subnetOct[2], subnetOct[3], subnetCidr); centre(28, 1, AMBER, b); centre(42, 1, MID, subnetStep < 4 ? String("EDIT OCTET ") + (subnetStep + 1) : "EDIT CIDR"); uint32_t ip = ((uint32_t)subnetOct[0] << 24) | ((uint32_t)subnetOct[1] << 16) | ((uint32_t)subnetOct[2] << 8) | subnetOct[3]; uint32_t mask = subnetCidr ? (0xFFFFFFFFUL << (32 - subnetCidr)) : 0; uint32_t net = ip & mask, bc = net | ~mask; snprintf(b, sizeof(b), "NET %lu.%lu.%lu.%lu", net >> 24 & 255, net >> 16 & 255, net >> 8 & 255, net & 255); centre(58, 1, BRIGHT, b); snprintf(b, sizeof(b), "BC  %lu.%lu.%lu.%lu", bc >> 24 & 255, bc >> 16 & 255, bc >> 8 & 255, bc & 255); centre(72, 1, BRIGHT, b); centre(108, 1, MID, "L/R:ADJ CLK:NEXT"); }
    else if (mode == M_HEX) { snprintf(b, sizeof(b), "DEC %ld", hexVal); centre(34, 1, BRIGHT, b); snprintf(b, sizeof(b), "HEX %lX", hexVal); centre(52, 1, AMBER, b); String bin; for (int i = 15; i >= 0; i--) bin += (hexVal >> i & 1) ? '1' : '0'; centre(70, 1, MID, bin); centre(100, 1, MID, "L/R:+/- HOLD:FAST"); }
    else if (mode == M_POMO) { snprintf(b, sizeof(b), "%02lu:%02lu", (unsigned long)(pomoRemain / 60000), (unsigned long)((pomoRemain / 1000) % 60)); centre(40, 3, pomoBreak ? AMBER : BRIGHT, b); centre(76, 1, MID, pomoBreak ? "BREAK" : "FOCUS"); centre(96, 1, MID, pomoRun ? "CLK:PAUSE" : "CLK:START"); }
    else if (mode == M_AGENDA) { centre(46, 1, agendaTitle.length() ? AMBER : MID, agendaTitle.length() ? agendaTitle.substring(0, 20) : String("NO EVENTS YET")); centre(66, 1, MID, agendaWhen.length() ? agendaWhen : String("BLE CAL SYNC")); }
    else if (mode == M_BATGRAPH) { gfx->drawRect(14, 30, 100, 70, MID); for (int i = 1; i < batHistN; i++) gfx->drawLine(14 + (i - 1) * 100 / 47, 100 - batHist[i - 1] * 70 / 100, 14 + i * 100 / 47, 100 - batHist[i] * 70 / 100, BRIGHT); snprintf(b, sizeof(b), "NOW %d%% PTS %d", battPct(vbat), batHistN); centre(110, 1, MID, b); }
    else if (mode == M_TOTP) { centre(38, 3, BRIGHT, totpCode()); int rem = 30 - (int)(time(nullptr) % 30); gfx->fillRect(14, 76, rem * 100 / 30, 8, AMBER); }
    else if (mode == M_PASSGEN) { if (!genPass.length()) centre(54, 1, MID, "CLK: GENERATE"); else { centre(44, 1, AMBER, genPass.substring(0, 16)); centre(60, 1, AMBER, genPass.substring(16)); centre(92, 1, MID, "CLK: NEW PASS"); } }
    else if (mode == M_DICE) { snprintf(b, sizeof(b), "%d", diceVal); centre(34, 4, BRIGHT, b); centre(82, 1, AMBER, coinVal ? "COIN: HEADS" : "COIN: TAILS"); centre(104, 1, MID, "CLK: ROLL + FLIP"); }
    else if (mode == M_METRO) { snprintf(b, sizeof(b), "%d", metroBpm); centre(36, 3, BRIGHT, b); centre(74, 1, MID, "BPM"); centre(96, 1, MID, metroRun ? "CLK: STOP" : "CLK: START"); }
    else if (mode == M_MORSE) { static const char *MORSE[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--","-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."}; if (morseQuiz) { centre(34, 2, AMBER, "?"); centre(62, 2, BRIGHT, String((char)('A' + morseGuess))); centre(100, 1, MID, "L/R:GUESS CLK:CHECK"); } else { centre(30, 3, BRIGHT, String((char)('A' + morseLetter))); centre(68, 2, AMBER, MORSE[morseLetter]); centre(100, 1, MID, "L/R:LTR CLK:BUZZ"); } }
    else if (mode == M_MOON) { double age = fmod((time(nullptr) - 947182440) / 86400.0, 29.53058867); if (age < 0) age += 29.53058867; int illum = (int)((1 - cos(2 * PI * age / 29.53058867)) / 2 * 100); const char *phase = age < 1.8 ? "NEW" : age < 5.5 ? "WAX CRES" : age < 9.2 ? "FIRST QTR" : age < 12.9 ? "WAX GIB" : age < 16.6 ? "FULL" : age < 20.3 ? "WAN GIB" : age < 24 ? "LAST QTR" : "WAN CRES"; centre(28, 1, AMBER, phase); snprintf(b, sizeof(b), "ILLUM %d%% AGE %.1fD", illum, age); centre(46, 1, BRIGHT, b); time_t tt = time(nullptr); struct tm *lt = localtime(&tt); int doy = lt->tm_yday + 1; double decl = -23.44 * cos(2 * PI * (doy + 10) / 365.0) * PI / 180; double lat = 53.70 * PI / 180; double cosH = constrain(-tan(lat) * tan(decl), -1.0, 1.0); double H = acos(cosH) * 180 / PI / 15.0; double noon = 12.0 + 2.30 / 15.0 + (lt->tm_isdst ? 1 : 0); double rise = noon - H, set = noon + H; snprintf(b, sizeof(b), "RISE %02d:%02d", (int)rise, (int)((rise - (int)rise) * 60)); centre(70, 1, BRIGHT, b); snprintf(b, sizeof(b), "SET  %02d:%02d", (int)set, (int)((set - (int)set) * 60)); centre(88, 1, MID, b); }
    else if (mode == M_NAV) { centre(30, 1, AMBER, navDist.length() ? navDist.substring(0, 20) : (bleConn ? String("NAV ACTIVE") : String("NO NAV"))); wrapText(46, 4, BRIGHT, navInstr.length() ? navInstr : String("WAIT PHONE NAV")); if (navEta.length()) centre(104, 1, MID, navEta.substring(0, 20)); }
    else if (mode == M_LEDTEST) {
      int step = (now / 900) % 6;
      setLeds(step == 0 ? 1 : 0, false); setRgb(step == 1, step == 2, step == 3); probeTopLedsDigital(step, true);
      static const char *LBL[] = {"IO6 METER","IO1 RGB_R","IO4 RGB_G","ALL PWM","IO45 PROBE","IO33 PROBE"};
      centre(48, 2, AMBER, LBL[step]); centre(78, 1, BRIGHT, String("BRI: ") + LED_BRIGHT_L[ledBright]); centre(98, 1, MID, "CLK:BRI BACK:EXIT");
    }
    else if (mode == M_UNIT) { static const struct { const char *from, *to; float f, add; } U[] = {{"KM","MI",0.6214f,0},{"MI","KM",1.6093f,0},{"M","FT",3.2808f,0},{"CM","IN",0.3937f,0},{"KG","LB",2.2046f,0},{"LB","KG",0.4536f,0},{"G","OZ",0.03527f,0},{"C","F",1.8f,32},{"F","C",0.5556f,-17.7778f},{"L","GAL",0.21997f,0},{"MPH","KMH",1.6093f,0},{"MB","GB",0.0009766f,0}}; snprintf(b, sizeof(b), "%d %s", unitVal, U[unitIdx].from); centre(36, 2, BRIGHT, b); float out = U[unitIdx].from[0] == 'F' ? (unitVal - 32) * 0.5556f : unitVal * U[unitIdx].f + U[unitIdx].add; snprintf(b, sizeof(b), "= %.3g %s", out, U[unitIdx].to); centre(66, 2, AMBER, b); centre(102, 1, MID, "L/R:VAL CLK:UNIT"); }
    else if (mode == M_RESIST) { static const char *COLS[] = {"BLACK","BROWN","RED","ORANGE","YELLOW","GREEN","BLUE","VIOLET","GREY","WHITE"}; static const uint16_t RGB565[] = {0x0000,0xA145,0xF800,0xFD20,0xFFE0,0x07E0,0x001F,0x801F,0x8410,0xFFFF}; gfx->drawRect(14, 44, 100, 26, MID); gfx->drawLine(2, 57, 14, 57, MID); gfx->drawLine(114, 57, 126, 57, MID); for (int i = 0; i < 4; i++) { int x = 26 + i * 20, ci = i < 3 ? resistBand[i] : 1; gfx->fillRect(x, 45, 10, 24, RGB565[ci]); if (i == resistSel) gfx->drawRect(x - 2, 42, 14, 30, AMBER); } double ohms = (resistBand[0] * 10 + resistBand[1]) * pow(10.0, resistBand[2]); if (ohms >= 1000000) snprintf(b, sizeof(b), "%.3g Mohm", ohms / 1000000); else if (ohms >= 1000) snprintf(b, sizeof(b), "%.3g kohm", ohms / 1000); else snprintf(b, sizeof(b), "%.3g ohm", ohms); centre(80, 2, AMBER, b); centre(102, 1, MID, String("B") + (resistSel + 1) + ": " + COLS[resistBand[resistSel < 3 ? resistSel : 0]]); }
    else if (mode == M_SIMON) { if (simonPhase == 1 && now >= simonNextAt) { if (simonShow < simonLen) { simonLit = simonSeq[simonShow]; setRgb(simonLit == 0, simonLit == 1, simonLit == 2); simonShow++; simonNextAt = now + 450; } else if (simonLit >= 0) { simonLit = -1; allLedsOff(); simonNextAt = now + 250; } else { simonPhase = 2; simonPos = 0; } } static const uint16_t SCOL[] = {WARN, BRIGHT, CYAN}; for (int i = 0; i < 3; i++) { int x = 14 + i * 36; if (simonLit == i) gfx->fillCircle(x + 14, 52, 14, SCOL[i]); else gfx->drawCircle(x + 14, 52, 14, SCOL[i]); } if (simonPhase == 0) centre(88, 1, AMBER, "CLICK TO START"); else if (simonPhase == 1) { snprintf(b, sizeof(b), "WATCH LVL %d", simonLen); centre(88, 1, AMBER, b); } else if (simonPhase == 2) { snprintf(b, sizeof(b), "TURN %d/%d", simonPos, simonLen); centre(88, 1, BRIGHT, b); } else { snprintf(b, sizeof(b), "OVER: %d", simonLen - 1); centre(88, 1, WARN, b); } centre(108, 1, MID, "L / CLK / R"); }
    else if (mode == M_BREATH) { if (!breathStart) breathStart = now; uint32_t bt = (now - breathStart) % 16000; int ph = bt / 4000; int sec = 4 - (bt % 4000) / 1000; static const char *PH[] = {"INHALE","HOLD","EXHALE","HOLD"}; setRgb(ph == 2, ph == 0, ph == 1 || ph == 2); int r = ph == 0 ? 8 + (bt % 4000) * 20 / 4000 : ph == 2 ? 28 - (bt % 4000) * 20 / 4000 : ph == 1 ? 28 : 8; gfx->drawCircle(64, 52, r, BRIGHT); gfx->drawCircle(64, 52, r > 2 ? r - 2 : r, MID); centre(88, 2, AMBER, PH[ph]); snprintf(b, sizeof(b), "%d", sec); centre(108, 2, BRIGHT, b); }
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_SYS) {
    char b[36], calLine[32], chgLine[24]; frame("SYS INFO");
    batDiag.charging = (digitalRead(CHRG_IN) == LOW);
    formatDiagLine(batDiag, calLine, sizeof(calLine)); formatChargeTime(chgLine, sizeof(chgLine));
    snprintf(b, sizeof(b), "BAT:%d%% %.2fV %lumV", battPct(vbat), vbat, (unsigned long)battRawMv()); centre(25, 1, AMBER, b);
    centre(41, 1, MID, calLine); centre(57, 1, BRIGHT, "FW: DIONOS v" FW_VERSION); centre(73, 1, AMBER, chgLine);
    snprintf(b, sizeof(b), "HEAP: %lu KB", (unsigned long)(ESP.getFreeHeap() / 1024)); centre(89, 1, BRIGHT, b);
    centre(105, 1, BRIGHT, String("RX:  ") + rxPackets + (bleConn ? " BLE" : " ---"));
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_TIME) { frame("TIME SYNC"); centre(36, 1, BRIGHT, "WIFI:" + (savedSsid.length() ? savedSsid.substring(0, 14) : String("<NONE>"))); centre(56, 1, AMBER, rfStatus); centre(82, 1, MID, "CLK:SYNC  L:-1H R:+1H"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_WIFI_PICK) { frame("SELECT WIFI"); for (int i = 0; i < min(5, (int)scans.size()); i++) menuRow(28 + i * 15, 13, i == wifiCur ? AMBER : BRIGHT, scans[i].label + " " + scans[i].rssi, i == wifiCur); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_WIFI_SAVED) { frame("SAVED WIFI"); for (int i = 0; i < wifiCount; i++) menuRow(28 + i * 12, 10, i == wifiSavedCur ? WARN : BRIGHT, wifiSsids[i], i == wifiSavedCur); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_RF_RUN) {
    frame(RF[rfCur]);
    if (rfDetailActive && rfCur == 0 && !scans.empty()) {
      const Scan &ap = scans[rfListCur];
      centre(26, 1, AMBER, ap.full.substring(0, 20)); centre(42, 1, BRIGHT, String("CH:") + ap.channel + "  RSSI:" + ap.rssi);
      centre(58, 1, MID, ap.bssid.substring(0, 18)); centre(74, 1, AMBER, ap.enc ? "ENC: LOCKED" : "ENC: OPEN");
      centre(108, 1, MID, "BACK: LIST"); cachedMode = mode; uiDirty = false; return;
    }
    centre(25, 1, AMBER, rfStatus);
    if (rfCur == 3 || rfCur == 20) {
      int mx = 1; for (int ch = 1; ch <= 13; ch++) mx = max(mx, chanCount[ch]);
      for (int ch = 1; ch <= 13; ch++) { int x = 14 + (ch - 1) * 8, h = chanCount[ch] * 48 / mx; gfx->drawRect(x, 44, 6, 48, DIM); if (h) gfx->fillRect(x, 92 - h, 6, h, (ch == 1 || ch == 6 || ch == 11) ? AMBER : BRIGHT); }
    } else for (int i = 0; i < min(5, (int)scans.size()); i++) {
      String rowTxt = scans[i].label + (scans[i].rssi ? (" " + String(scans[i].rssi)) : String(""));
      if (rfCur == 27 && i == selectedNetworkIndex) rowTxt = "*" + rowTxt;
      menuRow(44 + i * 13, 11, i == rfListCur ? AMBER : BRIGHT, rowTxt, i == rfListCur);
    }
    if (rfCur == 0 && !scans.empty()) centre(112, 1, MID, "CLK: DETAILS");
    else if (rfCur == 24 && !scans.empty()) centre(112, 1, MID, "CLK: SEND WOL");
    else if (rfCur == 27) centre(112, 1, MID, wifiCloneActive ? "CLK:STOP CLONE" : "CLK:CLONE SEL");
    cachedMode = mode; uiDirty = false; return;
  }
}

struct Btn { int pin; bool lastRaw = false, stable = false; uint32_t changedAt = 0, pressedAt = 0, lastRepeat = 0; };
static Btn bL{LEVER_L}, bR{LEVER_R}, bPush{LEVER_PUSH}, bBack{BTN_BACK};
static bool btnEdge(Btn &b, uint32_t now) { bool raw = digitalRead(b.pin) == HIGH; if (raw != b.lastRaw) { b.lastRaw = raw; b.changedAt = now; } if (now - b.changedAt >= 140 && raw != b.stable) { b.stable = raw; if (raw) { b.pressedAt = b.lastRepeat = now; return true; } } return false; }
static bool btnRepeat(Btn &b, uint32_t now, bool &isRep) { if (btnEdge(b, now)) { isRep = false; return true; } if (!b.stable) return false; uint32_t held = now - b.pressedAt; if (held < 350) return false; uint32_t gap = held > 1500 ? 75 : 220; if (now - b.lastRepeat >= gap) { b.lastRepeat = now; isRep = true; return true; } return false; }
static void startWifiPick() { frame("SCANNING WIFI"); centre(56, 1, BRIGHT, "PLEASE WAIT..."); flushGfx(); runWifiScan(); wifiCur = 0; mode = M_WIFI_PICK; }

void setup() {
  bootReason = esp_reset_reason();
  ledcAttach(VIBRO, 5000, 8); ledcWrite(VIBRO, 0);
  // Keep backlight off (HIGH on active-LOW TFT_BL) until ST7735 is reset and cleared to BG
  pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, HIGH);
  for (int p : {LEVER_L, LEVER_R, LEVER_PUSH, BTN_BACK}) pinMode(p, INPUT_PULLDOWN);
  pinMode(CALIB_EN, OUTPUT); digitalWrite(CALIB_EN, LOW);
  pinMode(CHRG_IN, INPUT_PULLUP); pinMode(USB_DETECT, INPUT_PULLDOWN);
  Serial.begin(115200); analogReadResolution(12); analogSetPinAttenuation(BAT_ADC, ADC_11db);
  loadPrefs(); applyTz(); Wire.begin(I2C_SDA, I2C_SCL); readRtc();
  pinMode(TFT_RST, OUTPUT); digitalWrite(TFT_RST, LOW); delay(120); digitalWrite(TFT_RST, HIGH); delay(240);
  bus->begin(8000000); canvas->begin(8000000);
  bus->beginWrite(); bus->writeCommand(0x11); bus->endWrite(); delay(10);
  tft->displayOn(); tft->invertDisplay(true); gfxReady = true; ledsDetachOff();
  gfx->fillScreen(BG); flushGfx();
  if (bootReason != ESP_RST_BROWNOUT && bootReason != ESP_RST_PANIC) playBootIntro(); else backlight(true);
  backReleasedSinceBoot = (digitalRead(BTN_BACK) == LOW);
  lastActivity = timerLast = swLast = pomoLast = modeEnterAt = millis(); uiDirty = true; cachedMode = (Mode)-1; render(millis()); flushGfx();
}

void loop() {
  uint32_t now = millis();
  if (!deferredBootInitDone && (now - modeEnterAt >= 1200UL)) {
    deferredBootInitDone = true;
    calibrateBatteryAdc();
    setupBle();
    if (autoNtp && savedSsid.length() && digitalRead(CHRG_IN) == LOW) syncNtp(false);
    uiDirty = true;
  }
  updateChargeTimer(now, battVolts());
  serviceBleRadar(now);
  if (bleJustConnected) {
    bleJustConnected = false; float v = battVolts(); char st[72];
    snprintf(st, sizeof(st), "{\"t\":\"status\",\"bat\":%d,\"volt\":%.2f,\"chg\":%d}", battPct(v), v, digitalRead(CHRG_IN) == LOW ? 1 : 0);
    sendGb("hello;"); sendGb(st);
  }
  if (vibroOffAt && (int32_t)(now - vibroOffAt) >= 0) { vibroWrite(false); vibroOffAt = 0; }
  updateClocks(now); ledUpdate(now);
  if (metroRun && mode == M_METRO && (int32_t)(now - metroNext) >= 0) { pulseVibro(35); metroNext = now + 60000 / metroBpm; }

  bool backHeld = digitalRead(BTN_BACK) == HIGH;
  if (!backHeld) backReleasedSinceBoot = true;
  if (backHeld && backReleasedSinceBoot && now > 2500UL) {
    if (!backHoldStart) backHoldStart = now;
    else if (!backHoldTriggered && (now - backHoldStart >= 1800UL)) {
      backHoldTriggered = true;
      frame("POWER OFF"); centre(56, 1, WARN, "SHUTTING DOWN..."); flushGfx(); pulseVibro(90); shutdownSystemNow();
    }
  } else { backHoldStart = 0; backHoldTriggered = false; }

  uint32_t activeTimeout = AUTO_OFF[autoOffIdx];
  if (isAppOrRfMode(mode)) { uint32_t appFloor = APP_SLEEP_MS[appSleepIdx]; if (appFloor == 0) activeTimeout = 0; else if (activeTimeout == 0 || appFloor > activeTimeout) activeTimeout = appFloor; }
  if (!ringing && mode != M_CHARGE && !screenSleeping && activeTimeout && now - lastActivity >= activeTimeout) backlight(false);

  bool rep = false;
  for (int dir = 0; dir < 2; dir++) {
    Btn &b = dir == 0 ? bL : bR; int step = dir == 0 ? 1 : -1;
    if (!btnRepeat(b, now, rep)) continue;
    bool wasSleeping = wakeTouch(now); if (ringing) { stopRinging(); continue; } if (wasSleeping) continue;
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
      case M_REPLY: replyCur = wrap(replyCur + step, countOf(REPLIES)); break;
      case M_CALC: calcCur = wrap(calcCur - step, (int)strlen(CALC_KEYS)); break;
      case M_SUBNET: if (subnetStep < 4) subnetOct[subnetStep] = constrain(subnetOct[subnetStep] - step * (rep ? 10 : 1), 0, 255); else subnetCidr = constrain(subnetCidr - step, 0, 32); break;
      case M_HEX: hexVal = constrain(hexVal - step * (rep ? 16 : 1), 0, 65535); break;
      case M_UNIT: unitVal = constrain(unitVal - step * (rep ? 10 : 1), 0, 9999); break;
      case M_RESIST: { int mx = resistSel == 2 ? 7 : 10; resistBand[resistSel] = wrap(resistBand[resistSel] - step, mx); break; }
      case M_METRO: metroBpm = constrain(metroBpm - step * (rep ? 5 : 1), 30, 240); break;
      case M_MORSE: if (morseQuiz) morseGuess = wrap(morseGuess + step, 26); else morseLetter = wrap(morseLetter + step, 26); break;
      case M_SIMON: if (simonPhase == 2) { int sym = dir == 0 ? 0 : 2; simonLit = sym; setRgb(sym == 0, false, sym == 2); if (sym != simonSeq[simonPos]) { simonPhase = 3; pulseVibro(200); allLedsOff(); } else if (++simonPos >= simonLen) { if (simonLen < 32) simonSeq[simonLen++] = esp_random() % 3; simonPhase = 1; simonShow = 0; simonLit = -1; simonNextAt = now + 700; pulseVibro(50); allLedsOff(); } } break;
      case M_PHONE: if (rep) sendGb(step > 0 ? "{\"t\":\"music\",\"n\":\"volumedown\"}" : "{\"t\":\"music\",\"n\":\"volumeup\"}"); else sendGb(step > 0 ? "{\"t\":\"music\",\"n\":\"next\"}" : "{\"t\":\"music\",\"n\":\"previous\"}"); break;
      case M_TIMER: if (!timerRun) { timerSetMin = constrain(timerSetMin - step * (rep ? 5 : 1), 1, 180); timerRemain = (uint32_t)timerSetMin * 60000UL; savePrefs(); } break;
      case M_STOPWATCH: if (!swRun) swElapsed = swLap = 0; break;
      case M_ALARM: { int total = wrap(alarmH * 60 + alarmM - step * (rep ? 60 : 15), 1440); alarmH = total / 60; alarmM = total % 60; alarmFiredDay = -1; savePrefs(); } break;
      case M_WIFI_PICK: if (!scans.empty()) wifiCur = wrap(wifiCur + step, scans.size()); break;
      case M_RF_RUN: if (!scans.empty() && !rfDetailActive) { rfListCur = wrap(rfListCur + step, scans.size()); if (rfCur == 27) { selectedNetworkIndex = rfListCur; selectedSSID = scans[rfListCur].full; rfStatus = String("SEL: ") + scans[rfListCur].label; } } break;
      case M_WIFI_PASS: passCur = wrap(passCur + step, PASS_TOTAL); break;
      case M_WIFI_SAVED: if (wifiCount) wifiSavedCur = wrap(wifiSavedCur + step, wifiCount); break;
      default: break;
    }
    uiDirty = true;
  }

  if (btnEdge(bPush, now)) {
    bool wasSleeping = wakeTouch(now); if (ringing) stopRinging();
    else if (!wasSleeping) {
      pulseVibro(30);
      switch (mode) {
        case M_CHARGE: mode = M_MENU; break;
        case M_WATCH: mode = M_MENU; break;
        case M_MENU: { static const Mode dest[] = {M_CLOCKS,M_PHONE,M_APP_CAT,M_TIME,M_SYS,M_RF_CAT,M_ALERTS,M_WATCH,M_OPTIONS}; if (menuCur == 7) sendGb("{\"t\":\"findPhone\",\"n\":true}"); mode = dest[menuCur]; break; }
        case M_APP_CAT: appCatIdx = 0; appHoverCur = -1; appDescActive = false; mode = M_APPS; break;
        case M_RF_CAT: rfCatIdx = 0; rfHoverCur = -1; rfDescActive = false; mode = M_RF_MENU; break;
        case M_CLOCKS: mode = clockCur == 0 ? M_TIMER : clockCur == 1 ? M_STOPWATCH : M_ALARM; break;
        case M_TIMER: if (!timerRemain) timerRemain = (uint32_t)timerSetMin * 60000UL; timerRun = !timerRun; timerLast = now; break;
        case M_STOPWATCH: if (!swRun) { swRun = true; swLast = now; } else { swLap = swElapsed; swRun = false; } break;
        case M_ALARM: alarmOn = !alarmOn; alarmFiredDay = -1; savePrefs(); break;
        case M_TIME: if (savedSsid.length()) syncNtp(true); else startWifiPick(); break;
        case M_WIFI_PICK: if (!scans.empty()) { selectedSsid = scans[wifiCur].full; enteredPass = ""; passCur = 0; mode = M_WIFI_PASS; } break;
        case M_WIFI_PASS: if (passCur == PASS_DEL) { if (enteredPass.length()) enteredPass.remove(enteredPass.length() - 1); } else if (passCur == PASS_OK) { rememberWifi(selectedSsid, enteredPass); syncNtp(true); mode = M_TIME; } else enteredPass += PASS_CHARS[passCur]; break;
        case M_RF_MENU: runRfToolById(RF_CAT_ITEMS[rfCatCur][rfCatIdx]); break;
        case M_RF_RUN:
          if (rfCur == 0 && !scans.empty()) { rfDetailActive = !rfDetailActive; cachedMode = (Mode)-1; }
          else if (rfCur == 2) { lastRadarScanAt = 0; runBleScan(); }
          else if (rfCur == 24) sendWakeOnLanTarget();
          else if (rfCur == 27) { if (wifiCloneActive) stopWiFiClone(); else startWiFiClone(); }
          break;
        case M_APPS: openAppById(APP_CAT_ITEMS[appCatCur][appCatIdx]); break;
        case M_LEDTEST: ledBright = wrap(ledBright + 1, 3); savePrefs(); break;
        case M_CAMERA: sendGb("{\"t\":\"camera\",\"n\":\"shutter\"}"); sendGb("{\"t\":\"cam\",\"action\":\"photo\"}"); sendGb("cam"); camFlashUntil = now + 220; pulseVibro(45); break;
        case M_CALC: { char k = CALC_KEYS[calcCur]; if (k == 'C') { calcExpr = ""; calcResult = ""; } else if (k == '<') { if (calcExpr.length()) calcExpr.remove(calcExpr.length() - 1); } else if (k == '=') { double r = calcEval(calcExpr); char rb[24]; snprintf(rb, sizeof(rb), "%g", r); calcResult = rb; calcExpr = rb; } else calcExpr += k; break; }
        case M_SUBNET: subnetStep = wrap(subnetStep + 1, 5); break;
        case M_POMO: pomoRun = !pomoRun; pomoLast = now; break;
        case M_PASSGEN: { static const char *CS = "ABCDEFGHJKLMNPQRSTUVWXYZabcdefghijkmnpqrstuvwxyz23456789!@#$%"; genPass = ""; for (int i = 0; i < 20; i++) genPass += CS[esp_random() % strlen(CS)]; break; }
        case M_DICE: diceVal = 1 + esp_random() % 6; coinVal = esp_random() % 2; pulseVibro(40); break;
        case M_METRO: metroRun = !metroRun; metroNext = now; break;
        case M_UNIT: unitIdx = wrap(unitIdx + 1, 12); break;
        case M_RESIST: resistSel = wrap(resistSel + 1, 3); break;
        case M_MORSE: { static const char *MORSE[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--","-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."}; if (!morseQuiz) { for (const char *p = MORSE[morseLetter]; *p; p++) { vibroWrite(true); delay(*p == '-' ? 300 : 100); vibroWrite(false); delay(120); } morseQuiz = true; morseLetter = esp_random() % 26; for (const char *p = MORSE[morseLetter]; *p; p++) { vibroWrite(true); delay(*p == '-' ? 300 : 100); vibroWrite(false); delay(120); } } else { if (morseGuess == morseLetter) { pulseVibro(60); delay(80); pulseVibro(60); } else pulseVibro(200); morseQuiz = false; } break; }
        case M_SIMON: if (simonPhase == 0 || simonPhase == 3) { simonLen = 1; simonSeq[0] = esp_random() % 3; simonPhase = 1; simonShow = 0; simonLit = -1; simonNextAt = now + 500; } else if (simonPhase == 2) { simonLit = 1; setRgb(false, true, false); if (1 != simonSeq[simonPos]) { simonPhase = 3; pulseVibro(200); allLedsOff(); } else if (++simonPos >= simonLen) { if (simonLen < 32) simonSeq[simonLen++] = esp_random() % 3; simonPhase = 1; simonShow = 0; simonLit = -1; simonNextAt = now + 700; pulseVibro(50); allLedsOff(); } } break;
        case M_ALERTS: replyCur = 0; mode = M_REPLY; break;
        case M_REPLY: if (replyCur == 5 || !alertReply) sendGb(String("{\"t\":\"notify\",\"id\":") + alertId + ",\"n\":\"DISMISS\"}"); else sendGb(String("{\"t\":\"notify\",\"id\":") + alertId + ",\"n\":\"REPLY\",\"msg\":\"" + REPLIES[replyCur] + "\"}"); pulseVibro(60); mode = M_WATCH; break;
        case M_PHONE: sendGb(musPlaying ? "{\"t\":\"music\",\"n\":\"pause\"}" : "{\"t\":\"music\",\"n\":\"play\"}"); musPlaying = !musPlaying; break;
        case M_WIFI_SAVED: if (wifiCount) { for (int i = wifiSavedCur; i < wifiCount - 1; i++) { wifiSsids[i] = wifiSsids[i + 1]; wifiPasses[i] = wifiPasses[i + 1]; } wifiCount--; wifiSsids[wifiCount] = ""; wifiPasses[wifiCount] = ""; if (wifiSavedCur >= wifiCount) wifiSavedCur = max(0, wifiCount - 1); savedSsid = wifiCount ? wifiSsids[0] : ""; savedPass = wifiCount ? wifiPasses[0] : ""; savePrefs(); pulseVibro(80); } break;
        case M_THEMES: applyTheme(themeCur); savePrefs(); mode = M_OPTIONS; break;
        case M_OPTIONS:
          if (optCur == 0) startWifiPick();
          else if (optCur == 1) { wifiSavedCur = 0; mode = M_WIFI_SAVED; }
          else if (optCur == 2) { autoNtp = !autoNtp; savePrefs(); }
          else if (optCur == 3) { themeCur = themeIdx; cachedMode = (Mode)-1; mode = M_THEMES; }
          else if (optCur == 4) { vibOn = !vibOn; savePrefs(); pulseVibro(45); }
          else if (optCur == 5) { vibStr = wrap(vibStr + 1, 3); vibOn = true; savePrefs(); pulseVibro(150); }
          else if (optCur == 6) { brightIdx = wrap(brightIdx + 1, 5); savePrefs(); backlight(brightIdx > 0); }
          else if (optCur == 7) { ledBright = wrap(ledBright + 1, 3); savePrefs(); ledPreviewUntil = now + 1500; ledUpdate(now); pulseVibro(45); }
          else if (optCur == 8) { autoOffIdx = wrap(autoOffIdx + 1, 4); savePrefs(); }
          else if (optCur == 9) { appSleepIdx = wrap(appSleepIdx + 1, 4); savePrefs(); }
          else if (optCur == 10) { runGitHubOta(); }
          else if (optCur == 11) { runHardReset(); }
          else if (optCur == 12) { pulseVibro(60); delay(80); ESP.restart(); }
          else { pulseVibro(80); delay(100); vibroWrite(false); backlight(false); mode = M_WATCH; }
          break;
        default: break;
      }
      uiDirty = true;
    }
  }

  if (btnEdge(bBack, now) && !backHoldTriggered) {
    bool wasSleeping = wakeTouch(now); if (ringing) stopRinging();
    else if (!wasSleeping) {
      pulseVibro(20);
      if (mode == M_RF_RUN && rfDetailActive) { rfDetailActive = false; cachedMode = (Mode)-1; }
      else if (mode == M_THEMES) { applyTheme(themeCur); savePrefs(); mode = M_OPTIONS; }
      else if (mode == M_TIMER || mode == M_STOPWATCH || mode == M_ALARM) mode = M_CLOCKS;
      else if (mode == M_CLOCKS || mode == M_OPTIONS || mode == M_APP_CAT || mode == M_RF_CAT) mode = M_MENU;
      else if (mode == M_WIFI_PASS) mode = M_WIFI_PICK;
      else if (mode == M_WIFI_PICK || mode == M_WIFI_SAVED) mode = M_OPTIONS;
      else if (mode == M_REPLY) mode = M_ALERTS;
      else if (mode == M_FLASH) { backlight(true); mode = M_APPS; appHoverSince = now; appHoverCur = appCur; appDescActive = false; }
      else if (mode == M_CALC || mode == M_SUBNET || mode == M_HEX || mode == M_QR || mode == M_POMO || mode == M_AGENDA || mode == M_CAMERA || mode == M_BATGRAPH || mode == M_TOTP || mode == M_PASSGEN || mode == M_DICE || mode == M_METRO || mode == M_MORSE || mode == M_MOON || mode == M_NAV || mode == M_LEDTEST || mode == M_UNIT || mode == M_RESIST || mode == M_SIMON || mode == M_BREATH) { metroRun = false; probeTopLedsDigital(0, false); allLedsOff(); morseQuiz = false; mode = M_APPS; appHoverSince = now; appHoverCur = appCur; appDescActive = false; }
      else if (mode == M_APPS) mode = M_APP_CAT;
      else if (mode == M_RF_RUN) { if (wifiCloneActive) stopWiFiClone(); mode = M_RF_MENU; rfHoverSince = now; rfHoverCur = rfCur; rfDescScroll = -1; rfDescActive = false; setLeds(0); }
      else if (mode == M_RF_MENU) mode = M_RF_CAT;
      else mode = mode != M_WATCH ? M_WATCH : M_MENU;
      uiDirty = true;
    }
  }

  if (now - lastTick >= 80) { render(now); lastTick = now; if (canvasHash() != fbHash) flushGfx(); }
  if (screenSleeping && !bleConn && !ringing && !metroRun && !vibroOffAt && !wifiCloneActive) {
    if (!advStoppedForSleep) { if (bleInit) NimBLEDevice::getAdvertising()->stop(); radioOff(); advStoppedForSleep = true; }
  } else if (advStoppedForSleep && bleInit && !bleConn && !screenSleeping) {
    NimBLEDevice::getAdvertising()->start(); advStoppedForSleep = false;
  }
  delay(screenSleeping ? 50 : 10);
}
