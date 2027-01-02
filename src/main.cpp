// DIONOS - Orion Watch CFW v6.4.0
// What's changed:
// - New terminal watchface: date centred over segmented time, ECG
//   link waveform (flatlines amber when phone link drops), blinking
//   colon, connection icons, weather icon, small battery bar
// - Menus regrouped: dice+coin together in GAMES & CHANCE, duplicate
//   app entries removed, RF tools reordered, main menu reordered
// - Quick settings: BACK on watchface (brightness/torch/DND/find
//   phone/radios off/sys info)
// - Leaving an RF tool now turns Wi-Fi/promiscuous mode off
// - Low battery guard blocks Wi-Fi-heavy tools under 10%
// - Loop watchdog enabled so a hang reboots instead of white-screen
// - SYS INFO page 2 shows OTA status and last reset reason
#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <NetworkClientSecure.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <Update.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <esp_sleep.h>
#include <esp_sntp.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include <lwip/etharp.h>
#include <lwip/netif.h>
#include <qrcode.h>
#include <ESPmDNS.h>
#include <DNSServer.h>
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
#define FW_VERSION "6.4.0"
#endif

// ---- Pins (Orion Watch schematic v1.0) ----
static constexpr int TFT_BL = 36, TFT_RST = 17, TFT_DC = 18;
static constexpr int TFT_MOSI = 19, TFT_SCK = 20;
static constexpr int BAT_ADC = 12, USB_DETECT = 13, BTN_BACK = 14;
static constexpr int CALIB_EN = 11;
static constexpr int I2C_SDA = 8, I2C_SCL = 9;
static constexpr int POWEROFF = 21;
static constexpr int CHRG_IN = 37;
static constexpr int VIBRO = 41;
static constexpr int LEVER_R = 38, LEVER_PUSH = 39, LEVER_L = 40;
static constexpr int LED_PINS[4] = {6, 48, 47, 45};
static constexpr int RGB_PINS[3] = {1, 34, 4}; // G/B swapped vs schematic, confirmed on hardware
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

static constexpr uint16_t BG = 0x0000, BRIGHT = 0x07E0, MID = 0x0540;
static constexpr uint16_t DIM = 0x0200, AMBER = 0xFD20, CYAN = 0x07FF, WARN = 0xF800, WHITE = 0xFFFF;
static constexpr uint16_t PIP_ORANGE = 0xFA20, NEON_ORANGE = 0xFC60;

static Arduino_DataBus *bus = new Arduino_ESP32SPI(TFT_DC, GFX_NOT_DEFINED, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED);
static Arduino_GFX *tft = new Arduino_ST7735(bus, TFT_RST, 1, true, 128, 128, 0, 32, 0, 32);
static Arduino_Canvas *canvas = new Arduino_Canvas(128, 128, tft);
static Arduino_GFX *gfx = canvas;
static Preferences prefs;

enum Mode { M_WATCH, M_MENU, M_TIME, M_WIFI_PICK, M_WIFI_PASS, M_SYS,
            M_RF_CAT, M_RF_MENU, M_RF_RUN, M_ALERTS, M_OPTIONS, M_CLOCKS,
            M_TIMER, M_STOPWATCH, M_ALARM, M_PHONE, M_WIFI_DETAIL, M_REPLY,
            M_APP_CAT, M_APPS,
            M_CALC, M_SUBNET, M_HEX, M_FLASH, M_QR, M_POMO, M_AGENDA, M_CAMERA, M_BATGRAPH,
            M_CALL, M_TOTP, M_PASSGEN, M_DICE, M_METRO, M_MORSE, M_MOON, M_NAV,
            M_WIFI_SAVED, M_LEDTEST, M_UNIT, M_RESIST, M_SIMON, M_BREATH, M_CHARGE,
            M_REACT, M_SOS, M_OTA, M_COIN, M_POLICE, M_QUICK };
static Mode mode = M_WATCH, cachedMode = (Mode)-1;
static bool uiDirty = true, screenSleeping = false, gfxReady = false;
static uint32_t lastActivity = 0, lastTick = 0, vibroOffAt = 0, modeEnterAt = 0;
static uint32_t wifiBlueUntil = 0, ledPreviewUntil = 0, camFlashUntil = 0, camOpenedAt = 0, chargeScreenUntil = 0;
static uint32_t backHoldStart = 0, lastLeverMoveAt = 0;
static bool backHoldTriggered = false, backReleasedSinceBoot = false, deferredBootInitDone = false;
static esp_reset_reason_t bootReason = ESP_RST_UNKNOWN;
static float animPhase = 0.0f;

static const char *MENU[] = {"APPS","CLOCKS","MUSIC","RF TOOLS","ALERTS","FIND PHONE","TIME SYNC","SYS INFO","OPTIONS"};
static const char *CLOCKS[] = {"TIMER","STOPWATCH","ALARM"};

static const char *APP_CATS[] = {"CALCULATORS","GAMES & CHANCE","FOCUS & BODY","TOOLS","INFO & NAV"};
static const char *APP_CAT_DESC[] = {
  "Calculator, subnet, hex, unit converter and resistor.",
  "Dice, coin flip, Simon memory and reaction test.",
  "Pomodoro, breathing pacer and tap-tempo metronome.",
  "Torch, SOS, police strobe, QR, camera, TOTP, pass, morse, LED.",
  "Agenda, battery graph, moon/sun and turn-by-turn nav."
};
static const int APP_CAT_ITEMS[5][11] = {
  {0, 1, 2, 17, 18, -1, -1, -1, -1, -1, -1},
  {11, 23, 19, 21, -1, -1, -1, -1, -1, -1, -1},
  {5, 20, 12, -1, -1, -1, -1, -1, -1, -1, -1},
  {3, 22, 24, 4, 7, 9, 10, 13, 16, -1, -1},
  {6, 8, 14, 15, -1, -1, -1, -1, -1, -1, -1}
};
static const int APP_CAT_COUNTS[5] = {5, 4, 3, 9, 4};

static const char *APPS[] = {
  "CALCULATOR","SUBNET CALC","HEX CONV","FLASHLIGHT","QR WIFI","POMODORO","AGENDA",
  "CAMERA","BATTERY GRAPH","TOTP","PASS GEN","DICE","METRONOME","MORSE","MOON/SUN",
  "NAVIGATION","LED TEST","UNIT CONV","RESISTOR","SIMON","BREATHING",
  "REACTION","SOS BEACON","COIN FLIP","POLICE"
};
static const char *APP_DESC[] = {
  "4x5 grid calculator. L/R moves cursor, CLK presses key.",
  "IPv4 subnet calculator. L/R adjusts octet/CIDR, CLK steps.",
  "Convert between DEC, HEX and binary. L/R +/-, hold fast.",
  "Max brightness white torch. BACK exits and restores BL.",
  "QR Wi-Fi share & setup link. CLK switches QR mode.",
  "25/5 Pomodoro focus timer. CLK starts or pauses.",
  "Shows next calendar event synced over BLE from phone.",
  "Triggers the Android camera shutter via Gadgetbridge.",
  "Plots recent battery percentage history over time.",
  "6-digit 30-second TOTP authenticator code generator.",
  "Random 20-char password generator. CLK for a new one.",
  "Animated dice. L/R sets 1-4 dice, CLK rolls them.",
  "Tap-tempo metronome + LED flash. CLK taps BPM.",
  "Morse code reference and quiz. L/R letter, CLK buzzes.",
  "Moon phase, illumination and sunrise/sunset estimate.",
  "Turn-by-turn navigation pushed from phone over BLE.",
  "Cycles meter and RGB LEDs plus IO45/IO33 probes.",
  "Converts KM, MI, M, CM, KG, LB, C, F and more. CLK unit.",
  "4-band resistor color code calculator. L/R col, CLK band.",
  "Memory light game using L/CLK/R and watch LEDs.",
  "4-4-4-4 box breathing pacer with live countdown.",
  "Fastest draw reflex test in ms. Beat your saved best.",
  "Max-brightness SOS (... --- ...) & strobe beacon.",
  "Animated coin flip. CLK flips, watch it spin.",
  "Backlight off, red/blue LED strobe at max. BACK exits."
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
  {1, 2, 5, 17, 9, 14, 19, -1},
  {15, 16, 18, 4, 12, 11, 23, 21},
  {6, 8, 13, 20, 22, 25, 24, -1}
};
static const int RF_CAT_COUNTS[4] = {6, 7, 8, 7};

static const char *RF[] = {"WIFI SCAN","BLE SCAN","RSSI RADAR","CHAN GRAPH","GW PORTS","TRACKERS","DEAUTH WATCH","WARDRIVE","HANDSHAKE","GATT EXPLORE","ROGUE AP","ARP WATCH","BANNERS","PROBE SNIFF","BEACON MSG","PING GW","DNS LOOKUP","BLE FINDER","MDNS BROWSE","IBEACON","CHAN BUSY","CAPTIVE?","RF SUMMARY","LAN HOSTS","WAKE ON LAN","AP AUDIT","EVIL TWIN","WIFI CLONE"};
template <size_t N> static constexpr int countOf(const char *const (&)[N]) { return (int)N; }
static int menuCur = 0, quickCur = 0, clockCur = 0, rfCatCur = 0, rfCatIdx = 0, rfCur = 0, optCur = 0, wifiCur = 0, rfListCur = 0;
static int cachedCursor = -1;
static uint32_t cachedStateKey = 0;
static bool rfDetailActive = false;

static const uint32_t AUTO_OFF[] = {0, 15000, 30000, 60000};
static const char *AUTO_OFF_L[] = {"OFF","15S","30S","60S"};
static const uint32_t APP_SLEEP_MS[] = {0, 60000, 180000, 300000};
static const char *APP_SLEEP_L[] = {"OFF","1M","3M","5M"};
static bool vibOn = true, autoNtp = true, ledPwmAttached = false;
static bool dndMode = false, use12h = false, qrSetupMode = false;
static int brightIdx = 3, autoOffIdx = 2, appSleepIdx = 2, vibStr = 2, ledBright = 3;
static const char *VIB_STR_L[] = {"OFF","LOW","MED","HIGH"};
static const char *BRIGHT_L[] = {"LOW","MED","HIGH","MAX"};
static const char *LED_BRIGHT_L[] = {"OFF","LOW","MED","MAX"};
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
static int alertViewCur = 0;
static NimBLECharacteristic *txChar = nullptr;
static volatile bool bleConn = false; static volatile uint16_t bleConnHandle = 0xFFFF; static NimBLEServer *bleServer = nullptr; static volatile bool bleJustConnectedX = false, bleJustConnected = false;
static bool bleInit = false, timeSynced = false, rtcOk = false;
static String rxBuf, lastRx = "<none>";
static String rxHist[3];
static int rxPackets = 0;
static uint32_t alertAt = 0;
static int lastScroll = -1;
static int rxBytes = 0, rxChunks = 0;
static float cachedVolts = -1;
static BatteryDiag batDiag{};
static float battCal = 4.30f;

static bool chargeActive = false, chargeDismissed = false, chargeHitNearFull = false, chargeSessionDone = false;
static uint32_t chargeStartMs = 0, chargeFullSinceMs = 0, lastChargeSec = 0;

static String wxCond = "", wxLoc = "", musTrack = "", musArtist = "";
static int wxTempC = 999, wxHum = -1, wxRain = -1;
static double wxLat = 53.70, wxLon = 2.30;
static uint32_t wxAt = 0;
static bool musPlaying = false;
static volatile int deauthCount = 0;
static int wardriveTotal = 0;
static volatile int eapolCount = 0;
static char probeNames[8][33];
static volatile int probeFound = 0;
static bool beaconOn = false; static int sysPage = 0;
static String selectedSSID = "";
static int selectedNetworkIndex = -1, cloneChannel = 1;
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
static bool finderStage = false;
static String callName = "", navInstr = "", navDist = "", navEta = "", navAction = "";
static String totpSecret = "JBSWY3DPEHPK3PXP", genPass = "";
static int diceVal = 6, coinVal = 0, metroBpm = 90;
static int diceCount = 2, diceVals[4] = {6, 6, 6, 6};
static uint32_t diceAnimUntil = 0, coinAnimUntil = 0;
static bool metroRun = false;
static uint32_t metroNext = 0, metroTapLast = 0, metroLedOffAt = 0;
static int unitIdx = 0, unitVal = 10;
static int resistBand[4] = {1, 0, 2, 0}, resistSel = 0;
static uint8_t simonSeq[32]; static int simonLen = 0, simonPos = 0, simonPhase = 0, simonShow = 0;
static uint32_t simonNextAt = 0; static int simonLit = -1;
static uint32_t breathStart = 0;
static int morseLetter = 0, morseGuess = 0;
static bool morseQuiz = false;
static volatile int chanFrames = 0;
static bool gattStage = false;
static String gattAddr;

// ---- Utility app state ----
static int reactState = 0;
static uint32_t reactGoAt = 0, reactResultMs = 0, reactBestMs = 9999;
static bool sosStrobe = false;

// ---- OTA UI state ----
static String otaStatus = "CLK: CHECK GH";
static int otaPct = -1;
static bool otaBusy = false;

static void render(uint32_t now);
static void flushGfx();
static void radioOff();
static void sortScans();
static void pulseVibro(uint16_t ms = 35, bool allowInDnd = false);
static void vibroStop();
static void applyNotifyLeds(bool r, bool g, bool b, bool br);
static void ledsDetachOff();
static void savePrefs();

static int wrap(int v, int n) { return (v % n + n) % n; }
static uint8_t bin2bcd(int v) { return (uint8_t)(((v / 10) << 4) | (v % 10)); }
static int bcd2bin(uint8_t v) { return ((v >> 4) * 10) + (v & 0x0F); }
static void applyTz() { setenv("TZ", UK_TZ, 1); tzset(); }

static uint16_t blend565(uint16_t fg, uint16_t bg, uint8_t alpha) {
  uint16_t fr = (fg >> 11) & 0x1F, fg_ = (fg >> 5) & 0x3F, fb = fg & 0x1F;
  uint16_t br = (bg >> 11) & 0x1F, bg_ = (bg >> 5) & 0x3F, bb = bg & 0x1F;
  uint16_t r = (fr * alpha + br * (255 - alpha)) / 255;
  uint16_t g = (fg_ * alpha + bg_ * (255 - alpha)) / 255;
  uint16_t b = (fb * alpha + bb * (255 - alpha)) / 255;
  return (uint16_t)((r << 11) | (g << 5) | b);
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
  return m != M_WATCH && m != M_MENU && m != M_OPTIONS && m != M_CLOCKS && m != M_ALERTS && m != M_REPLY && m != M_CHARGE && m != M_OTA;
}

static float calibrateBatteryAdc() {
  batDiag.charging = (digitalRead(CHRG_IN) == LOW); batDiag.battCal = battCal;
  if (batDiag.charging) { batDiag.valid = false; return battCal; }
  digitalWrite(CALIB_EN, HIGH); delay(25);
  for (int i = 0; i < 4; i++) (void)analogReadMilliVolts(BAT_ADC);
  uint32_t sum = 0; for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(BAT_ADC);
  digitalWrite(CALIB_EN, LOW);
  float refPinV = (sum / 32.0f) / 1000.0f; batDiag.refPinV = refPinV;
  if (refPinV > 0.35f && refPinV < 1.20f) {
    float newCal = 2.50f / refPinV;
    if (newCal >= 3.50f && newCal <= 5.00f) { battCal = newCal; batDiag.battCal = battCal; batDiag.valid = true; return battCal; }
  }
  batDiag.valid = false; return battCal;
}
static uint32_t battRawMv() { return analogReadMilliVolts(BAT_ADC); }
static float battVolts() {
  static float filtV = -1.0f; uint32_t sum = 0;
  for (int i = 0; i < 32; i++) sum += analogReadMilliVolts(BAT_ADC);
  float rawV = (sum / 32.0f) / 1000.0f * battCal;
  filtV = (filtV < 0.0f) ? rawV : (filtV * 0.90f) + (rawV * 0.10f);
  return filtV;
}
static int battPct(float v) {
  static int shownPct = -1; static uint32_t lastStepAt = 0; static bool wasCharging = false;
  bool charging = (digitalRead(CHRG_IN) == LOW) || (v > 4.25f); uint32_t now = millis();
  auto voltToPct = [](float volt) -> int {
    static const struct { float v; int p; } C[] = {
      {3.00f,0},{3.19f,6},{3.30f,10},{3.50f,18},{3.60f,25},{3.70f,38},{3.80f,52},
      {3.90f,65},{4.00f,80},{4.08f,90},{4.16f,100}};
    if (volt <= C[0].v) return 0;
    for (int i = 1; i < 11; i++) if (volt <= C[i].v) {
      float f = (volt - C[i-1].v) / (C[i].v - C[i-1].v);
      return (int)(C[i-1].p + f * (C[i].p - C[i-1].p) + 0.5f);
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
    else if (rawPct > shownPct + 2 && (now - lastStepAt >= 5000UL)) { shownPct++; lastStepAt = now; }
  }
  return shownPct;
}

static const int VIB_DUTY[] = {110, 185, 255};
static void vibroWrite(bool on) { ledcWrite(VIBRO, (on && vibStr > 0) ? VIB_DUTY[constrain(vibStr - 1, 0, 2)] : 0); }
static void pulseVibro(uint16_t ms, bool allowInDnd) {
  if (!vibOn || vibStr == 0 || !ms) return;
  if (dndMode && !allowInDnd) return;
  if (ms <= 90) { vibroWrite(true); delay(ms); vibroWrite(false); vibroOffAt = 0; }
  else { vibroWrite(true); vibroOffAt = millis() + ms; }
}
static void vibroStop() { vibroWrite(false); vibroOffAt = 0; }

static void ledsDetachOff() {
  if (ledPwmAttached) { for (int p : {6, 48, 47, 45, 1, 34, 4}) ledcDetach(p); ledPwmAttached = false; }
  for (int p : LED_PINS) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  for (int p : RGB_PINS) { pinMode(p, OUTPUT); digitalWrite(p, HIGH); }
}
static void ledsPwmInit() {
  if (ledPwmAttached) return;
  // S3 has only 8 LEDC channels. Vibro + backlight take 2, so the 4 red
  // LEDs share channel 2 and RGB takes 3,4,5. Total 6, room to spare.
  for (int p : LED_PINS) ledcAttachChannel(p, 5000, 8, 2);
  ledcAttachChannel(RGB_PINS[0], 5000, 8, 3);
  ledcAttachChannel(RGB_PINS[1], 5000, 8, 4);
  ledcAttachChannel(RGB_PINS[2], 5000, 8, 5);
  ledPwmAttached = true;
  for (int p : LED_PINS) ledcWrite(p, 0);
  for (int p : RGB_PINS) ledcWrite(p, 255);
}
static uint8_t ledPwm() { return ledBright == 0 ? 0 : LED_PWM_LVL[constrain(ledBright - 1, 0, 2)]; }
static void writeMeterLeds(int level) {
  uint8_t v = level >= 1 ? ledPwm() : 0;
  for (int p : LED_PINS) ledcWrite(p, v);
}
static void applyNotifyLeds(bool r, bool g, bool b, bool br) {
  if (!r && !g && !b && !br) { ledsDetachOff(); return; }
  ledsPwmInit();
  if (ledBright == 0 || dndMode) { ledsDetachOff(); return; }
  uint8_t inv = (uint8_t)(255 - ledPwm());
  ledcWrite(1, r ? inv : 255); ledcWrite(34, g ? inv : 255); ledcWrite(4, b ? inv : 255);
  writeMeterLeds(br ? 1 : 0);
}
static void meterLedsDigital(int level) {
  ledsDetachOff();
  for (int i = 0; i < constrain(level, 0, 4); i++) digitalWrite(LED_PINS[i], HIGH);
  if (level >= 4) digitalWrite(RGB_PINS[1], LOW);
}
static void setLeds(int level, bool allowDetach = true) {
  if (level <= 0 && allowDetach) { ledsDetachOff(); return; }
  ledsPwmInit(); writeMeterLeds(constrain(level, 0, 4));
}
static void setRgb(bool r, bool g, bool b) {
  if ((!r && !g && !b) || ledBright == 0) { if (ledPwmAttached) for (int p : RGB_PINS) ledcWrite(p, 255); return; }
  ledsPwmInit();
  uint8_t inv = (uint8_t)(255 - ledPwm());
  ledcWrite(1, r ? inv : 255); ledcWrite(34, g ? inv : 255); ledcWrite(4, b ? inv : 255);
}
static void allLedsOff() { ledsDetachOff(); }
static void probeTopLedsDigital(int step, bool active) {
  static int lastPin = -1; int targetPin = -1;
  if (active && mode == M_LEDTEST) { if (step == 4) targetPin = 45; if (step == 5) targetPin = 33; }
  if (lastPin != -1 && lastPin != targetPin) { pinMode(lastPin, INPUT); lastPin = -1; }
  if (targetPin != -1) { pinMode(targetPin, OUTPUT); digitalWrite(targetPin, LOW); lastPin = targetPin; }
  if (!active) { pinMode(45, INPUT); pinMode(33, INPUT); lastPin = -1; }
}

static uint32_t fbHash = 0;
static const int BL_STEPS[] = {3, 8, 14, 20};
static volatile int blOnSteps = 20;
static esp_timer_handle_t blTimer = nullptr;
static void blTick(void *) { static int phase = 0; phase = (phase + 1) % 20; digitalWrite(TFT_BL, phase < blOnSteps ? LOW : HIGH); }
static void blApply() {
  blOnSteps = BL_STEPS[constrain(brightIdx, 0, 3)]; pinMode(TFT_BL, OUTPUT);
  if (blOnSteps >= 20) { if (blTimer) esp_timer_stop(blTimer); digitalWrite(TFT_BL, LOW); return; }
  if (!blTimer) { esp_timer_create_args_t a = {}; a.callback = blTick; a.name = "bl"; esp_timer_create(&a, &blTimer); }
  esp_timer_stop(blTimer); esp_timer_start_periodic(blTimer, 50);
}
static void backlight(bool on) {
  if (on) {
    if (gfxReady) {
      bus->beginWrite(); bus->writeCommand(0x11); bus->endWrite(); delay(120);
      tft->displayOn(); tft->invertDisplay(true);
      canvas->flush(); fbHash = 0xFFFFFFFFUL;
    }
    blApply(); screenSleeping = false;
  } else {
    if (blTimer) esp_timer_stop(blTimer); pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, HIGH);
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
  probeTopLedsDigital(0, false); vibroStop(); allLedsOff();
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.disconnect(true); WiFi.mode(WIFI_OFF);
  backlight(false);
  savePrefs();
  pinMode(POWEROFF, INPUT);
  esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
  esp_deep_sleep_start();
}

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
static void frame(const char *title) {
  gfx->fillScreen(BG);
  gfx->drawRoundRect(1, 1, 126, 126, 5, BRIGHT);
  gfx->drawRoundRect(3, 3, 122, 122, 4, MID);
  gfx->fillRect(5, 5, 118, 14, DIM);
  gfx->drawFastHLine(4, 19, 120, BRIGHT);
  centre(8, 1, AMBER, title);
}
static void descMarquee(const char *txt, uint32_t now) {
  // Bottom description strip, clipped inside the border, scrolls if too long.
  static String lastTxt; static uint32_t since = 0;
  if (lastTxt != txt) { lastTxt = txt; since = now; }
  const int vx = 10, vw = 108, vy = 109; // viewport inside frame border
  gfx->fillRect(vx - 2, vy - 1, vw + 4, 13, BG);
  gfx->drawFastHLine(vx, vy - 2, vw, DIM);
  int len = strlen(txt), fit = vw / 6;
  gfx->setTextWrap(false); gfx->setTextSize(1); gfx->setTextColor(MID, BG);
  if (len <= fit) { gfx->setCursor((128 - len * 6) / 2, vy + 1); gfx->print(txt); return; }
  uint32_t el = now - since;
  int off = 0;
  if (el > 900) off = (int)((el - 900) / 260) % (len + 4);
  String loop = String(txt) + "   " + txt;
  String view = loop.substring(off, off + fit);
  gfx->setCursor(vx, vy + 1); gfx->print(view);
  gfx->fillRect(vx - 2, vy - 1, 2, 13, BG); gfx->fillRect(vx + vw, vy - 1, 2, 13, BG);
}
static void drawRfChrome() {
  gfx->drawFastHLine(6, 21, 34, CYAN); gfx->drawFastHLine(88, 21, 34, CYAN);
  gfx->drawPixel(64, 21, NEON_ORANGE);
  gfx->drawFastVLine(6, 22, 5, CYAN); gfx->drawFastVLine(121, 22, 5, CYAN);
}
static void drawSignalPips(int x, int y, int rssi, bool sel) {
  int lvl = rssi >= -55 ? 4 : rssi >= -65 ? 3 : rssi >= -75 ? 2 : rssi >= -88 ? 1 : 0;
  for (int i = 0; i < 4; i++) {
    int h = 3 + i * 2;
    uint16_t c = i < lvl ? (sel ? NEON_ORANGE : (i == 3 ? CYAN : BRIGHT)) : DIM;
    gfx->fillRect(x + i * 5, y + 9 - h, 3, h, c);
  }
}
static void drawScanProgress(const char *title, const char *status, int pct) {
  lastActivity = millis(); frame(title); drawRfChrome();
  pct = constrain(pct, 0, 100);
  const int cx = 64, cy = 58, R = 25;
  gfx->drawCircle(cx, cy, 17, DIM);
  float sweep = fmodf(millis() * 0.006f, 6.28318f);
  for (int i = 0; i < 28; i++) {
    float a = i * 6.28318f / 28.0f - 1.5708f;
    bool lit = (i * 100 / 28) < pct;
    float d = fabsf(fmodf(a - sweep + 9.42478f, 6.28318f) - 3.14159f);
    uint16_t c = lit ? (d < 0.45f ? WHITE : (i % 7 == 0 ? NEON_ORANGE : CYAN)) : DIM;
    int x1 = cx + (int)(cosf(a) * (R - 4)), y1 = cy + (int)(sinf(a) * (R - 4));
    int x2 = cx + (int)(cosf(a) * R), y2 = cy + (int)(sinf(a) * R);
    gfx->drawLine(x1, y1, x2, y2, c);
  }
  gfx->drawLine(cx, cy, cx + (int)(cosf(sweep) * 16), cy + (int)(sinf(sweep) * 16), blend565(CYAN, BG, 120));
  gfx->fillCircle(cx, cy, 2, NEON_ORANGE);
  char pb[12]; snprintf(pb, sizeof(pb), "%d%%", pct); centre(cy - 4, 1, WHITE, pb);
  centre(92, 1, AMBER, status);
  for (int i = 0; i < 24; i++) {
    int h = 2 + (int)(fabsf(sinf(millis() * 0.008f + i * 0.7f)) * (2 + pct / 18));
    gfx->drawFastVLine(16 + i * 4, 112 - h, h, i * 100 / 24 < pct ? BRIGHT : DIM);
  }
  flushGfx();
}
static void drawScrollbar(int total, int vis, int start) {
  if (total <= vis) return;
  int trackTop = 23, trackH = 92;
  gfx->drawFastVLine(123, trackTop, trackH, DIM);
  int thumbH = max(10, trackH * vis / total);
  int thumbY = trackTop + (trackH - thumbH) * start / max(1, total - vis);
  gfx->fillRect(122, thumbY, 3, thumbH, AMBER);
}

static void drawCatIcon(int x, int y, int kind, uint16_t col) {
  switch (kind % 9) {
    case 0: gfx->drawCircle(x + 4, y + 4, 4, col); gfx->drawLine(x + 4, y + 4, x + 4, y + 2, col); gfx->drawLine(x + 4, y + 4, x + 6, y + 5, col); break;
    case 1: gfx->fillCircle(x + 2, y + 7, 2, col); gfx->drawFastVLine(x + 4, y + 1, 6, col); gfx->drawFastHLine(x + 4, y + 1, 3, col); break;
    case 2: gfx->fillRect(x + 1, y + 1, 3, 3, col); gfx->fillRect(x + 5, y + 1, 3, 3, col); gfx->fillRect(x + 1, y + 5, 3, 3, col); gfx->fillRect(x + 5, y + 5, 3, 3, col); break;
    case 3: gfx->drawCircle(x + 4, y + 4, 3, col); gfx->drawPixel(x + 7, y + 4, AMBER); break;
    case 4: gfx->drawRect(x + 1, y + 2, 7, 5, col); gfx->fillRect(x + 3, y + 4, 3, 1, col); break;
    case 5: gfx->drawLine(x + 4, y + 8, x + 4, y + 2, col); gfx->drawCircle(x + 4, y + 4, 2, col); gfx->drawCircle(x + 4, y + 4, 4, col); break;
    case 6: gfx->fillTriangle(x + 4, y + 1, x + 1, y + 7, x + 7, y + 7, col); break;
    case 7: gfx->drawRoundRect(x + 2, y + 1, 5, 7, 1, col); break;
    default: gfx->drawCircle(x + 4, y + 4, 2, col); gfx->drawFastHLine(x + 1, y + 4, 6, col); gfx->drawFastVLine(x + 4, y + 1, 6, col); break;
  }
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
  const uint32_t traceMs = 2400, spotMs = 1800, holdMs = 1400, totalMs = traceMs + spotMs + holdMs;
  const int emitterX = 64, emitterY = 122;
  uint32_t t0 = millis();
  char verLine[32]; snprintf(verLine, sizeof(verLine), "ORION WATCH v%s", FW_VERSION);
  while (millis() - t0 < totalMs) {
    uint32_t el = millis() - t0;
    gfx->fillScreen(BG);
    float s1 = 64.0f + sinf(el * 0.0022f) * 46.0f;
    float s2 = 64.0f + cosf(el * 0.0017f + 1.4f) * 44.0f;
    uint16_t beam1 = blend565(AMBER, BG, 55), beam2 = blend565(CYAN, BG, 38);
    gfx->fillTriangle(12, 0, (int)s1 - 18, 128, (int)s1 + 18, 128, beam1);
    gfx->fillTriangle(116, 0, (int)s2 - 16, 128, (int)s2 + 16, 128, beam2);
    if (el < traceMs) {
      float f = (float)el / (float)traceMs * NUM_SEGS;
      int done = (int)f; float frac = f - done;
      for (int i = 0; i < done && i < NUM_SEGS; i++) {
        gfx->drawLine(STROKES[i].x0 + 4, STROKES[i].y0 + 4, STROKES[i].x1 + 4, STROKES[i].y1 + 4, DIM);
        gfx->drawLine(STROKES[i].x0 + 2, STROKES[i].y0 + 2, STROKES[i].x1 + 2, STROKES[i].y1 + 2, MID);
        gfx->drawLine(STROKES[i].x0, STROKES[i].y0, STROKES[i].x1, STROKES[i].y1, BRIGHT);
      }
      if (done < NUM_SEGS) {
        const Seg &s = STROKES[done];
        int tx = s.x0 + (int)((s.x1 - s.x0) * frac), ty = s.y0 + (int)((s.y1 - s.y0) * frac);
        gfx->drawLine(s.x0 + 3, s.y0 + 3, tx + 3, ty + 3, DIM);
        gfx->drawLine(s.x0, s.y0, tx, ty, BRIGHT);
        gfx->drawLine(emitterX - 1, emitterY, tx, ty, WARN);
        gfx->drawLine(emitterX, emitterY, tx, ty, AMBER);
        gfx->drawLine(emitterX + 1, emitterY, tx, ty, WARN);
        gfx->fillCircle(tx, ty, 3, NEON_ORANGE); gfx->drawPixel(tx, ty, WHITE);
      }
    } else {
      uint32_t he = el - traceMs;
      bool inFlicker = he < spotMs;
      uint16_t mainCol = BRIGHT;
      if (inFlicker) {
        uint32_t fl = (he / 65) % 7;
        mainCol = (fl == 0 || fl == 3) ? NEON_ORANGE : (fl == 1 ? WHITE : AMBER);
      }
      for (int i = 0; i < NUM_SEGS; i++) {
        gfx->drawLine(STROKES[i].x0 + 4, STROKES[i].y0 + 4, STROKES[i].x1 + 4, STROKES[i].y1 + 4, DIM);
        gfx->drawLine(STROKES[i].x0 + 2, STROKES[i].y0 + 2, STROKES[i].x1 + 2, STROKES[i].y1 + 2, inFlicker ? PIP_ORANGE : MID);
        gfx->drawLine(STROKES[i].x0, STROKES[i].y0, STROKES[i].x1, STROKES[i].y1, mainCol);
      }
      if (he > 350) { gfx->drawFastHLine(16, 84, 96, MID); centre(92, 1, inFlicker ? NEON_ORANGE : AMBER, verLine); }
    }
    flushGfx(); delay(35);
  }
}

static void menuRow(int y, int h, uint16_t col, const String &txt, bool sel, int iconKind = -1) {
  uint16_t bg = sel ? blend565(PIP_ORANGE, BG, 95) : BG;
  gfx->fillRect(6, y - 2, 114, h, bg);
  if (sel) {
    gfx->drawFastVLine(6, y - 2, h, NEON_ORANGE);
    gfx->drawFastHLine(6, y - 2, 6, NEON_ORANGE);
    gfx->drawFastHLine(6, y - 2 + h - 1, 6, NEON_ORANGE);
  }
  int textX = 14;
  if (iconKind >= 0) { drawCatIcon(9, y - 1, iconKind, sel ? NEON_ORANGE : MID); textX = 22; }
  gfx->setTextSize(1); gfx->setTextColor(col, bg);
  gfx->setCursor(textX, y); gfx->print(txt);
}

static void drawList(const char *title, const char *const *items, int n, int cursor, int y0, int step, bool icons = true) {
  bool entering = cachedMode != mode;
  auto row = [&](int i) { menuRow(y0 + i * step, step - 1, i == cursor ? NEON_ORANGE : BRIGHT, String(items[i]), i == cursor, icons ? i : -1); };
  if (entering) { frame(title); for (int i = 0; i < n; i++) row(i); }
  else if (cursor != cachedCursor) { if (cachedCursor >= 0) row(cachedCursor); row(cursor); }
  cachedCursor = cursor; cachedMode = mode; uiDirty = false;
}

static void rainHud(int y, float v) {
  gfx->fillRect(6, y - 8, 116, 36, BG);
  bool stale = wxAt && millis() - wxAt > 35UL * 60000UL;
  String c = wxCond; c.toLowerCase(); bool has = wxTempC != 999;
  uint16_t main = !has ? DIM : stale ? MID : BRIGHT;
  auto cloud = [&](uint16_t col) {
    gfx->fillCircle(28, y + 6, 7, col); gfx->fillCircle(38, y + 3, 9, col);
    gfx->fillCircle(48, y + 6, 7, col); gfx->fillRect(21, y + 6, 34, 7, col);
  };
  if (has && (c.indexOf("clear") >= 0 || c.indexOf("sun") >= 0)) {
    gfx->fillCircle(38, y + 9, 8, AMBER);
    for (int i = 0; i < 8; i++) { float a = i * 0.785f + animPhase * 0.22f; gfx->drawLine(38 + cosf(a) * 11, y + 9 + sinf(a) * 11, 38 + cosf(a) * 15, y + 9 + sinf(a) * 15, AMBER); }
  } else {
    cloud(main);
    if (has && (c.indexOf("rain") >= 0 || c.indexOf("drizzle") >= 0 || c.indexOf("shower") >= 0))
      for (int i = 0; i < 4; i++) { int dropY = y + 16 + ((int)(animPhase * 2.4f) + i * 2) % 6; gfx->drawLine(25 + i * 9, dropY, 22 + i * 9, dropY + 5, BRIGHT); }
  }
  (void)v;
  if (has) {
    char numBuf[12]; snprintf(numBuf, sizeof(numBuf), "%d", wxTempC);
    gfx->setTextWrap(false); gfx->setTextSize(2); gfx->setTextColor(AMBER, BG);
    gfx->setCursor(64, y); gfx->print(numBuf);
    int16_t x1, y1; uint16_t nw, nh; gfx->getTextBounds(numBuf, 64, y, &x1, &y1, &nw, &nh);
    int degX = 64 + (int)nw + 4; gfx->drawCircle(degX, y + 2, 2, AMBER);
    gfx->setCursor(degX + 5, y + 2); gfx->setTextSize(1); gfx->print("c");
    if (stale) { gfx->setCursor(degX + 13, y + 2); gfx->print("?"); }
  } else {
    gfx->setTextWrap(false); gfx->setTextSize(2); gfx->setTextColor(AMBER, BG);
    gfx->setCursor(64, y); gfx->print("--"); gfx->drawCircle(92, y + 2, 2, AMBER);
    gfx->setCursor(97, y + 2); gfx->setTextSize(1); gfx->print("c");
  }
  if (wxHum >= 0) { char hb[16]; snprintf(hb, sizeof(hb), "HUM:%d%%", wxHum); gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(64, y + 18); gfx->print(hb); }
  else if (wxRain >= 0) { char rb[16]; snprintf(rb, sizeof(rb), "RAIN:%d%%", wxRain); gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(64, y + 18); gfx->print(rb); }
  else if (!isJunkWxLoc(wxLoc)) { gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(64, y + 18); gfx->print(wxLoc.substring(0, 9)); }
}

static void updateChargeTimer(uint32_t now, float vbat) {
  static bool rawCharging = false; static uint32_t rawSince = 0;
  bool raw = (digitalRead(CHRG_IN) == LOW) && (mode != M_LEDTEST) && (mode != M_NAV);
  if (raw != rawCharging) { rawCharging = raw; rawSince = now; }
  bool charging = chargeActive ? (raw || now - rawSince < 800) : (raw && now - rawSince >= 300);
  if (charging && !chargeActive) {
    chargeActive = true; chargeHitNearFull = false; chargeSessionDone = false;
    chargeStartMs = now; chargeFullSinceMs = 0; chargeScreenUntil = now + 4000UL;
    if (screenSleeping) backlight(true);
    if (!chargeDismissed) { mode = M_CHARGE; cachedMode = (Mode)-1; uiDirty = true; }
  }
  if (charging && chargeActive) {
    if (vbat >= 4.05f) chargeHitNearFull = true;
    if (vbat >= 4.15f) {
      if (!chargeFullSinceMs) chargeFullSinceMs = now;
      else if (!chargeSessionDone && (now - chargeFullSinceMs >= 30000UL)) { lastChargeSec = (now - chargeStartMs) / 1000UL; chargeSessionDone = true; }
    } else chargeFullSinceMs = 0;
  }
  if (!charging && chargeActive) {
    if (!chargeSessionDone && chargeHitNearFull && (now - chargeStartMs >= 60000UL)) lastChargeSec = (now - chargeStartMs) / 1000UL;
    chargeActive = false; chargeDismissed = false; chargeHitNearFull = false; chargeFullSinceMs = 0; chargeScreenUntil = 0;
    lastActivity = now; backlight(true);
    if (mode == M_CHARGE) mode = M_WATCH;
    cachedMode = (Mode)-1; uiDirty = true;
  }
  if (mode == M_CHARGE && chargeScreenUntil && now >= chargeScreenUntil && !screenSleeping) {
    chargeScreenUntil = 0; backlight(false);
  }
}
static void formatChargeTime(char *out, size_t len) {
  if (chargeActive) { uint32_t el = (millis() - chargeStartMs) / 1000UL; snprintf(out, len, "CHG: %lum%02lus", (unsigned long)(el / 60), (unsigned long)(el % 60)); }
  else if (lastChargeSec > 0) snprintf(out, len, "CHG: %lum%02lus", (unsigned long)(lastChargeSec / 60), (unsigned long)(lastChargeSec % 60));
  else snprintf(out, len, "CHG: --");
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
  prefs.putBool("vib", vibOn); prefs.putInt("vibS", vibStr); prefs.putInt("bri", brightIdx); prefs.putInt("lbri2", ledBright);
  prefs.putInt("aoff", autoOffIdx); prefs.putInt("aslp", appSleepIdx);
  prefs.putBool("dnd", dndMode); prefs.putBool("h12", use12h);
  prefs.putString("ssid", savedSsid); prefs.putString("pass", savedPass); prefs.putBool("antp", autoNtp);
  prefs.putInt("wcnt", wifiCount);
  for (int i = 0; i < 8; i++) { char k[5]; snprintf(k,5,"ws%d",i); prefs.putString(k, wifiSsids[i]); snprintf(k,5,"wp%d",i); prefs.putString(k, wifiPasses[i]); }
  prefs.putBool("alm_en", alarmOn); prefs.putInt("alm_h", alarmH); prefs.putInt("alm_m", alarmM);
  prefs.putInt("tmr_m", timerSetMin); prefs.putInt("vstr", vibStr); prefs.putUInt("rbest", reactBestMs);
  prefs.end();
}
static void loadPrefs() {
  prefs.begin("dionos", true);
  vibOn = prefs.getBool("vib", true); brightIdx = prefs.getInt("bri2", 3);
  vibStr = prefs.isKey("vibS") ? prefs.getInt("vibS", 2) : (vibOn ? prefs.getInt("vstr", 1) + 1 : 0);
  ledBright = prefs.isKey("lbri2") ? prefs.getInt("lbri2", 3) : prefs.getInt("lbri", 2) + 1;
  autoOffIdx = prefs.getInt("aoff", 2); appSleepIdx = prefs.getInt("aslp", 2);
  dndMode = prefs.getBool("dnd", false); use12h = prefs.getBool("h12", false);
  savedSsid = prefs.getString("ssid", ""); savedPass = prefs.getString("pass", ""); autoNtp = prefs.getBool("antp", true);
  wifiCount = constrain(prefs.getInt("wcnt", 0), 0, 8);
  for (int i = 0; i < 8; i++) { char k[5]; snprintf(k,5,"ws%d",i); wifiSsids[i] = prefs.getString(k, ""); snprintf(k,5,"wp%d",i); wifiPasses[i] = prefs.getString(k, ""); }
  alarmOn = prefs.getBool("alm_en", false); alarmH = prefs.getInt("alm_h", 7); alarmM = prefs.getInt("alm_m", 0);
  timerSetMin = prefs.getInt("tmr_m", 5); reactBestMs = prefs.getUInt("rbest", 9999);
  prefs.end();
  brightIdx = constrain(brightIdx, 0, 3); ledBright = constrain(ledBright, 0, 3); vibStr = constrain(vibStr, 0, 3); vibOn = vibStr > 0;
  autoOffIdx = constrain(autoOffIdx, 0, 3); appSleepIdx = constrain(appSleepIdx, 0, 3);
  alarmH = constrain(alarmH, 0, 23); alarmM = constrain(alarmM, 0, 59); timerSetMin = constrain(timerSetMin, 1, 180);
  timerRemain = (uint32_t)timerSetMin * 60000UL;
  if (!wifiCount && savedSsid.length()) { wifiSsids[0] = savedSsid; wifiPasses[0] = savedPass; wifiCount = 1; }
  if (wifiCount) { savedSsid = wifiSsids[0]; savedPass = wifiPasses[0]; }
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
  if (WiFi.status() == WL_CONNECTED) return true;
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  // Clear any state left by sniff/AP tools, that was blocking STA joins.
  esp_wifi_set_promiscuous(false);
  WiFi.softAPdisconnect(true);
  WiFi.disconnect(false, true);
  WiFi.mode(WIFI_OFF); delay(250);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  delay(150);
  for (int n = 0; n < wifiCount; n++) {
    for (int attempt = 0; attempt < 2; attempt++) {
      rfStatus = "JOIN " + wifiSsids[n].substring(0, 12);
      WiFi.disconnect(false, true); delay(200);
      WiFi.begin(wifiSsids[n].c_str(), wifiPasses[n].c_str());
      uint32_t t0 = millis(); wl_status_t st = WiFi.status();
      while (st != WL_CONNECTED && millis() - t0 < 15000) {
        delay(200); feedLoopWDT(); st = WiFi.status();
        if (st == WL_CONNECT_FAILED || st == WL_NO_SSID_AVAIL) break;
      }
      if (st == WL_CONNECTED) {
        wifiBlueUntil = millis() + 60000UL;
        rfStatus = "WIFI OK " + WiFi.localIP().toString();
        if (n) rememberWifi(wifiSsids[n], wifiPasses[n]);
        return true;
      }
      rfStatus = st == WL_NO_SSID_AVAIL ? "SSID NOT SEEN" :
                 st == WL_CONNECT_FAILED ? "WIFI AUTH FAIL" : "WIFI TIMEOUT";
      delay(400);
    }
  }
  radioOff(); return false;
}
static void sortScans() {
  std::sort(scans.begin(), scans.end(), [](const Scan &a, const Scan &b) { return a.rssi > b.rssi; });
  if (!scans.empty() && !dndMode) meterLedsDigital(constrain((scans[0].rssi + 90) / 12, 0, 4));
}

static void runWifiScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfDetailActive = false; rfStatus = "SCANNING 2.4G...";
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  WiFi.scanNetworks(true, true);
  uint32_t t0 = millis();
  int n = WIFI_SCAN_RUNNING;
  while ((n = WiFi.scanComplete()) == WIFI_SCAN_RUNNING) {
    uint32_t el = millis() - t0;
    int pct = (int)constrain(10 + (el * 75UL) / 3200UL, 10, 85);
    drawScanProgress("WIFI SCAN", "SWEEPING 2.4G...", pct);
    delay(60);
  }
  lastWifi = max(n, 0);
  drawScanProgress("WIFI SCAN", "PARSING APS...", 92);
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

static void ingestBleResults(const NimBLEScanResults &r) {
  lastBle = r.getCount();
  scans.clear();
  for (int i = 0; i < lastBle; i++) {
    const NimBLEAdvertisedDevice *d = r.getDevice(i);
    String name = d->getName().c_str();
    if (!name.length()) name = d->getAddress().toString().c_str();
    scans.push_back({name.substring(0, 12), name, d->getRSSI(), 0, d->getAddress().toString().c_str(), 0});
  }
  sortScans();
  if ((int)scans.size() > 12) scans.resize(12);
}

static void serviceBleRadar(uint32_t now) {
  if (!bleInit || mode != M_RF_RUN || rfCur != 2 || screenSleeping) return;
  NimBLEScan *scan = NimBLEDevice::getScan();
  if (!radarScanRunning && !scan->isScanning() && (now - lastRadarScanAt >= 2600UL)) {
    lastRadarScanAt = now; radarScanRunning = true; scan->setActiveScan(true);
    if (!scan->start(1200, [](NimBLEScanResults r) {
      ingestBleResults(r);
      NimBLEDevice::getScan()->clearResults();
      radarScanRunning = false;
    }, false)) radarScanRunning = false;
  }
}

static void runBleScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfDetailActive = false; rfStatus = "BLE SWEEP...";
  if (!bleInit) return;
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(true);
  uint32_t t0 = millis();
  scan->start(2500, [](NimBLEScanResults r) {
    ingestBleResults(r);
    NimBLEDevice::getScan()->clearResults();
    radarScanRunning = false;
  }, false);
  radarScanRunning = true;
  while (scan->isScanning()) {
    uint32_t el = millis() - t0;
    int pct = (int)constrain(12 + (el * 78UL) / 2500UL, 12, 90);
    drawScanProgress("BLE SCAN", "SWEEPING BLE...", pct);
    delay(60);
  }
  rfStatus = String("BLE: ") + lastBle + " DEVS";
  drawScanProgress("BLE SCAN", rfStatus.c_str(), 100);
  pulseVibro(45); uiDirty = true;
}

static void runChannelScan() {
  vibroStop(); scans.clear(); memset(chanCount, 0, sizeof(chanCount)); rfDetailActive = false; rfStatus = "CHAN SWEEP...";
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  WiFi.scanNetworks(true, true);
  uint32_t t0 = millis();
  int n = WIFI_SCAN_RUNNING;
  while ((n = WiFi.scanComplete()) == WIFI_SCAN_RUNNING) {
    uint32_t el = millis() - t0;
    int pct = (int)constrain(12 + (el * 78UL) / 3200UL, 12, 90);
    drawScanProgress("CHAN GRAPH", "SCANNING 1-13...", pct);
    delay(60);
  }
  lastWifi = max(n, 0);
  for (int i = 0; i < n; i++) { int ch = WiFi.channel(i); if (ch >= 1 && ch <= 13) chanCount[ch]++; }
  WiFi.scanDelete(); radioOff();
  rfStatus = String("APS: ") + lastWifi;
  drawScanProgress("CHAN GRAPH", rfStatus.c_str(), 100);
  pulseVibro(45); uiDirty = true;
}

static void runGitHubOta() {
  if (otaBusy) return;
  otaBusy = true; vibroStop();
  String curVer = dionosNormalizeVer(OTA_CFG.fwVersion);
  otaPct = 10; otaStatus = "JOINING WIFI..."; uiDirty = true; render(millis()); flushGfx();
  if (!joinWifi()) { otaStatus = "WIFI FAIL"; otaPct = -1; otaBusy = false; uiDirty = true; return; }
  NetworkClientSecure client; client.setInsecure();
  otaPct = 25; otaStatus = "CHECKING GH..."; render(millis()); flushGfx();
  String newVer = dionosNormalizeVer(dionosFetchLatestTag(client, OTA_CFG.latestApi));
  if (!newVer.length()) { radioOff(); otaStatus = "TAG CHECK FAIL"; otaPct = -1; otaBusy = false; uiDirty = true; return; }
  if (newVer == curVer) {
    radioOff(); otaPct = 100;
    frame("OTA UPDATE"); centre(34, 1, BRIGHT, "LATEST INSTALLED");
    centre(52, 3, AMBER, String("v") + curVer); centre(96, 1, MID, "ANY BUTTON: BACK"); flushGfx();
    while (digitalRead(LEVER_PUSH) == HIGH || digitalRead(BTN_BACK) == HIGH) delay(20);
    while (digitalRead(LEVER_PUSH) == LOW && digitalRead(BTN_BACK) == LOW && digitalRead(LEVER_L) == LOW && digitalRead(LEVER_R) == LOW) delay(20);
    otaStatus = "CLK: CHECK GH"; otaPct = -1; otaBusy = false; mode = M_OPTIONS; cachedMode = (Mode)-1; uiDirty = true; return;
  }
  { // ask before installing
    bool yes = false; uint32_t t0 = millis();
    while (digitalRead(LEVER_PUSH) == HIGH) delay(20);
    while (millis() - t0 < 60000UL) { feedLoopWDT();
      frame("OTA UPDATE"); centre(28, 1, BRIGHT, String("NEW: v") + newVer);
      centre(42, 1, MID, String("NOW: v") + curVer); centre(58, 1, AMBER, "INSTALL IT?");
      gfx->drawRect(16, 76, 42, 20, yes ? BRIGHT : MID); gfx->setTextSize(1); gfx->setTextColor(yes ? BRIGHT : MID); gfx->setCursor(28, 82); gfx->print("YES");
      gfx->drawRect(70, 76, 42, 20, !yes ? BRIGHT : MID); gfx->setTextColor(!yes ? BRIGHT : MID); gfx->setCursor(85, 82); gfx->print("NO");
      centre(108, 1, MID, "L/R:SEL CLK:OK"); flushGfx();
      if (btnEdgePin(LEVER_L) || btnEdgePin(LEVER_R)) { yes = !yes; pulseVibro(20); }
      if (btnEdgePin(BTN_BACK)) yes = false, t0 = 0;
      if (btnEdgePin(LEVER_PUSH) || !t0) break;
      delay(40);
    }
    if (!yes) { radioOff(); otaStatus = "CLK: CHECK GH"; otaPct = -1; otaBusy = false; mode = M_OPTIONS; cachedMode = (Mode)-1; uiDirty = true; return; }
  }
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS); httpUpdate.rebootOnUpdate(true);
  httpUpdate.onProgress([&](int cur, int total) {
    otaPct = total > 0 ? (cur * 100) / total : 0;
    otaStatus = String("DL v") + newVer + " " + otaPct + "%";
    render(millis()); flushGfx();
  });
  t_httpUpdate_return ret = httpUpdate.update(client, OTA_CFG.binUrl);
  radioOff();
  if (ret == HTTP_UPDATE_FAILED) { otaStatus = "ERR " + String(httpUpdate.getLastError()); otaPct = -1; pulseVibro(150); }
  else if (ret == HTTP_UPDATE_NO_UPDATES) { otaStatus = "NO UPDATE"; }
  else { otaStatus = "REBOOTING..."; otaPct = 100; }
  otaBusy = false; uiDirty = true;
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

static void runGatewayPorts() {
  vibroStop(); scans.clear(); gatewayStr = ""; rfStatus = "JOINING WIFI..."; uiDirty = true;
  drawScanProgress("GW PORTS", "JOINING WIFI...", 10); if (!joinWifi()) { uiDirty = true; return; }
  IPAddress gw = WiFi.gatewayIP(); gatewayStr = gw.toString();
  static const int PORTS[] = {53,80,443,22,23,8080,8443,1900,5000,7547};
  static const char *NAMES[] = {"DNS","HTTP","HTTPS","SSH","TELNET","HTTP-ALT","HTTPS-ALT","UPNP","UPNP-ALT","TR069"};
  for (int i = 0; i < 10; i++) {
    drawScanProgress("GW PORTS", NAMES[i], 15 + (i * 80) / 10);
    WiFiClient c; if (c.connect(gw, PORTS[i], 350)) { scans.push_back({String(PORTS[i]) + " " + NAMES[i], String(PORTS[i]), 0, 0}); c.stop(); } delay(20);
  }
  radioOff(); rfStatus = String("OPEN: ") + (int)scans.size() + " PORTS"; drawScanProgress("GW PORTS", rfStatus.c_str(), 100); pulseVibro(45); uiDirty = true;
}
static void runTrackerScan() {
  vibroStop(); scans.clear(); rfListCur = 0; rfStatus = "TRACKER SWEEP..."; if (!bleInit) return;
  drawScanProgress("TRACKERS", "SWEEPING 4S...", 15);
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(true); NimBLEScanResults r = scan->getResults(4000, false);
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
  String mac = gatewayMac(), gw = WiFi.gatewayIP().toString(); radioOff();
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
  if (!beaconOn) {
    if (bleInit) { NimBLEAdvertising *adv = NimBLEDevice::getAdvertising(); adv->stop();
      NimBLEAdvertisementData d; d.setFlags(0x06); d.setName("I'M WATCHING YOU");
      d.setManufacturerData(std::string("\xFF\xFF") + "DIONOS");
      adv->setAdvertisementData(d);
      NimBLEAdvertisementData sr; sr.setName("I'M WATCHING YOU"); adv->setScanResponseData(sr);
      adv->setMinInterval(160); adv->setMaxInterval(160); adv->start(); }
    beaconOn = true; rfStatus = "!! BROADCASTING !!";
    scans.push_back({"I'M WATCHING", "I'M WATCHING YOU", 0, 0});
    scans.push_back({"VISIBLE IN BLE", "SCAN WITH NRF CONNECT", 0, 0});
  } else { if (bleInit) { NimBLEAdvertising *adv = NimBLEDevice::getAdvertising(); adv->stop(); NimBLEAdvertisementData d; d.setName(DEVICE_NAME); d.addServiceUUID(NimBLEUUID(SVC_UUID)); adv->setAdvertisementData(d); NimBLEAdvertisementData sr; sr.setName(DEVICE_NAME); adv->setScanResponseData(sr); adv->start(); } beaconOn = false; rfStatus = "BEACON OFF"; }
  rfListCur = 0; pulseVibro(60); uiDirty = true;
}
static void runPing() {
  scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true; drawScanProgress("PING GW", "JOINING WIFI...", 10);
  if (!joinWifi()) { uiDirty = true; return; }
  IPAddress gw = WiFi.gatewayIP(); gatewayStr = gw.toString(); int ok = 0; long mn = 99999, mx = 0, sum = 0;
  for (int i = 0; i < 10; i++) {
    WiFiClient c; uint32_t t0 = millis(); if (c.connect(gw, 80, 1000)) { long dt = millis() - t0; ok++; sum += dt; mn = min(mn, dt); mx = max(mx, dt); c.stop(); } delay(100);
  }
  radioOff(); char b[32]; if (ok) snprintf(b, sizeof(b), "MIN%ld AVG%ld MAX%ld", mn, sum / ok, mx); else snprintf(b, sizeof(b), "NO REPLIES");
  scans.push_back({String(b).substring(0, 12), b, 0, 0}); rfListCur = 0; rfStatus = String("PING ") + gatewayStr; drawScanProgress("PING GW", rfStatus.c_str(), 100); pulseVibro(60); uiDirty = true;
}
static const char *DNS_HOSTS[] = {"google.com","bbc.co.uk","github.com","example.com"};
static void runDnsPick() { scans.clear(); for (auto *h : DNS_HOSTS) scans.push_back({String(h).substring(0, 12), h, 0, 0}); rfListCur = 0; rfStatus = "PICK HOST, CLICK"; uiDirty = true; }
static void runFinderPick() { finderStage = false; runBleScan(); rfStatus = bleConn ? "PHONE HIDDEN: LINKED" : "PICK DEVICE, CLICK"; }
static void runMdns() {
  scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true; drawScanProgress("MDNS BROWSE", "JOINING WIFI...", 15);
  if (!joinWifi()) { uiDirty = true; return; }
  MDNS.begin("orion"); const char *svcs[][2] = {{"http","tcp"},{"https","tcp"},{"ssh","tcp"}};
  for (int k = 0; k < 3; k++) { int n = MDNS.queryService(svcs[k][0], svcs[k][1]); for (int i = 0; i < n && (int)scans.size() < 15; i++) scans.push_back({String(MDNS.hostname(i)).substring(0, 12), MDNS.hostname(i), 0, MDNS.port(i)}); }
  MDNS.end(); radioOff(); rfListCur = 0; rfStatus = String("SERVICES: ") + (int)scans.size(); drawScanProgress("MDNS BROWSE", rfStatus.c_str(), 100); pulseVibro(60); uiDirty = true;
}
static void runIbeacon() {
  scans.clear(); rfListCur = 0; if (!bleInit) return; drawScanProgress("IBEACON", "SWEEPING 4S...", 20);
  NimBLEScan *scan = NimBLEDevice::getScan(); scan->setActiveScan(false); NimBLEScanResults r = scan->getResults(4000, false);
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
  for (int i = 0; i < 3; i++) { chanFrames = 0; esp_wifi_set_channel(chans[i], WIFI_SECOND_CHAN_NONE); for (int w = 0; w < 30; w++) { delay(100); feedLoopWDT(); } chanCount[chans[i]] = chanFrames; }
  esp_wifi_set_promiscuous(false); radioOff(); rfStatus = "FRAMES PER 3S"; drawScanProgress("CHAN BUSY", rfStatus.c_str(), 100); pulseVibro(60); uiDirty = true;
}
static void runCaptive() {
  scans.clear(); rfStatus = "JOINING WIFI..."; uiDirty = true; drawScanProgress("CAPTIVE?", "JOINING WIFI...", 20);
  if (!joinWifi()) { uiDirty = true; return; }
  WiFiClient c; String resp;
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
  int openN = 0, wepN = 0, wpaN = 0, wpa2N = 0;
  for (int i = 0; i < n; i++) { wifi_auth_mode_t e = WiFi.encryptionType(i); if (e == WIFI_AUTH_OPEN) openN++; else if (e == WIFI_AUTH_WEP) wepN++; else if (e == WIFI_AUTH_WPA_PSK) wpaN++; else wpa2N++; }
  WiFi.scanDelete(); radioOff();
  scans.push_back({String("OPEN:") + openN, "OPEN", openN, 0}); scans.push_back({String("WEP:") + wepN, "WEP", wepN, 0});
  scans.push_back({String("WPA:") + wpaN, "WPA", wpaN, 0}); scans.push_back({String("WPA2:") + wpa2N, "WPA2+", wpa2N, 0});
  rfStatus = String("AUDITED: ") + max(n, 0); drawScanProgress("AP AUDIT", rfStatus.c_str(), 100); pulseVibro(50); uiDirty = true;
}
static void runRfSummary() {
  scans.clear(); rfListCur = 0;
  scans.push_back({String("AP:") + lastWifi, "WIFI APS", lastWifi, 0});
  scans.push_back({String("BLE:") + lastBle, "BLE DEVS", lastBle, 0});
  scans.push_back({String("WRD:") + wardriveTotal, "WARDRIVE", wardriveTotal, 0});
  scans.push_back({String("DEA:") + deauthCount, "DEAUTH", deauthCount, 0});
  rfStatus = wifiCloneActive ? ("CLONE:" + selectedSSID.substring(0, 8)) : "SESSION AUDIT"; uiDirty = true;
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
  rfHoverCur = -1; rfDetailActive = false; mode = M_RF_RUN; rfCur = id;
  static const bool WIFI_HEAVY[28] = {1,0,0,1,1,0,1,1,1,0,1,1,1,1,0,1,1,0,1,0,1,1,0,1,1,1,1,1};
  if (id >= 0 && id < 28 && WIFI_HEAVY[id] && digitalRead(CHRG_IN) != LOW && battPct(battVolts()) <= 10) {
    rfStatus = "LOW BAT: WIFI OFF"; pulseVibro(80); return;
  }
  if (id == 0) runWifiScan(); else if (id == 1) runBleScan(); else if (id == 2) { lastRadarScanAt = 0; if (scans.empty()) runBleScan(); }
  else if (id == 3) runChannelScan(); else if (id == 4) runGatewayPorts(); else if (id == 5) runTrackerScan();
  else if (id == 6) runDeauthWatch(); else if (id == 7) runWardrive(); else if (id == 8) runHandshake();
  else if (id == 9) runGattPick(); else if (id == 10 || id == 26) runRogueAp(); else if (id == 11) runArpWatch();
  else if (id == 12) runBanners(); else if (id == 13) runProbeSniff(); else if (id == 14) runBeacon();
  else if (id == 15) runPing(); else if (id == 16) runDnsPick(); else if (id == 17) runFinderPick();
  else if (id == 18) runMdns(); else if (id == 19) runIbeacon(); else if (id == 20) runChanBusy();
  else if (id == 21) runCaptive(); else if (id == 22) runRfSummary(); else if (id == 23) runLanHosts();
  else if (id == 24) runWolDiscover(); else if (id == 25) runApAudit(); else if (id == 27) runWiFiClone();
}
static void openAppById(int id) {
  static const Mode adest[] = {
    M_CALC,M_SUBNET,M_HEX,M_FLASH,M_QR,M_POMO,M_AGENDA,M_CAMERA,M_BATGRAPH,M_TOTP,M_PASSGEN,
    M_DICE,M_METRO,M_MORSE,M_MOON,M_NAV,M_LEDTEST,M_UNIT,M_RESIST,M_SIMON,M_BREATH,
    M_REACT,M_SOS,M_COIN,M_POLICE
  };
  if (id == 3 || id == 22) { if (blTimer) esp_timer_stop(blTimer); pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, LOW); }
  if (id == 16 || id == 22) ledsPwmInit();
  if (id == 4) qrSetupMode = false;
  if (id == 20) breathStart = 0;
  if (id == 19) { simonPhase = 0; simonLit = -1; }
  if (id == 21) reactState = 0;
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
    while (millis() - t0 < 12000) { feedLoopWDT(); if (esp_sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED && time(nullptr) >= 1735689600) { rfStatus = writeRtc(time(nullptr)) ? "NTP+RTC SYNCED" : "NTP OK (NO RTC)"; timeSynced = ok = true; break; } delay(250); }
    esp_sntp_stop(); if (!ok) rfStatus = "NTP TIMEOUT"; radioOff();
  }
  if (show) { frame("WIFI NTP SYNC"); centre(54, 1, ok ? BRIGHT : WARN, rfStatus); flushGfx(); pulseVibro(ok ? 60 : 120); delay(900); }
  uiDirty = true; return ok;
}
static void pushAlert(const String &title, const String &body) {
  if (!dndMode) ledNotifyUntil = millis() + 4000;
  alerts[2] = alerts[1]; alerts[1] = alerts[0]; alerts[0] = {title.length() ? title : "ALERT", body};
  alertViewCur = 0; alertAt = millis(); lastScroll = -1; pulseVibro(90);
}
static String jsonField(const String &j, const char *key) {
  String pat = String("\"") + key + "\""; int s = j.indexOf(pat); if (s < 0) return ""; s = j.indexOf(':', s + pat.length()); if (s < 0) return ""; s = j.indexOf('"', s); if (s < 0) return "";
  String out; for (int i = s + 1; i < (int)j.length(); i++) { char c = j[i]; if (c == 92 && i + 1 < (int)j.length()) { out += j[++i]; continue; } if (c == '"') break; out += c; } return out;
}
static float jsonNum(const String &j, const char *key, float dflt) {
  String pat = String("\"") + key + "\""; int s = j.indexOf(pat); if (s < 0) return dflt; s = j.indexOf(':', s + pat.length()); if (s < 0) return dflt; return j.substring(s + 1).toFloat();
}
static void sendGb(const String &msg) {
  if (!bleConn || !txChar) return; String m = msg + "\r\n";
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
    float lat = jsonNum(line, "lat", NAN), lon = jsonNum(line, "lon", NAN);
    if (!isnan(lat) && lat >= -90.0f && lat <= 90.0f) wxLat = lat;
    if (!isnan(lon) && lon >= -180.0f && lon <= 180.0f) wxLon = lon;
    String txt = jsonField(line, "txt"); if (!txt.length()) txt = jsonField(line, "cond"); if (txt.length()) wxCond = txt;
    String loc = jsonField(line, "loc"); wxLoc = isJunkWxLoc(loc) ? "" : loc; wxAt = millis(); uiDirty = true; return;
  }
  if (type == "musicinfo") { musTrack = jsonField(line, "track"); musArtist = jsonField(line, "artist"); uiDirty = true; return; }
  if (type == "musicstate") { musPlaying = jsonField(line, "state") == "play"; uiDirty = true; return; }
  if (type == "nav") {
    navInstr = jsonField(line, "instr"); if (!navInstr.length()) navInstr = jsonField(line, "instruction"); if (!navInstr.length()) navInstr = jsonField(line, "text"); if (!navInstr.length()) navInstr = body;
    navDist = jsonField(line, "distance"); if (!navDist.length()) navDist = jsonField(line, "dist");
    if (!navDist.length()) { float d = jsonNum(line, "distance", -1); if (d >= 0) navDist = String((int)d) + "m"; }
    navEta = jsonField(line, "eta"); navAction = jsonField(line, "action");
    if (!navInstr.length()) navInstr = "TURN UPDATE"; mode = M_NAV; cachedMode = (Mode)-1; wakeTouch(millis()); pulseVibro(70); uiDirty = true; return;
  }
  if (type == "call") { String cmd = jsonField(line, "cmd"); callName = jsonField(line, "name"); if (!callName.length()) callName = jsonField(line, "number"); if (cmd == "incoming") { mode = M_CALL; cachedMode = (Mode)-1; wakeTouch(millis()); pulseVibro(90); } else if (cmd == "end" || cmd == "reject") if (mode == M_CALL) { mode = M_WATCH; cachedMode = (Mode)-1; } uiDirty = true; return; }
  if (!title.length()) title = src; else if (src.length()) body = src + ": " + body;
  if (title.length() || body.length()) {
    alertId = (long)jsonNum(line, "id", 0); alertReply = line.indexOf("\"reply\":true") >= 0; pushAlert(title, body);
    if (looksLikeNavAlert(src, title, body)) {
      navAction = ""; navEta = "";
      int dash = title.indexOf(" - ");
      if (dash > 0) { navDist = title.substring(0, dash); navInstr = title.substring(dash + 3); navEta = body; }
      else { navDist = ""; navInstr = body.length() ? body : title; }
      mode = M_NAV;
    }
    else mode = M_ALERTS;
    cachedMode = (Mode)-1; wakeTouch(millis()); uiDirty = true;
  }
}
class SrvCb : public NimBLEServerCallbacks { void onConnect(NimBLEServer *, NimBLEConnInfo &ci) override { bleConn = true; bleConnHandle = ci.getConnHandle(); bleJustConnected = true; uiDirty = true; } void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override { bleConn = false; uiDirty = true; } };
class RxCb : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue(); rxBytes += v.size(); rxChunks++; String chunk((const char *)v.data(), v.size());
    for (char ch : chunk) { if (ch == ';' || ch == '\n' || ch == '\r') { if (rxBuf.length()) { handleBle(rxBuf); rxBuf = ""; } } else if ((rxBuf += ch).length() > 512) rxBuf = ""; }
    if (rxBuf.startsWith("{") && rxBuf.endsWith("}")) { handleBle(rxBuf); rxBuf = ""; }
  }
};
static void setupBle() {
  NimBLEDevice::init(DEVICE_NAME); NimBLEDevice::setMTU(247); NimBLEServer *srv = NimBLEDevice::createServer(); bleServer = srv; srv->setCallbacks(new SrvCb());
  NimBLEService *svc = srv->createService(SVC_UUID); txChar = svc->createCharacteristic(TX_UUID, NIMBLE_PROPERTY::NOTIFY);
  svc->createCharacteristic(RX_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR)->setCallbacks(new RxCb());
  NimBLEAdvertisementData adv; adv.setName(DEVICE_NAME); adv.addServiceUUID(NimBLEUUID(SVC_UUID));
  NimBLEDevice::getAdvertising()->setAdvertisementData(adv); NimBLEDevice::getAdvertising()->start(); bleInit = true;
}
static void startRinging(uint32_t now, const char *label) { ringing = true; ringingDrawn = false; ringingLabel = label; ringEndAt = now + 15000; nextRingAt = now; wakeTouch(now); pulseVibro(400); vibroOffAt = now + 400; uiDirty = true; }
static void stopRinging() { ringing = false; vibroWrite(false); vibroOffAt = 0; uiDirty = true; }
static void updateClocks(uint32_t now) {
  if (timerRun) { uint32_t d = now - timerLast; if (d >= timerRemain) { timerRemain = 0; timerRun = false; pushAlert("TIMER", "Countdown complete"); startRinging(now, "TIMER DONE"); } else timerRemain -= d; }
  timerLast = now; if (swRun) swElapsed += now - swLast; swLast = now;
  if (pomoRun) { uint32_t d = now - pomoLast; if (d >= pomoRemain) { pomoBreak = !pomoBreak; pomoRemain = (pomoBreak ? 5 : 25) * 60000UL; pulseVibro(90); } else pomoRemain -= d; }
  pomoLast = now;
  if (timeSynced && alarmOn) { time_t s = time(nullptr); struct tm *t = localtime(&s); if (t->tm_year >= 120 && t->tm_hour == alarmH && t->tm_min == alarmM && alarmFiredDay != t->tm_yday) { alarmFiredDay = t->tm_yday; pushAlert("ALARM", "Wake buzz"); startRinging(now, "ALARM"); } }
  if (ringing) { if ((int32_t)(now - ringEndAt) >= 0) stopRinging(); else if ((int32_t)(now - nextRingAt) >= 0) { pulseVibro(400); vibroOffAt = now + 400; nextRingAt = now + 650; } }
}
static void ledUpdate(uint32_t now) {
  static uint32_t last = 0; static int lastState = -1;
  if (now - last < 100) return; last = now;
  bool charging = digitalRead(CHRG_IN) == LOW;
  if (screenSleeping) {
    if (charging) { bool on = (now % 2000) < 1200; int lvl = constrain(battPct(battVolts()) / 25, 0, 4); int st = (on ? 100 : 200) | (ledBright << 4) | (lvl << 8); if (st != lastState) { lastState = st; ledsDetachOff(); if (on) { for (int i = 0; i < lvl; i++) digitalWrite(LED_PINS[i], HIGH); digitalWrite(RGB_PINS[0], LOW); } } }
    else if (lastState != -2) { lastState = -2; ledsDetachOff(); }
    return;
  }
  if (now < ledPreviewUntil) { applyNotifyLeds(true, true, true, true); return; }
  if (mode == M_LEDTEST || mode == M_FLASH || mode == M_SIMON || mode == M_BREATH || mode == M_METRO || mode == M_SOS || mode == M_POLICE) return;
  bool usb = digitalRead(USB_DETECT) == HIGH && battVolts() > 4.10f; int pct = battPct(battVolts());
  bool r = false, g = false, b = false, br = false; uint32_t ph = now % 2000;
  if (!dndMode && (ringing || mode == M_CALL)) { bool on = (now % 500) < 250; r = g = b = br = on; }
  else if (!dndMode && now < ledNotifyUntil) { bool on = (now % 600) < 300; r = b = br = on; }
  else if (mode == M_RF_RUN) { g = b = (now % 800) < 400; br = true; }
  else if (charging) { r = br = ph < 1200; }
  else if (usb) { b = true; }
  else if (pct > 0 && pct <= 15 && (now % 120000) < 10000) { br = ph < 150 || (ph >= 300 && ph < 450); }
  else if (timerRun || pomoRun || metroRun) { r = g = b = br = (now % 1000) < 120; }
  else if (musPlaying) { b = br = ph < 1000; }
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
static void statIcons() {
  struct Ico { int kind; uint16_t col; }; Ico list[8]; int n = 0;
  if (bleConn) list[n++] = {0, CYAN}; else if (bleInit) list[n++] = {0, MID};
  bool wifiLive = WiFi.status() == WL_CONNECTED || wifiCloneActive;
  bool wifiRecent = !wifiLive && wifiBlueUntil && (int32_t)(millis() - wifiBlueUntil) < 0;
  if (wifiLive || wifiRecent) list[n++] = {1, CYAN}; else if (wifiCount) list[n++] = {1, DIM};
  if (dndMode) list[n++] = {2, WARN}; else if (alarmOn) list[n++] = {2, AMBER};
  if (timerRun) list[n++] = {3, CYAN}; if (vibOn && !dndMode) list[n++] = {4, AMBER};
  if (digitalRead(CHRG_IN) == LOW) list[n++] = {5, AMBER}; if (musPlaying) list[n++] = {6, CYAN};
  gfx->fillRect(6, 107, 68, 16, BG); int x0 = 10;
  for (int i = 0; i < n && i < 5; i++) {
    int x = x0 + i * 13, y = 115; uint16_t c = list[i].col;
    switch (list[i].kind) {
      case 0: gfx->drawLine(x, y - 5, x, y + 5, c); gfx->drawLine(x, y - 5, x + 3, y - 2, c); gfx->drawLine(x + 3, y - 2, x - 2, y + 2, c); gfx->drawLine(x, y + 5, x + 3, y + 2, c); gfx->drawLine(x + 3, y + 2, x - 2, y - 2, c); break;
      case 1: drawWifiFan(x, y, c); break;
      case 2: gfx->fillCircle(x, y - 2, 3, c); gfx->fillRect(x - 4, y - 2, 9, 3, c); gfx->fillCircle(x, y + 4, 1, c); break;
      case 3: gfx->drawCircle(x, y, 5, c); gfx->drawLine(x, y, x, y - 3, c); gfx->drawLine(x, y, x + 2, y + 1, c); break;
      case 4: gfx->drawRect(x - 2, y - 4, 4, 8, c); gfx->drawFastVLine(x - 5, y - 2, 4, c); gfx->drawFastVLine(x + 5, y - 2, 4, c); break;
      case 5: gfx->fillTriangle(x + 2, y - 6, x - 3, y + 1, x, y + 1, c); gfx->fillTriangle(x, y, x + 3, y, x - 2, y + 6, c); break;
      case 6: gfx->fillCircle(x - 2, y + 3, 2, c); gfx->drawFastVLine(x, y - 5, 8, c); gfx->drawFastHLine(x, y - 5, 4, c); break;
    }
  }
}
static void battCorner(int pct) {
  bool charging = digitalRead(CHRG_IN) == LOW;
  uint16_t c = charging ? AMBER : pct <= 15 ? WARN : pct <= 30 ? AMBER : BRIGHT;
  gfx->fillRect(74, 107, 48, 16, BG); gfx->drawRect(76, 111, 16, 9, c); gfx->fillRect(92, 113, 2, 5, c);
  int w = constrain(pct * 14 / 100, pct > 0 ? 1 : 0, 14); if (w) gfx->fillRect(77, 112, w, 7, c);
  char b[8]; snprintf(b, sizeof(b), "%d%%", pct); gfx->setTextSize(1); gfx->setTextColor(c, BG); gfx->setCursor(96, 112); gfx->print(b);
}
static void drawDieFace(int cx, int cy, int sz, int val, uint16_t col) {
  int x = cx - sz/2, y = cy - sz/2;
  gfx->fillRoundRect(x+2, y+3, sz, sz, 5, DIM);
  gfx->fillRoundRect(x, y, sz, sz, 5, BG);
  gfx->drawRoundRect(x, y, sz, sz, 5, col);
  gfx->drawRoundRect(x+2, y+2, sz-4, sz-4, 4, MID);
  int o = sz/4, r = max(2, sz/10);
  auto pip=[&](int dx,int dy){ gfx->fillCircle(cx+dx, cy+dy, r, col); };
  if (val==1||val==3||val==5) pip(0,0);
  if (val>1) { pip(-o,-o); pip(o,o); }
  if (val>3) { pip(o,-o); pip(-o,o); }
  if (val==6) { pip(-o,0); pip(o,0); }
}
static void drawCoinFace(int cx, int cy, int rx, int ry, bool heads, uint16_t col) {
  gfx->fillEllipse(cx, 96, 26, 5, DIM); // shadow
  int edge = rx < 14 ? 5 : 3;
  for (int i = edge; i >= 1; i--) { gfx->fillEllipse(cx + i, cy + i / 2, max(3, rx), ry, MID); }
  gfx->fillEllipse(cx, cy, max(3, rx), ry, BG);
  gfx->drawEllipse(cx, cy, max(3, rx), ry, col);
  if (rx > 7) gfx->drawEllipse(cx, cy, rx - 4, ry - 4, AMBER);
  if (rx > 11) {
    if (heads) { // star
      for (int i = 0; i < 5; i++) { float a = -1.5708f + i * 2.5133f, a2 = a + 1.2566f;
        gfx->drawLine(cx + cosf(a) * 13, cy + sinf(a) * 13, cx + cosf(a2) * 13, cy + sinf(a2) * 13, col); }
    } else { gfx->drawCircle(cx, cy, 11, col); centre(cy - 7, 2, col, "1"); }
  } else if (rx > 5) gfx->drawFastVLine(cx, cy - ry + 5, (ry - 5) * 2, AMBER);
}
static void segDigit(int x, int y, int w, int h, int d, uint16_t ink, uint16_t ghost) {
  static const uint8_t SEG[10] = {0x3F,0x06,0x5B,0x4F,0x66,0x6D,0x7D,0x07,0x7F,0x6F};
  int t = max(2, w / 5), hh = h / 2;
  auto H = [&](int yy, bool on) { gfx->fillRect(x + 1, yy, w - 2, t, on ? ink : ghost); };
  auto V = [&](int xx, int yy, bool on) { gfx->fillRect(xx, yy + 1, t, hh - 2, on ? ink : ghost); };
  uint8_t m = (d >= 0 && d <= 9) ? SEG[d] : 0;
  H(y, m & 1); V(x + w - t, y, m & 2); V(x + w - t, y + hh, m & 4);
  H(y + h - t, m & 8); V(x, y + hh, m & 16); V(x, y, m & 32); H(y + hh - t / 2, m & 64);
}
static void segSlant(int x, int y, int w, int h, int d, uint16_t ink, uint16_t ghost) {
  static const uint8_t SEG[10] = {0x3F,0x06,0x5B,0x4F,0x66,0x6D,0x7D,0x07,0x7F,0x6F};
  int t = max(2, w / 5), hh = h / 2; uint8_t m = SEG[constrain(d, 0, 9)];
  auto H = [&](int yy, bool on) { int sk = (y + h - yy) / 7; gfx->fillRect(x + 1 + sk, yy, w - 2, t, on ? ink : ghost); };
  auto V = [&](int xx, int yy, bool on) { for (int r = 0; r < hh - 2; r++) { int sk = (y + h - yy - r) / 7;
    gfx->fillRect(xx + sk, yy + 1 + r, t, 1, on ? ink : ghost); } };
  H(y, m & 1); V(x + w - t, y, m & 2); V(x + w - t, y + hh, m & 4);
  H(y + h - t, m & 8); V(x, y + hh, m & 16); V(x, y, m & 32); H(y + hh - t / 2, m & 64);
}
static void drawWatch(struct tm *t, float vbat, uint32_t now) {
  static uint32_t lastDraw = 0;
  bool full = uiDirty || cachedMode != M_WATCH;
  if (!full && now - lastDraw < 60) return;
  lastDraw = now; if (full) modeEnterAt = now;
  bool ok = t && t->tm_year >= 70;
  int hr = ok ? t->tm_hour : 0, mn = ok ? t->tm_min : 0, sc = ok ? t->tm_sec : 0;
  static const char *DAYS[] = {"SUN","MON","TUE","WED","THU","FRI","SAT"};
  static const char *MONS[] = {"JAN","FEB","MAR","APR","MAY","JUN","JUL","AUG","SEP","OCT","NOV","DEC"};
  int pct = battPct(vbat);
  gfx->fillScreen(BG);
  // faint frame, amber corner ticks
  gfx->drawRect(3, 3, 122, 122, DIM);
  const int cx4[4] = {3, 124, 3, 124}, cy4[4] = {3, 3, 124, 124};
  for (int i = 0; i < 4; i++) {
    int dx = cx4[i] < 64 ? 1 : -1, dy = cy4[i] < 64 ? 1 : -1;
    gfx->drawFastHLine(dx > 0 ? cx4[i] : cx4[i] - 9, cy4[i], 10, AMBER);
    gfx->drawFastVLine(cx4[i], dy > 0 ? cy4[i] : cy4[i] - 9, 10, AMBER);
  }
  // connection icons: bluetooth left, phone + wifi right (dim = off)
  uint16_t btCol = bleConn ? BRIGHT : DIM;
  gfx->drawFastVLine(12, 6, 15, btCol);
  gfx->drawLine(12, 6, 18, 9, btCol); gfx->drawLine(18, 9, 12, 13, btCol);
  gfx->drawLine(12, 13, 18, 17, btCol); gfx->drawLine(18, 17, 12, 20, btCol);
  gfx->drawLine(9, 9, 15, 17, btCol); gfx->drawLine(9, 17, 15, 9, btCol);
  gfx->drawRect(102, 5, 8, 14, btCol); gfx->drawPixel(105, 16, btCol);
  uint16_t wfCol = (WiFi.status() == WL_CONNECTED) ? BRIGHT : DIM;
  for (int r = 3; r <= 9; r += 3) {
    gfx->drawLine(119 - r, 16 - r / 2, 119, 16 - r, wfCol);
    gfx->drawLine(119, 16 - r, 119 + r, 16 - r / 2, wfCol);
  }
  gfx->fillRect(118, 15, 2, 2, wfCol);
  // day/date centred over the time
  char db[24]; snprintf(db, sizeof(db), "%s %02d %s", DAYS[ok ? t->tm_wday % 7 : 0],
                         ok ? t->tm_mday : 1, MONS[ok ? t->tm_mon % 12 : 0]);
  centre(8, 1, MID, db);
  int dh = use12h ? (hr % 12 ? hr % 12 : 12) : hr;
  segDigit(14, 26, 21, 40, dh / 10, BRIGHT, DIM);
  segDigit(39, 26, 21, 40, dh % 10, BRIGHT, DIM);
  if ((now / 500) % 2) { gfx->fillRect(62, 38, 4, 4, AMBER); gfx->fillRect(62, 52, 4, 4, AMBER); }
  segDigit(69, 26, 21, 40, mn / 10, BRIGHT, DIM);
  segDigit(94, 26, 21, 40, mn % 10, BRIGHT, DIM);
  for (int x = 14; x < 115; x += 10) gfx->drawFastHLine(x, 69, 5, DIM);
  // ECG link waveform: spike travels once a second, flat amber if link lost
  const int cy = 80;
  gfx->drawFastHLine(12, cy, 105, DIM);
  if (bleConn) {
    float head = (now % 1000) / 1000.0f;
    int px = 12, py = cy;
    for (int x = 12; x <= 116; x++) {
      float u = (x - 12) / 104.0f, ph = u - head; if (ph < 0) ph += 1.0f;
      float off = -8.0f * expf(-(ph * ph) / 0.0006f) + 3.0f * expf(-((ph - 0.06f) * (ph - 0.06f)) / 0.001f)
                  - 2.0f * expf(-((ph - 0.93f) * (ph - 0.93f)) / 0.002f);
      int y = cy + (int)lroundf(off);
      if (x > 12) gfx->drawLine(px, py, x, y, BRIGHT);
      px = x; py = y;
    }
    gfx->fillRect(11 + (int)(head * 104), cy - 9, 3, 3, AMBER);
  } else {
    gfx->drawFastHLine(12, cy, 105, AMBER);
  }
  char sb[8]; snprintf(sb, sizeof(sb), "%02dS", sc);
  gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(104, 86); gfx->print(sb);
  // weather: icon + temp/condition, dimmed with ? when stale, -- when none
  bool hasWx = wxTempC != 999;
  bool staleWx = hasWx && wxAt && (now - wxAt > 35UL * 60000UL);
  String cond = wxCond; cond.toLowerCase();
  uint16_t wxCol = !hasWx ? DIM : staleWx ? MID : BRIGHT;
  if (hasWx && (cond.indexOf("clear") >= 0 || cond.indexOf("sun") >= 0)) {
    gfx->fillCircle(42, 100, 6, staleWx ? MID : AMBER);
    for (int i = 0; i < 8; i++) { float a = i * 0.785f;
      gfx->drawLine(42 + cosf(a) * 8, 100 + sinf(a) * 8, 42 + cosf(a) * 11, 100 + sinf(a) * 11, staleWx ? MID : AMBER); }
  } else {
    gfx->fillCircle(38, 102, 6, wxCol); gfx->fillCircle(45, 99, 7, wxCol);
    gfx->fillRect(34, 102, 17, 6, wxCol);
    if (hasWx && (cond.indexOf("rain") >= 0 || cond.indexOf("drizzle") >= 0 || cond.indexOf("shower") >= 0))
      for (int i = 0; i < 3; i++) gfx->drawLine(37 + i * 6, 110, 35 + i * 6, 114, CYAN);
    else if (hasWx && cond.indexOf("snow") >= 0)
      for (int i = 0; i < 3; i++) gfx->fillRect(36 + i * 6, 111, 2, 2, WHITE);
  }
  char wb[20];
  if (hasWx) { String up = wxCond; up.toUpperCase();
    snprintf(wb, sizeof(wb), "%dC %.5s%s", wxTempC, up.c_str(), staleWx ? "?" : ""); }
  else snprintf(wb, sizeof(wb), "--C");
  gfx->setTextSize(1); gfx->setTextColor(wxCol, BG); gfx->setCursor(56, 97); gfx->print(wb);
  // small battery bar, centred
  uint16_t batCol = pct <= 15 ? WARN : pct <= 30 ? AMBER : BRIGHT;
  gfx->setTextColor(MID, BG); gfx->setCursor(28, 117); gfx->print("BAT");
  gfx->drawRect(44, 116, 32, 5, DIM);
  int bw = constrain(pct, 0, 100) * 30 / 100;
  if (bw > 0) gfx->fillRect(45, 117, bw, 3, batCol);
  gfx->fillRect(76, 117, 2, 3, MID);
  char pb[8]; snprintf(pb, sizeof(pb), "%d%%", pct);
  gfx->setTextColor(MID, BG); gfx->setCursor(82, 117); gfx->print(pb);
  cachedMode = M_WATCH; cachedVolts = vbat; uiDirty = false;
}

static void drawRadar() {
  const int cx = 36, cy = 62, R = 28;
  gfx->drawCircle(cx, cy, 10, DIM); gfx->drawCircle(cx, cy, 19, DIM); gfx->drawCircle(cx, cy, R, MID);
  for (size_t i = 0; i < scans.size() && i < 10; i++) {
    float norm = constrain((scans[i].rssi + 100) / 65.0f, 0.15f, 1.0f);
    float r = (1.0f - norm) * (R - 3), ang = i * 0.628f + 0.3f;
    float da = fabsf(fmodf(ang - radarAngle + 9.42478f, 6.28318f) - 3.14159f);
    uint16_t dotCol = (i == (size_t)rfListCur) ? WHITE : (da < 0.5f ? NEON_ORANGE : (scans[i].rssi > -60 ? AMBER : CYAN));
    int bx = cx + (int)(cosf(ang) * r), by = cy + (int)(sinf(ang) * r);
    if (da < 0.5f) gfx->drawCircle(bx, by, 4, blend565(NEON_ORANGE, BG, 110));
    gfx->fillCircle(bx, by, 2, dotCol);
  }
  for (int i = 7; i >= 1; i--) {
    float a = radarAngle - i * 0.09f;
    gfx->drawLine(cx, cy, cx + (int)(cosf(a) * R), cy + (int)(sinf(a) * R), blend565(CYAN, BG, 28 + (7 - i) * 22));
  }
  gfx->drawLine(cx, cy, cx + (int)(cosf(radarAngle) * R), cy + (int)(sinf(radarAngle) * R), WHITE);
  radarAngle = fmodf(radarAngle + 0.35f, 6.28318f);

  for (int i = 0; i < 4 && i < (int)scans.size(); i++) {
    int y = 26 + i * 16; bool sel = (i == rfListCur);
    if (sel) gfx->fillRoundRect(68, y - 2, 54, 13, 2, blend565(PIP_ORANGE, BG, 95));
    gfx->setTextSize(1); gfx->setTextColor(sel ? NEON_ORANGE : WHITE, sel ? blend565(PIP_ORANGE, BG, 95) : BG);
    gfx->setCursor(70, y); gfx->print(scans[i].label.substring(0, 8));
    gfx->setTextColor(MID, sel ? blend565(PIP_ORANGE, BG, 95) : BG);
    gfx->setCursor(70, y + 7); gfx->print(scans[i].rssi); gfx->print("dB");
  }
  gfx->fillRoundRect(6, 96, 116, 24, 3, DIM); gfx->drawRoundRect(6, 96, 116, 24, 3, AMBER);
  if (!scans.empty()) {
    const Scan &s = scans[constrain(rfListCur, 0, (int)scans.size() - 1)];
    const char *band = s.rssi > -58 ? "NEAR" : (s.rssi > -78 ? "MID" : "FAR");
    gfx->setTextSize(1); gfx->setTextColor(bleConn ? CYAN : AMBER, DIM);
    gfx->setCursor(10, 100); gfx->print(s.full.substring(0, 18));
    gfx->setTextColor(BRIGHT, DIM);
    gfx->setCursor(10, 110); gfx->print(s.rssi); gfx->print("dBm "); gfx->print(band); gfx->print(" #"); gfx->print((int)scans.size());
  } else centre(104, 1, MID, "NO BLE DEVS YET");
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
  if (mode == M_OTA) {
    frame("OTA UPDATE");
    centre(32, 1, MID, String("CUR: v") + FW_VERSION);
    centre(50, 1, AMBER, otaStatus);
    if (otaPct >= 0) {
      gfx->drawRect(14, 72, 100, 12, MID);
      int w = (constrain(otaPct, 0, 100) * 96) / 100;
      if (w > 0) gfx->fillRect(16, 74, w, 8, BRIGHT);
    }
    centre(104, 1, BRIGHT, otaBusy ? "DO NOT UNPLUG" : "CLK:START BACK:EX");
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_WATCH) { drawWatch(t, vbat, now); return; }
  if (mode == M_MENU)  { drawList("MENU", MENU, countOf(MENU), menuCur, 22, 11, true); drawScrollbar(countOf(MENU), 9, 0); return; }
  if (mode == M_CLOCKS){ drawList("CLOCKS", CLOCKS, countOf(CLOCKS), clockCur, 36, 22, true); return; }
  if (mode == M_REPLY) { drawList(alertReply ? "REPLY" : "DISMISS ONLY", REPLIES, countOf(REPLIES), replyCur, 30, 15, false); return; }

  if (mode == M_APP_CAT) {
    drawList("APPS", APP_CATS, 5, appCatCur, 26, 19, true);
    descMarquee(APP_CAT_DESC[appCatCur], now); return;
  }
  if (mode == M_RF_CAT) {
    drawList("RF TOOLS", RF_CATS, 4, rfCatCur, 28, 20, true);
    descMarquee(RF_CAT_DESC[rfCatCur], now); return;
  }

  if (mode == M_CAMERA) {
    frame("CAMERA"); bool flashing = now < camFlashUntil;
    gfx->drawRoundRect(34, 34, 60, 44, 6, flashing ? WHITE : BRIGHT); gfx->fillCircle(64, 56, flashing ? 16 : 12, flashing ? WHITE : BG);
    gfx->drawCircle(64, 56, 12, AMBER); gfx->fillCircle(64, 56, 5, BRIGHT);
    centre(92, 1, bleConn ? AMBER : WARN, bleConn ? (camOpenedAt && now - camOpenedAt < 60000UL ? "CLK: SHUTTER" : "CLK: OPEN CAMERA") : "BLE NOT LINKED"); cachedMode = mode; uiDirty = false; return;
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
  if (mode == M_ALERTS) {
    char hdr[20]; snprintf(hdr, sizeof(hdr), "ALERTS %d/3", alertViewCur + 1);
    frame(hdr);
    int used = wrapText(26, 2, AMBER, alerts[alertViewCur].title);
    wrapText(26 + used * 11 + 6, 6, BRIGHT, alerts[alertViewCur].body);
    centre(112, 1, MID, "L/R:HIST CLK:REPLY"); cachedMode = mode; uiDirty = false; return;
  }

  if (mode == M_POLICE) {
    if (blTimer) esp_timer_stop(blTimer); pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, HIGH);
    gfx->fillScreen(BG);
    uint32_t ph = now % 480; bool red = ph < 240; bool burst = (ph % 120) < 70;
    ledsDetachOff();
    if (burst && red) { for (int p : LED_PINS) digitalWrite(p, HIGH); digitalWrite(RGB_PINS[0], LOW); }
    if (burst && !red) digitalWrite(RGB_PINS[2], LOW);
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_SOS) {
    static const uint16_t SOS_MS[] = {200,200,200,200,200,500, 500,200,500,200,500,500, 200,200,200,200,200,1200};
    static int sIdx = 0; static uint32_t sNext = 0;
    if ((int32_t)(now - sNext) >= 0) { sIdx = (sIdx + 1) % (sosStrobe ? 2 : 18); sNext = now + (sosStrobe ? 90 : SOS_MS[sIdx]); }
    bool lit = (sIdx % 2 == 0);
    gfx->fillScreen(lit ? WHITE : BG);
    centre(44, 3, lit ? BG : WARN, sosStrobe ? "STRB" : "SOS");
    centre(92, 1, lit ? BG : AMBER, "CLK: SOS / STROBE");
    applyNotifyLeds(lit, lit, lit, lit);
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_REACT) {
    frame("REACTION"); char b[28];
    if (reactState == 0) {
      centre(44, 1, BRIGHT, "FASTEST DRAW");
      snprintf(b, sizeof(b), "BEST: %lums", (unsigned long)(reactBestMs < 9999 ? reactBestMs : 0));
      centre(66, 1, AMBER, b); centre(98, 1, MID, "CLK: START TEST");
    } else if (reactState == 1) {
      centre(52, 2, AMBER, "WAIT...");
      if ((int32_t)(now - reactGoAt) >= 0) { reactState = 2; reactGoAt = now; pulseVibro(80, true); }
    } else if (reactState == 2) {
      gfx->fillScreen(PIP_ORANGE); centre(48, 3, BG, "NOW!");
    } else if (reactState == 3) {
      snprintf(b, sizeof(b), "%lums", (unsigned long)reactResultMs); centre(42, 3, BRIGHT, b);
      centre(78, 1, AMBER, reactResultMs < 220 ? "NINJA!" : (reactResultMs < 350 ? "SHARP!" : "SLOW!"));
      centre(102, 1, MID, "CLK: RETRY");
    } else { centre(52, 2, WARN, "EARLY!"); centre(98, 1, MID, "CLK: RETRY"); }
    cachedMode = mode; uiDirty = false; return;
  }

  if (mode == M_APPS) {
    int total = APP_CAT_COUNTS[appCatCur];
    appCatIdx = constrain(appCatIdx, 0, total - 1); appCur = APP_CAT_ITEMS[appCatCur][appCatIdx];
    bool wasDesc = appDescActive;
    if (cachedMode != M_APPS) { appHoverSince = now; appHoverCur = appCur; appDescActive = false; cachedCursor = -1; }
    else if (appCur != appHoverCur) { appHoverCur = appCur; appHoverSince = now; if (appDescActive) appDescActive = false; }
    if (now - appHoverSince < 2000) {
      static int lastStart = -1; int vis = 9, start = constrain(appCatIdx - 4, 0, max(0, total - vis));
      auto drawRow = [&](int i) { int id = APP_CAT_ITEMS[appCatCur][i]; menuRow(23 + (i - start) * 11, 10, i == appCatIdx ? NEON_ORANGE : BRIGHT, String(APPS[id]), i == appCatIdx, id % 9); };
      if (cachedMode != mode) { frame(APP_CATS[appCatCur]); lastStart = -1; cachedCursor = -1; wasDesc = false; }
      if (wasDesc) { gfx->fillRect(5, 21, 118, 100, BG); lastStart = -1; cachedCursor = -1; }
      if (start != lastStart) { gfx->fillRect(5, 21, 118, 100, BG); for (int i = 0; i < vis && start + i < total; i++) drawRow(start + i); lastStart = start; cachedCursor = appCatIdx; }
      else if (appCatIdx != cachedCursor) { if (cachedCursor >= start && cachedCursor < start + vis) drawRow(cachedCursor); drawRow(appCatIdx); cachedCursor = appCatIdx; }
      drawScrollbar(total, vis, start); cachedMode = mode; uiDirty = false; return;
    }
    appDescActive = true; frame(APPS[appCur]); wrapText(30, 6, BRIGHT, APP_DESC[appCur]); centre(112, 1, MID, "L/R:MOVE CLK:OPEN"); cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_QUICK) {
    String ql[6] = { String("BRIGHT: ") + BRIGHT_L[brightIdx], "TORCH",
      String("DND: ") + (dndMode ? "ON" : "OFF"), "FIND PHONE", "RADIOS OFF", "SYS INFO" };
    frame("QUICK");
    for (int i = 0; i < 6; i++) menuRow(28 + i * 15, 13, i == quickCur ? NEON_ORANGE : BRIGHT, ql[i], i == quickCur, i);
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_OPTIONS) {
    String lines[14] = {
      "WIFI SETUP (WATCH)", "WIFI SETUP (PHONE)", String("SAVED WIFI: ") + wifiCount,
      String("AUTO NTP: ") + (autoNtp ? "ON" : "OFF"),
      String("DND: ") + (dndMode ? "ON" : "OFF"), String("CLOCK: ") + (use12h ? "12H" : "24H"),
      String("VIB STR: ") + VIB_STR_L[vibStr],
      String("BACKLIGHT: ") + BRIGHT_L[brightIdx], String("LED BRI: ") + LED_BRIGHT_L[ledBright],
      String("SLEEP: ") + AUTO_OFF_L[autoOffIdx], String("APP SLEEP: ") + APP_SLEEP_L[appSleepIdx],
      "OTA UPDATE", "HARD RESET (HOLD)", "REBOOT WATCH"
    };
    uint32_t key = (autoNtp ? 1U : 0U) | (vibOn ? 2U : 0U) | (dndMode ? 4U : 0U) | (use12h ? 8U : 0U) |
                   ((uint32_t)autoOffIdx << 5) | ((uint32_t)appSleepIdx << 7) | ((uint32_t)vibStr << 20) |
                   ((uint32_t)brightIdx << 24) | ((uint32_t)ledBright << 28);
    static int lastStart = -1; const int total = 14, vis = 7; int start = constrain(optCur - 3, 0, total - vis);
    bool entering = cachedMode != mode;
    if (entering) { frame("OPTIONS"); lastStart = -1; cachedCursor = -1; }
    if (entering || key != cachedStateKey || start != lastStart) {
      gfx->fillRect(5, 21, 118, 100, BG);
      for (int r = 0; r < vis; r++) { int idx = start + r; menuRow(25 + r * 13, 11, idx == 12 ? WARN : idx == optCur ? NEON_ORANGE : BRIGHT, lines[idx], idx == optCur, idx % 9); }
      drawScrollbar(total, vis, start); lastStart = start; cachedCursor = optCur; cachedStateKey = key;
    } else if (optCur != cachedCursor) {
      if (cachedCursor >= start && cachedCursor < start + vis) menuRow(25 + (cachedCursor - start) * 13, 11, cachedCursor == 12 ? WARN : BRIGHT, lines[cachedCursor], false, cachedCursor % 9);
      menuRow(25 + (optCur - start) * 13, 11, optCur == 14 ? WARN : NEON_ORANGE, lines[optCur], true, optCur % 9); cachedCursor = optCur;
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
    int total = RF_CAT_COUNTS[rfCatCur]; rfCatIdx = constrain(rfCatIdx, 0, total - 1); rfCur = RF_CAT_ITEMS[rfCatCur][rfCatIdx];
    bool wasDesc = rfDescActive;
    if (cachedMode != M_RF_MENU) { rfHoverSince = now; rfHoverCur = rfCur; rfDescScroll = -1; rfDescActive = false; cachedCursor = -1; }
    else if (rfCur != rfHoverCur) { rfHoverCur = rfCur; rfHoverSince = now; rfDescScroll = -1; if (rfDescActive) rfDescActive = false; }
    if (now - rfHoverSince < 2000) {
      static int lastStart = -1; int vis = 9, start = constrain(rfCatIdx - 4, 0, max(0, total - vis));
      auto drawRow = [&](int i) { int id = RF_CAT_ITEMS[rfCatCur][i]; menuRow(23 + (i - start) * 11, 10, i == rfCatIdx ? NEON_ORANGE : BRIGHT, String(RF[id]), i == rfCatIdx, id % 9); };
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
    if (now - lastRadar >= 90) { gfx->fillRect(5, 22, 118, 100, BG); drawRadar(); lastRadar = now; }
    return;
  }
  if (mode == M_CALC) {
    frame("CALC"); drawRfChrome();
    // Pip-Boy terminal display
    gfx->fillRoundRect(8, 24, 112, 24, 3, DIM);
    gfx->drawRoundRect(8, 24, 112, 24, 3, BRIGHT);
    for (int y = 27; y < 46; y += 3) gfx->drawFastHLine(11, y, 106, BG);
    gfx->setTextWrap(false); gfx->setTextSize(1); gfx->setTextColor(MID, DIM); gfx->setCursor(12, 27); gfx->print(">");
    String expr = calcExpr.length() ? calcExpr.substring(max(0, (int)calcExpr.length() - 16)) : "0";
    gfx->setTextSize(2); gfx->setTextColor(BRIGHT, DIM);
    gfx->setCursor(120 - (int)expr.length() * 12, 29); gfx->print(expr);
    if ((now / 500) % 2) gfx->fillRect(121, 38, 3, 7, NEON_ORANGE);
    centre(50, 1, AMBER, calcResult.length() ? String("= ") + calcResult : "ROBCO TERMALINK");
    for (int i = 0; i < 19; i++) {
      int cx = 8 + (i % 4) * 29, cy = 62 + (i / 4) * 13, cw = (i == 18) ? 56 : 27;
      bool sel = i == calcCur; char k = CALC_KEYS[i];
      bool op = strchr("/*-+C%=", k) != nullptr;
      uint16_t face = sel ? NEON_ORANGE : (k == '=' ? PIP_ORANGE : BG);
      gfx->fillRoundRect(cx + 1, cy + 2, cw, 11, 2, DIM);
      gfx->fillRoundRect(cx, cy, cw, 11, 2, face);
      gfx->drawRoundRect(cx, cy, cw, 11, 2, sel ? WHITE : (op ? AMBER : MID));
      gfx->setTextSize(1); gfx->setTextColor(sel || k == '=' ? BG : (op ? AMBER : BRIGHT), face);
      gfx->setCursor(cx + cw / 2 - 3, cy + 2); gfx->print(k);
    }
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_QR) {
    frame(qrSetupMode ? "QR SETUP" : "QR WIFI");
    String payload = qrSetupMode
      ? String("https://orion.local/wifi?dev=DIONOS-614")
      : (savedSsid.length() ? ("WIFI:T:WPA;S:" + savedSsid + ";P:" + savedPass + ";;") : String(""));
    if (payload.length()) {
      esp_qrcode_config_t cfg = ESP_QRCODE_CONFIG_DEFAULT();
      cfg.display_func = [](esp_qrcode_handle_t qr) {
        int size = esp_qrcode_get_size(qr), scale = max(1, 80 / size), off = (128 - size * scale) / 2;
        gfx->fillRect(off - 4, 23, size * scale + 8, size * scale + 8, WHITE);
        for (int y = 0; y < size; y++) for (int x = 0; x < size; x++) if (esp_qrcode_get_module(qr, x, y)) gfx->fillRect(off + x * scale, 27 + y * scale, scale, scale, BG);
      };
      cfg.max_qrcode_version = 10; cfg.qrcode_ecc_level = ESP_QRCODE_ECC_MED; esp_qrcode_generate(&cfg, payload.c_str());
      descMarquee((qrSetupMode ? String("CLK: SHARE QR  ") + "orion.local/wifi" : String("SSID: ") + savedSsid + "  CLK: SETUP QR").c_str(), now);
    } else centre(56, 1, MID, "NO WIFI SAVED");
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_FLASH) { gfx->fillScreen(WHITE); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_SUBNET || mode == M_HEX || mode == M_POMO || mode == M_AGENDA || mode == M_BATGRAPH || mode == M_TOTP || mode == M_PASSGEN || mode == M_DICE || mode == M_COIN || mode == M_METRO || mode == M_MORSE || mode == M_MOON || mode == M_NAV || mode == M_LEDTEST || mode == M_UNIT || mode == M_RESIST || mode == M_SIMON || mode == M_BREATH || mode == M_COIN) {
    char b[40]; frame(APPS[appCur]); drawRfChrome();
    if (mode == M_SUBNET) { snprintf(b, sizeof(b), "%d.%d.%d.%d/%d", subnetOct[0], subnetOct[1], subnetOct[2], subnetOct[3], subnetCidr); centre(28, 1, AMBER, b); centre(42, 1, MID, subnetStep < 4 ? String("EDIT OCTET ") + (subnetStep + 1) : "EDIT CIDR"); uint32_t ip = ((uint32_t)subnetOct[0] << 24) | ((uint32_t)subnetOct[1] << 16) | ((uint32_t)subnetOct[2] << 8) | subnetOct[3]; uint32_t mask = subnetCidr ? (0xFFFFFFFFUL << (32 - subnetCidr)) : 0; uint32_t net = ip & mask, bc = net | ~mask; snprintf(b, sizeof(b), "NET %lu.%lu.%lu.%lu", net >> 24 & 255, net >> 16 & 255, net >> 8 & 255, net & 255); centre(58, 1, BRIGHT, b); snprintf(b, sizeof(b), "BC  %lu.%lu.%lu.%lu", bc >> 24 & 255, bc >> 16 & 255, bc >> 8 & 255, bc & 255); centre(72, 1, BRIGHT, b); centre(108, 1, MID, "L/R:ADJ CLK:NEXT"); }
    else if (mode == M_HEX) { snprintf(b, sizeof(b), "DEC %ld", hexVal); centre(34, 1, BRIGHT, b); snprintf(b, sizeof(b), "HEX %lX", hexVal); centre(52, 1, AMBER, b); String bin; for (int i = 15; i >= 0; i--) bin += (hexVal >> i & 1) ? '1' : '0'; centre(70, 1, MID, bin); centre(100, 1, MID, "L/R:+/- HOLD:FAST"); }
    else if (mode == M_POMO) { snprintf(b, sizeof(b), "%02lu:%02lu", (unsigned long)(pomoRemain / 60000), (unsigned long)((pomoRemain / 1000) % 60)); centre(40, 3, pomoBreak ? AMBER : BRIGHT, b); centre(76, 1, MID, pomoBreak ? "BREAK" : "FOCUS"); centre(96, 1, MID, pomoRun ? "CLK:PAUSE" : "CLK:START"); }
    else if (mode == M_AGENDA) { centre(46, 1, agendaTitle.length() ? AMBER : MID, agendaTitle.length() ? agendaTitle.substring(0, 20) : String("NO EVENTS YET")); centre(66, 1, MID, agendaWhen.length() ? agendaWhen : String("BLE CAL SYNC")); }
    else if (mode == M_BATGRAPH) { gfx->drawRect(14, 30, 100, 70, MID); for (int i = 1; i < batHistN; i++) gfx->drawLine(14 + (i - 1) * 100 / 47, 100 - batHist[i - 1] * 70 / 100, 14 + i * 100 / 47, 100 - batHist[i] * 70 / 100, BRIGHT); snprintf(b, sizeof(b), "NOW %d%% PTS %d", battPct(vbat), batHistN); centre(110, 1, MID, b); }
    else if (mode == M_TOTP) { centre(38, 3, BRIGHT, totpCode()); int rem = 30 - (int)(time(nullptr) % 30); gfx->fillRect(14, 76, rem * 100 / 30, 8, AMBER); }
    else if (mode == M_PASSGEN) { if (!genPass.length()) centre(54, 1, MID, "CLK: GENERATE"); else { centre(44, 1, AMBER, genPass.substring(0, 16)); centre(60, 1, AMBER, genPass.substring(16)); centre(92, 1, MID, "CLK: NEW PASS"); } }
    else if (mode == M_DICE) {
      bool rolling = now < diceAnimUntil;
      int total = 0;
      for (int i = 0; i < diceCount; i++) {
        int v = rolling ? 1 + (int)(esp_random() % 6) : diceVals[i];
        total += diceVals[i];
        int cx = diceCount == 1 ? 64 : diceCount == 2 ? 40 + i * 48 : diceCount == 3 ? 28 + i * 36 : 22 + i * 28;
        int sz = diceCount == 1 ? 52 : diceCount == 2 ? 42 : diceCount == 3 ? 32 : 25;
        int bounce = rolling ? (int)(sinf(now * 0.03f + i * 1.7f) * 6) : 0;
        drawDieFace(cx, 58 + bounce, sz, v, rolling ? AMBER : BRIGHT);
      }
      snprintf(b, sizeof(b), rolling ? "ROLLING..." : "TOTAL %d", total); centre(92, 1, AMBER, b);
      snprintf(b, sizeof(b), "L/R:%d DICE CLK:ROLL", diceCount); centre(106, 1, MID, b);
    }
    else if (mode == M_COIN) {
      bool flipping = now < coinAnimUntil;
      float ph = flipping ? (coinAnimUntil - now) * 0.018f : 0;
      int rx = flipping ? max(4, (int)(fabsf(cosf(ph)) * 30)) : 30;
      bool face = flipping ? (cosf(ph) > 0 ? coinVal : !coinVal) : coinVal;
      int lift = flipping ? (int)(sinf((coinAnimUntil - now) * 0.004f) * 10) : 0;
      drawCoinFace(64, 60 - lift, max(2, rx), 30, face, flipping ? AMBER : BRIGHT);
      centre(98, 1, AMBER, flipping ? "FLIPPING..." : (coinVal ? "HEADS" : "TAILS"));
      centre(112, 1, MID, "CLK: FLIP");
    }
    else if (mode == M_METRO) { snprintf(b, sizeof(b), "%d", metroBpm); centre(36, 3, BRIGHT, b); centre(74, 1, MID, "BPM  TAP CLK"); centre(96, 1, MID, metroRun ? "RUN (ALL LEDS)" : "PAUSED"); }
    else if (mode == M_MORSE) { static const char *MORSE[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--","-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."}; if (morseQuiz) { centre(34, 2, AMBER, "?"); centre(62, 2, BRIGHT, String((char)('A' + morseGuess))); centre(100, 1, MID, "L/R:GUESS CLK:CHECK"); } else { centre(30, 3, BRIGHT, String((char)('A' + morseLetter))); centre(68, 2, AMBER, MORSE[morseLetter]); centre(100, 1, MID, "L/R:LTR CLK:BUZZ"); } }
    else if (mode == M_MOON) {
      double age = fmod((time(nullptr) - 947182440) / 86400.0, 29.53058867); if (age < 0) age += 29.53058867;
      int illum = (int)((1 - cos(2 * PI * age / 29.53058867)) / 2 * 100);
      const char *phase = age < 1.8 ? "NEW" : age < 5.5 ? "WAX CRES" : age < 9.2 ? "FIRST QTR" : age < 12.9 ? "WAX GIB" : age < 16.6 ? "FULL" : age < 20.3 ? "WAN GIB" : age < 24 ? "LAST QTR" : "WAN CRES";
      centre(28, 1, AMBER, phase); snprintf(b, sizeof(b), "ILLUM %d%% AGE %.1fD", illum, age); centre(46, 1, BRIGHT, b);
      time_t tt = time(nullptr); struct tm *lt = localtime(&tt); int doy = lt->tm_yday + 1;
      double decl = -23.44 * cos(2 * PI * (doy + 10) / 365.0) * PI / 180;
      double lat = wxLat * PI / 180; double cosH = constrain(-tan(lat) * tan(decl), -1.0, 1.0);
      double H = acos(cosH) * 180 / PI / 15.0;
      double noon = 12.0 - (wxLon / 15.0) + (lt->tm_isdst ? 1 : 0);
      double rise = noon - H, set = noon + H;
      snprintf(b, sizeof(b), "RISE %02d:%02d", (int)rise, (int)((rise - (int)rise) * 60)); centre(70, 1, BRIGHT, b);
      snprintf(b, sizeof(b), "SET  %02d:%02d", (int)set, (int)((set - (int)set) * 60)); centre(88, 1, MID, b);
    }
    else if (mode == M_NAV) {
      String blob = navAction + " " + navInstr; blob.toLowerCase();
      int dir = 0; // 0 straight 1 left 2 right 3 uturn 4 roundabout 5 arrive
      if (blob.indexOf("uturn") >= 0 || blob.indexOf("u-turn") >= 0) dir = 3;
      else if (blob.indexOf("roundabout") >= 0) dir = 4;
      else if (blob.indexOf("arrive") >= 0 || blob.indexOf("destination") >= 0) dir = 5;
      else if (blob.indexOf("left") >= 0) dir = 1;
      else if (blob.indexOf("right") >= 0) dir = 2;
      uint16_t ac = CYAN;
      if (dir == 0) { gfx->fillRect(58, 34, 12, 34, ac); gfx->fillTriangle(44, 36, 84, 36, 64, 20, ac); }
      else if (dir == 1) { gfx->fillRect(58, 44, 12, 24, ac); gfx->fillRect(38, 44, 32, 12, ac); gfx->fillTriangle(40, 32, 40, 68, 22, 50, ac); }
      else if (dir == 2) { gfx->fillRect(58, 44, 12, 24, ac); gfx->fillRect(58, 44, 32, 12, ac); gfx->fillTriangle(88, 32, 88, 68, 106, 50, ac); }
      else if (dir == 3) { gfx->drawCircle(64, 44, 16, ac); gfx->drawCircle(64, 44, 11, ac); gfx->fillTriangle(40, 30, 58, 26, 48, 44, ac); gfx->fillRect(58, 52, 12, 16, ac); }
      else if (dir == 4) { gfx->drawCircle(64, 46, 17, ac); gfx->drawCircle(64, 46, 12, ac); gfx->fillTriangle(80, 24, 94, 38, 74, 40, ac); }
      else { gfx->fillCircle(64, 44, 15, WARN); gfx->fillCircle(64, 44, 9, WHITE); gfx->fillCircle(64, 44, 4, WARN); }
      centre(74, 2, AMBER, navDist.length() ? navDist.substring(0, 12) : String("--"));
      wrapText(94, 2, BRIGHT, navInstr.length() ? navInstr : String("WAIT PHONE NAV"));
      if (navEta.length()) centre(118, 1, MID, navEta.substring(0, 20));
    }
    else if (mode == M_LEDTEST) { int step = (now / 900) % 8; static const int PINS[8] = {6,48,47,45,1,34,4,-1}; static const char *LBL[8] = {"LED1 IO6","LED2 IO48","LED3 IO47","LED4 IO45","IO1 RGB-R","IO34 RGB-G","IO4 RGB-B","ALL LEDS"};
      ledsDetachOff(); // digital drive so shared-channel reds light one at a time
      if (step == 7) { for (int p : LED_PINS) digitalWrite(p, HIGH); for (int p : RGB_PINS) digitalWrite(p, LOW); }
      else if (step < 4) digitalWrite(PINS[step], HIGH);
      else digitalWrite(PINS[step], LOW);
      centre(48, 2, AMBER, LBL[step]); centre(78, 1, BRIGHT, String("BRI: ") + LED_BRIGHT_L[ledBright]); centre(96, 1, MID, "CYCLING ALL PINS"); }
    else if (mode == M_UNIT) { static const struct { const char *from, *to; float f, add; } U[] = {{"KM","MI",0.6214f,0},{"MI","KM",1.6093f,0},{"M","FT",3.2808f,0},{"CM","IN",0.3937f,0},{"KG","LB",2.2046f,0},{"LB","KG",0.4536f,0},{"G","OZ",0.03527f,0},{"C","F",1.8f,32},{"F","C",0.5556f,-17.7778f},{"L","GAL",0.21997f,0},{"MPH","KMH",1.6093f,0},{"MB","GB",0.0009766f,0}}; snprintf(b, sizeof(b), "%d %s", unitVal, U[unitIdx].from); centre(36, 2, BRIGHT, b); float out = U[unitIdx].from[0] == 'F' ? (unitVal - 32) * 0.5556f : unitVal * U[unitIdx].f + U[unitIdx].add; snprintf(b, sizeof(b), "= %.3g %s", out, U[unitIdx].to); centre(66, 2, AMBER, b); centre(102, 1, MID, "L/R:VAL CLK:UNIT"); }
    else if (mode == M_RESIST) { static const char *COLS[] = {"BLACK","BROWN","RED","ORANGE","YELLOW","GREEN","BLUE","VIOLET","GREY","WHITE"}; static const uint16_t RGB565[] = {0x0000,0xA145,0xF800,0xFD20,0xFFE0,0x07E0,0x001F,0x801F,0x8410,0xFFFF}; gfx->drawRect(14, 44, 100, 26, MID); gfx->drawLine(2, 57, 14, 57, MID); gfx->drawLine(114, 57, 126, 57, MID); for (int i = 0; i < 4; i++) { int x = 26 + i * 20, ci = i < 3 ? resistBand[i] : 1; gfx->fillRect(x, 45, 10, 24, RGB565[ci]); if (i == resistSel) gfx->drawRect(x - 2, 42, 14, 30, AMBER); } double ohms = (resistBand[0] * 10 + resistBand[1]) * pow(10.0, resistBand[2]); if (ohms >= 1000000) snprintf(b, sizeof(b), "%.3g Mohm", ohms / 1000000); else if (ohms >= 1000) snprintf(b, sizeof(b), "%.3g kohm", ohms / 1000); else snprintf(b, sizeof(b), "%.3g ohm", ohms); centre(80, 2, AMBER, b); centre(102, 1, MID, String("B") + (resistSel + 1) + ": " + COLS[resistBand[resistSel < 3 ? resistSel : 0]]); }
    else if (mode == M_SIMON) { if (simonPhase == 1 && now >= simonNextAt) { if (simonShow < simonLen) { simonLit = simonSeq[simonShow]; applyNotifyLeds(simonLit == 0, simonLit == 1, simonLit == 2, true); simonShow++; simonNextAt = now + 450; } else if (simonLit >= 0) { simonLit = -1; allLedsOff(); simonNextAt = now + 250; } else { simonPhase = 2; simonPos = 0; } } static const uint16_t SCOL[] = {WARN, BRIGHT, CYAN}; for (int i = 0; i < 3; i++) { int x = 14 + i * 36; if (simonLit == i) gfx->fillCircle(x + 14, 52, 14, SCOL[i]); else gfx->drawCircle(x + 14, 52, 14, SCOL[i]); } if (simonPhase == 0) centre(88, 1, AMBER, "CLICK TO START"); else if (simonPhase == 1) { snprintf(b, sizeof(b), "WATCH LVL %d", simonLen); centre(88, 1, AMBER, b); } else if (simonPhase == 2) { snprintf(b, sizeof(b), "TURN %d/%d", simonPos, simonLen); centre(88, 1, BRIGHT, b); } else { snprintf(b, sizeof(b), "OVER: %d", simonLen - 1); centre(88, 1, WARN, b); } centre(108, 1, MID, "L / CLK / R"); }
    else if (mode == M_BREATH) { if (!breathStart) breathStart = now; uint32_t bt = (now - breathStart) % 16000; int ph = bt / 4000; int sec = 4 - (bt % 4000) / 1000; static const char *PH[] = {"INHALE","HOLD","EXHALE","HOLD"}; applyNotifyLeds(ph == 2, ph == 0, ph == 1 || ph == 2, ph == 0); int r = ph == 0 ? 8 + (bt % 4000) * 20 / 4000 : ph == 2 ? 28 - (bt % 4000) * 20 / 4000 : ph == 1 ? 28 : 8; gfx->drawCircle(64, 52, r, BRIGHT); gfx->drawCircle(64, 52, r > 2 ? r - 2 : r, MID); centre(88, 2, AMBER, PH[ph]); snprintf(b, sizeof(b), "%d", sec); centre(108, 2, BRIGHT, b); }
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_SYS) {
    char b[36], calLine[32], chgLine[24]; frame("SYS INFO");
    batDiag.charging = (digitalRead(CHRG_IN) == LOW);
    formatDiagLine(batDiag, calLine, sizeof(calLine)); formatChargeTime(chgLine, sizeof(chgLine));
    if (sysPage == 1) {
      centre(28, 1, AMBER, String("BLE: ") + (bleConn ? "LINKED" : bleInit ? "ADVERTISING" : "OFF"));
      centre(44, 1, BRIGHT, String("WIFI: ") + (WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("OFF")));
      centre(60, 1, MID, String("SAVED NETS: ") + wifiCount);
      centre(76, 1, BRIGHT, String("DND: ") + (dndMode ? "ON" : "OFF") + "  BEACON: " + (beaconOn ? "ON" : "OFF"));
      centre(84, 1, MID, String("UPTIME: ") + (millis() / 60000UL) + " MIN");
      centre(98, 1, AMBER, String("OTA: ") + otaStatus.substring(0, 14) + " RST:" + (int)bootReason);
      centre(110, 1, MID, "L/R: PAGE 1/2");
      cachedMode = mode; uiDirty = false; return;
    }
    snprintf(b, sizeof(b), "BAT:%d%% %.2fV %lumV", battPct(vbat), vbat, (unsigned long)battRawMv()); centre(25, 1, AMBER, b);
    centre(41, 1, MID, calLine); centre(57, 1, BRIGHT, "FW: DIONOS v" FW_VERSION); centre(73, 1, AMBER, chgLine);
    uint32_t freeKb = ESP.getFreeHeap() / 1024;
    snprintf(b, sizeof(b), "HEAP:%luKB RAM:%d%%", (unsigned long)freeKb, (int)constrain((freeKb * 100UL) / 180UL, 5, 100)); centre(89, 1, BRIGHT, b);
    centre(105, 1, BRIGHT, String("RX:  ") + rxPackets + (bleConn ? " BLE" : " ---") + "  L/R:P2");
    cachedMode = mode; uiDirty = false; return;
  }
  if (mode == M_TIME) { frame("TIME SYNC"); centre(36, 1, BRIGHT, "WIFI:" + (savedSsid.length() ? savedSsid.substring(0, 14) : String("<NONE>"))); centre(56, 1, AMBER, rfStatus); centre(82, 1, MID, "CLK:SYNC  L:-1H R:+1H"); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_WIFI_PICK) { frame("SELECT WIFI"); for (int i = 0; i < min(5, (int)scans.size()); i++) menuRow(28 + i * 15, 13, i == wifiCur ? NEON_ORANGE : BRIGHT, scans[i].label + " " + scans[i].rssi, i == wifiCur, 1); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_WIFI_SAVED) { frame("SAVED WIFI"); for (int i = 0; i < wifiCount; i++) menuRow(28 + i * 12, 10, i == wifiSavedCur ? WARN : BRIGHT, wifiSsids[i], i == wifiSavedCur, 1); cachedMode = mode; uiDirty = false; return; }
  if (mode == M_RF_RUN) {
    frame(RF[rfCur]); drawRfChrome();
    if (rfDetailActive && rfCur == 0 && !scans.empty()) {
      const Scan &ap = scans[rfListCur];
      centre(26, 1, AMBER, ap.full.substring(0, 20)); centre(42, 1, BRIGHT, String("CH:") + ap.channel + "  RSSI:" + ap.rssi);
      centre(58, 1, MID, ap.bssid.substring(0, 18)); centre(74, 1, AMBER, ap.enc ? "ENC: LOCKED" : "ENC: OPEN");
      centre(108, 1, MID, "BACK: LIST"); cachedMode = mode; uiDirty = false; return;
    }
    centre(25, 1, AMBER, rfStatus);
    if (rfCur == 3 || rfCur == 20) {
      int mx = 1; for (int ch = 1; ch <= 13; ch++) mx = max(mx, chanCount[ch]);
      for (int ch = 1; ch <= 13; ch++) {
        int x = 14 + (ch - 1) * 8, h = chanCount[ch] * 44 / mx;
        gfx->drawRect(x, 44, 6, 48, DIM);
        uint16_t c = chanCount[ch] == mx && mx > 1 ? (((now / 350) % 2) ? NEON_ORANGE : AMBER) : (ch == 1 || ch == 6 || ch == 11) ? CYAN : BRIGHT;
        if (h) { gfx->fillRect(x + 1, 92 - h, 4, h, c); gfx->drawFastHLine(x, 92 - h, 6, WHITE); }
        if (ch == 1 || ch == 6 || ch == 11) { gfx->setTextSize(1); gfx->setTextColor(MID, BG); gfx->setCursor(x, 96); gfx->print(ch); }
      }
      gfx->drawFastHLine(12, 92, 104, MID);
    } else if (rfCur == 22 && scans.size() >= 4) {
      for (int i = 0; i < 4; i++) {
        int x = 10 + (i % 2) * 56, y = 40 + (i / 2) * 34;
        gfx->fillRoundRect(x, y, 52, 28, 4, DIM); gfx->drawRoundRect(x, y, 52, 28, 4, AMBER);
        centre(y + 10, 1, WHITE, scans[i].label);
      }
    } else if (rfCur == 25 && scans.size() >= 4) {
      int mx = 1; for (int i = 0; i < 4; i++) mx = max(mx, scans[i].rssi);
      for (int i = 0; i < 4; i++) {
        int y = 42 + i * 16;
        gfx->setTextSize(1); gfx->setTextColor(AMBER, BG); gfx->setCursor(10, y + 2); gfx->print(scans[i].full.substring(0, 5));
        gfx->drawRect(48, y, 68, 10, MID);
        int bw = (scans[i].rssi * 64) / mx;
        if (bw > 0) gfx->fillRect(50, y + 2, bw, 6, i == 0 ? BRIGHT : AMBER);
      }
    } else {
      int start = constrain(rfListCur - 3, 0, max(0, (int)scans.size() - 4));
      for (int row = 0; row < min(4, (int)scans.size()); row++) {
        int i = start + row;
        int y = 40 + row * 14; bool sel = (i == rfListCur);
        String rowTxt = scans[i].label;
        if (rfCur == 27 && i == selectedNetworkIndex) rowTxt = "*" + rowTxt;
        menuRow(y, 12, sel ? NEON_ORANGE : BRIGHT, rowTxt, sel, -1);
        if (scans[i].rssi < 0) drawSignalPips(96, y + 1, scans[i].rssi, sel);
      }
      if ((int)scans.size() > 4) drawScrollbar((int)scans.size(), 4, start);
      if (!scans.empty()) {
        const Scan &s = scans[constrain(rfListCur, 0, (int)scans.size() - 1)];
        gfx->fillRect(6, 98, 116, 22, DIM); gfx->drawRect(6, 98, 116, 22, MID);
        gfx->setTextSize(1); gfx->setTextColor(AMBER, DIM); gfx->setCursor(10, 101);
        if (s.channel > 0) { gfx->print("CH:"); gfx->print(s.channel); gfx->print(" "); gfx->print(s.rssi); gfx->print("dB"); }
        else if (s.rssi < 0) { gfx->print("RSSI: "); gfx->print(s.rssi); gfx->print(" dBm"); }
        else gfx->print(s.full.substring(0, 18));
        gfx->setTextColor(BRIGHT, DIM); gfx->setCursor(10, 110);
        if (s.bssid.length()) gfx->print(s.bssid.substring(0, 17));
        else gfx->print(s.full.substring(0, 18));
      }
    }
    cachedMode = mode; uiDirty = false; return;
  }
}

struct Btn { int pin; bool lastRaw = false, stable = false; uint32_t changedAt = 0, pressedAt = 0, lastRepeat = 0; };
static Btn bL{LEVER_L}, bR{LEVER_R}, bPush{LEVER_PUSH}, bBack{BTN_BACK};
static bool btnEdge(Btn &b, uint32_t now) { bool raw = digitalRead(b.pin) == HIGH; if (raw != b.lastRaw) { b.lastRaw = raw; b.changedAt = now; } if (now - b.changedAt >= 140 && raw != b.stable) { b.stable = raw; if (raw) { b.pressedAt = b.lastRepeat = now; return true; } } return false; }
static bool btnRepeat(Btn &b, uint32_t now, bool &isRep) { if (btnEdge(b, now)) { isRep = false; return true; } if (!b.stable) return false; uint32_t held = now - b.pressedAt; if (held < 350) return false; uint32_t gap = held > 1500 ? 75 : 220; if (now - b.lastRepeat >= gap) { b.lastRepeat = now; isRep = true; return true; } return false; }

static String urlDecode(String v) {
  v.replace("+", " ");
  for (int i = 0; i + 2 < (int)v.length(); i++) if (v[i] == '%') {
    char h[3] = {v[i+1], v[i+2], 0};
    v = v.substring(0, i) + String((char)strtol(h, nullptr, 16)) + v.substring(i + 3);
  }
  return v;
}
static void runWifiPortal() {
  vibroStop(); esp_wifi_set_promiscuous(false);
  if (bleInit) NimBLEDevice::getAdvertising()->stop();
  WiFi.mode(WIFI_AP);
  WiFi.softAPConfig(IPAddress(192,168,4,1), IPAddress(192,168,4,1), IPAddress(255,255,255,0));
  WiFi.softAP("DIONOS-SETUP");
  DNSServer dns; dns.start(53, "*", IPAddress(192,168,4,1));
  WiFiServer srv(80); srv.begin();
  frame("PHONE WIFI SETUP");
  centre(30, 1, BRIGHT, "JOIN WIFI ON PHONE:");
  centre(46, 2, AMBER, "DIONOS-SETUP");
  centre(72, 1, BRIGHT, "THEN OPEN BROWSER:");
  centre(86, 1, CYAN, "http://192.168.4.1");
  centre(108, 1, MID, "BACK: CANCEL");
  flushGfx();
  uint32_t t0 = millis(); bool done = false;
  while (!done && millis() - t0 < 180000UL) {
    if (digitalRead(BTN_BACK) == HIGH) break;
    dns.processNextRequest();
    WiFiClient c = srv.accept();
    if (!c) { delay(30); continue; }
    String req; uint32_t ct = millis();
    while (c.connected() && millis() - ct < 3000) {
      while (c.available()) { char ch = c.read(); if (ch == '\n') goto got; req += ch; }
      delay(5);
    }
    got:
    if (req.indexOf("GET /save?") >= 0) {
      auto param = [&](const char *k) {
        String p = String(k) + "="; int i = req.indexOf(p); if (i < 0) return String("");
        i += p.length(); int e = req.indexOf('&', i); if (e < 0) e = req.indexOf(' ', i);
        return urlDecode(req.substring(i, e));
      };
      String ssid = param("ssid"), pass = param("pass");
      c.print("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n\r\n<h1>Saved. Watch is joining " + ssid + "</h1>");
      c.stop();
      if (ssid.length()) { rememberWifi(ssid, pass); done = true; }
    } else {
      c.print("HTTP/1.1 200 OK\r\nContent-Type: text/html\r\n\r\n"
        "<meta name=viewport content='width=device-width,initial-scale=1'>"
        "<body style='background:#000;color:#0f0;font-family:monospace;padding:20px'>"
        "<h2>DIONOS Wi-Fi Setup</h2><form action=/save>"
        "SSID<br><input name=ssid style='width:100%;padding:12px;font-size:18px'><br><br>"
        "Password<br><input name=pass type=password style='width:100%;padding:12px;font-size:18px'><br><br>"
        "<input type=submit value='SAVE TO WATCH' style='width:100%;padding:16px;font-size:18px;background:#0f0;border:0'>"
        "</form></body>");
      c.stop();
    }
  }
  dns.stop(); srv.stop(); WiFi.softAPdisconnect(true); if (bleInit && !bleConn) NimBLEDevice::getAdvertising()->start(); WiFi.mode(WIFI_OFF);
  if (done) { frame("PHONE WIFI SETUP"); centre(50, 1, BRIGHT, "SAVED! JOINING..."); flushGfx(); syncNtp(true); mode = M_TIME; }
  else mode = M_OPTIONS;
  cachedMode = (Mode)-1; uiDirty = true;
}
static void startWifiPick() { wifiCur = 0; mode = M_WIFI_PICK; runWifiScan(); }

void setup() {
  bootReason = esp_reset_reason();
  ledcAttach(VIBRO, 5000, 8); ledcWrite(VIBRO, 0);
  pinMode(TFT_BL, OUTPUT); digitalWrite(TFT_BL, HIGH);
  for (int p : {LEVER_L, LEVER_R, LEVER_PUSH, BTN_BACK}) pinMode(p, INPUT_PULLDOWN);
  pinMode(CALIB_EN, OUTPUT); digitalWrite(CALIB_EN, LOW);
  pinMode(CHRG_IN, INPUT_PULLUP); pinMode(USB_DETECT, INPUT_PULLDOWN);
  Serial.begin(115200); analogReadResolution(12); analogSetPinAttenuation(BAT_ADC, ADC_11db);
  loadPrefs(); applyTz(); Wire.begin(I2C_SDA, I2C_SCL); readRtc();
  pinMode(TFT_RST, OUTPUT); digitalWrite(TFT_RST, LOW); delay(120); digitalWrite(TFT_RST, HIGH); delay(240);
  bus->begin(8000000); canvas->begin(8000000);
  bus->beginWrite(); bus->writeCommand(0x11); bus->endWrite(); delay(120);
  tft->displayOn(); tft->invertDisplay(true); gfxReady = true; ledsDetachOff();
  gfx->fillScreen(BG); flushGfx();
  if (bootReason != ESP_RST_BROWNOUT && bootReason != ESP_RST_PANIC && esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_UNDEFINED) playBootIntro(); else backlight(true);
  backReleasedSinceBoot = (digitalRead(BTN_BACK) == LOW);
  lastActivity = timerLast = swLast = pomoLast = modeEnterAt = millis(); uiDirty = true; cachedMode = (Mode)-1; render(millis()); flushGfx();
  enableLoopWDT();
}

void loop() {
  feedLoopWDT();
  uint32_t now = millis();
  if (!deferredBootInitDone && (now - modeEnterAt >= 1200UL)) {
    deferredBootInitDone = true; calibrateBatteryAdc(); setupBle();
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

  if (metroRun && mode == M_METRO && (int32_t)(now - metroNext) >= 0) {
    pulseVibro(30); applyNotifyLeds(true, true, true, true); metroLedOffAt = now + 70UL;
    metroNext = now + (60000UL / max(30, metroBpm));
  }
  if (metroLedOffAt && (int32_t)(now - metroLedOffAt) >= 0) { ledsDetachOff(); metroLedOffAt = 0; }

  bool backHeld = digitalRead(BTN_BACK) == HIGH;
  if (!backHeld) backReleasedSinceBoot = true;
  if (backHeld && backReleasedSinceBoot && now > 2500UL) {
    if (!backHoldStart) backHoldStart = now;
    else if (!backHoldTriggered && (now - backHoldStart >= 1800UL)) {
      backHoldTriggered = true;
      frame("POWER OFF"); centre(56, 1, WARN, "SLEEPING..."); flushGfx(); pulseVibro(90, true); shutdownSystemNow();
    }
  } else { backHoldStart = 0; backHoldTriggered = false; }

  static bool hardResetArmed = false;
  if (mode == M_OPTIONS && optCur == 12 && bPush.stable && now - bPush.pressedAt >= 3000) {
    if (!hardResetArmed) { hardResetArmed = true; runHardReset(); }
  } else if (!bPush.stable) hardResetArmed = false;
  uint32_t activeTimeout = AUTO_OFF[autoOffIdx];
  if (isAppOrRfMode(mode)) { uint32_t appFloor = APP_SLEEP_MS[appSleepIdx]; if (appFloor == 0) activeTimeout = 0; else if (activeTimeout == 0 || appFloor > activeTimeout) activeTimeout = appFloor; }
  if (!ringing && mode != M_CHARGE && mode != M_SOS && mode != M_POLICE && mode != M_OTA && !screenSleeping && activeTimeout && now - lastActivity >= activeTimeout) backlight(false);

  bool rep = false;
  for (int dir = 0; dir < 2; dir++) {
    Btn &b = dir == 0 ? bL : bR; int step = dir == 0 ? 1 : -1;
    if (!btnRepeat(b, now, rep)) continue;
    lastLeverMoveAt = now;
    bool wasSleeping = wakeTouch(now); if (ringing) { stopRinging(); continue; } if (wasSleeping) continue;
    if (!rep) pulseVibro(20);
    switch (mode) {
      case M_SYS: sysPage = sysPage ? 0 : 1; break;
      case M_MENU: menuCur = wrap(menuCur + step, countOf(MENU)); break;
      case M_CLOCKS: clockCur = wrap(clockCur + step, countOf(CLOCKS)); break;
      case M_RF_CAT: rfCatCur = wrap(rfCatCur + step, 4); break;
      case M_RF_MENU: rfCatIdx = wrap(rfCatIdx + step, RF_CAT_COUNTS[rfCatCur]); break;
      case M_APP_CAT: appCatCur = wrap(appCatCur + step, 5); break;
      case M_QUICK: quickCur = wrap(quickCur + step, 6); break;
      case M_APPS: appCatIdx = wrap(appCatIdx + step, APP_CAT_COUNTS[appCatCur]); break;
      case M_ALERTS: alertViewCur = wrap(alertViewCur + step, 3); break;
      case M_OPTIONS: optCur = wrap(optCur + step, 15); break;
      case M_REPLY: replyCur = wrap(replyCur + step, countOf(REPLIES)); break;
      case M_CALC: calcCur = wrap(calcCur - step, (int)strlen(CALC_KEYS)); break;
      case M_SUBNET: if (subnetStep < 4) subnetOct[subnetStep] = constrain(subnetOct[subnetStep] - step * (rep ? 10 : 1), 0, 255); else subnetCidr = constrain(subnetCidr - step, 0, 32); break;
      case M_HEX: hexVal = constrain(hexVal - step * (rep ? 16 : 1), 0, 65535); break;
      case M_UNIT: unitVal = constrain(unitVal - step * (rep ? 10 : 1), 0, 9999); break;
      case M_RESIST: { int mx = resistSel == 2 ? 7 : 10; resistBand[resistSel] = wrap(resistBand[resistSel] - step, mx); break; }
      case M_DICE: diceCount = constrain(diceCount - step, 1, 4); break;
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

  if (btnEdge(bPush, now) && (now - lastLeverMoveAt > 180UL)) {
    bool wasSleeping = wakeTouch(now); if (ringing) stopRinging();
    else if (!wasSleeping) {
      pulseVibro(30);
      switch (mode) {
        case M_CHARGE: chargeDismissed = true; mode = M_MENU; break;
        case M_WATCH: mode = M_MENU; break;
        case M_QUICK:
          if (quickCur == 0) { brightIdx = wrap(brightIdx + 1, 4); savePrefs(); backlight(true); }
          else if (quickCur == 1) openAppById(3);
          else if (quickCur == 2) { dndMode = !dndMode; savePrefs();
            if (dndMode) { if (bleInit) NimBLEDevice::getAdvertising()->stop();
              if (bleServer && bleConnHandle != 0xFFFF) bleServer->disconnect(bleConnHandle);
              WiFi.disconnect(true); WiFi.mode(WIFI_OFF); allLedsOff(); vibroStop(); }
            else if (bleInit && !bleConn) NimBLEDevice::getAdvertising()->start(); }
          else if (quickCur == 3) { sendGb("{\"t\":\"findPhone\",\"n\":true}"); mode = M_WATCH; }
          else if (quickCur == 4) { esp_wifi_set_promiscuous(false); radioOff(); mode = M_WATCH; }
          else mode = M_SYS;
          break;
        case M_MENU: { static const Mode dest[] = {M_APP_CAT,M_CLOCKS,M_PHONE,M_RF_CAT,M_ALERTS,M_WATCH,M_TIME,M_SYS,M_OPTIONS}; if (menuCur == 5) sendGb("{\"t\":\"findPhone\",\"n\":true}"); mode = dest[menuCur]; break; }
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
        case M_QR: qrSetupMode = !qrSetupMode; cachedMode = (Mode)-1; break;
        case M_REACT:
          if (reactState == 0 || reactState == 3 || reactState == 4) { reactState = 1; reactGoAt = now + 1500UL + (esp_random() % 2800UL); }
          else if (reactState == 1) reactState = 4;
          else if (reactState == 2) { reactResultMs = now - reactGoAt; if (reactResultMs < reactBestMs) { reactBestMs = reactResultMs; savePrefs(); } reactState = 3; }
          break;
        case M_SOS: sosStrobe = !sosStrobe; break;
        case M_OTA: runGitHubOta(); break;
        case M_LEDTEST: ledBright = wrap(ledBright + 1, 3); savePrefs(); break;
        case M_CAMERA:
          if (!camOpenedAt || now - camOpenedAt > 60000UL) {
            sendGb("{\"t\":\"intent\",\"target\":\"activity\",\"action\":\"android.media.action.STILL_IMAGE_CAMERA\",\"flags\":[\"FLAG_ACTIVITY_NEW_TASK\"]}");
            camOpenedAt = now; pulseVibro(60);
          } else { sendGb("{\"t\":\"music\",\"n\":\"volumeup\"}"); camFlashUntil = now + 220; pulseVibro(45); }
          break;
        case M_CALC: { char k = CALC_KEYS[calcCur]; if (k == 'C') { calcExpr = ""; calcResult = ""; } else if (k == '<') { if (calcExpr.length()) calcExpr.remove(calcExpr.length() - 1); } else if (k == '=') { double r = calcEval(calcExpr); char rb[24]; snprintf(rb, sizeof(rb), "%g", r); calcResult = rb; calcExpr = rb; } else calcExpr += k; break; }
        case M_SUBNET: subnetStep = wrap(subnetStep + 1, 5); break;
        case M_POMO: pomoRun = !pomoRun; pomoLast = now; break;
        case M_PASSGEN: { static const char *CS = "ABCDEFGHJKLMNPQRSTUVWXYZabcdefghijkmnpqrstuvwxyz23456789!@#$%"; genPass = ""; for (int i = 0; i < 20; i++) genPass += CS[esp_random() % strlen(CS)]; break; }
        case M_DICE: for (int i = 0; i < 4; i++) diceVals[i] = 1 + esp_random() % 6; diceVal = diceVals[0]; diceAnimUntil = now + 900; pulseVibro(60); break;
        case M_COIN: coinVal = esp_random() % 2; coinAnimUntil = now + 1100; pulseVibro(50); break;
        case M_METRO: {
          uint32_t dt = now - metroTapLast;
          if (metroTapLast && dt >= 250UL && dt <= 2000UL) { metroBpm = constrain((int)(60000UL / dt), 30, 240); metroRun = true; metroNext = now + (60000UL / metroBpm); }
          else { metroRun = !metroRun; metroNext = now; }
          metroTapLast = now; applyNotifyLeds(true, true, true, true); metroLedOffAt = now + 70UL;
          break;
        }
        case M_UNIT: unitIdx = wrap(unitIdx + 1, 12); break;
        case M_RESIST: resistSel = wrap(resistSel + 1, 3); break;
        case M_MORSE: { static const char *MORSE[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--","-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."}; if (!morseQuiz) { for (const char *p = MORSE[morseLetter]; *p; p++) { pulseVibro(*p == '-' ? 300 : 100); delay(120); } morseQuiz = true; morseLetter = esp_random() % 26; for (const char *p = MORSE[morseLetter]; *p; p++) { pulseVibro(*p == '-' ? 300 : 100); delay(120); } } else { if (morseGuess == morseLetter) { pulseVibro(60); delay(80); pulseVibro(60); } else pulseVibro(200); morseQuiz = false; } break; }
        case M_SIMON: if (simonPhase == 0 || simonPhase == 3) { simonLen = 1; simonSeq[0] = esp_random() % 3; simonPhase = 1; simonShow = 0; simonLit = -1; simonNextAt = now + 500; } else if (simonPhase == 2) { simonLit = 1; setRgb(false, true, false); if (1 != simonSeq[simonPos]) { simonPhase = 3; pulseVibro(200); allLedsOff(); } else if (++simonPos >= simonLen) { if (simonLen < 32) simonSeq[simonLen++] = esp_random() % 3; simonPhase = 1; simonShow = 0; simonLit = -1; simonNextAt = now + 700; pulseVibro(50); allLedsOff(); } } break;
        case M_ALERTS: replyCur = 0; mode = M_REPLY; break;
        case M_REPLY: if (replyCur == 5 || !alertReply) sendGb(String("{\"t\":\"notify\",\"id\":") + alertId + ",\"n\":\"DISMISS\"}"); else sendGb(String("{\"t\":\"notify\",\"id\":") + alertId + ",\"n\":\"REPLY\",\"msg\":\"" + REPLIES[replyCur] + "\"}"); pulseVibro(60); mode = M_WATCH; break;
        case M_PHONE: sendGb(musPlaying ? "{\"t\":\"music\",\"n\":\"pause\"}" : "{\"t\":\"music\",\"n\":\"play\"}"); musPlaying = !musPlaying; break;
        case M_WIFI_SAVED: if (wifiCount) { for (int i = wifiSavedCur; i < wifiCount - 1; i++) { wifiSsids[i] = wifiSsids[i + 1]; wifiPasses[i] = wifiPasses[i + 1]; } wifiCount--; wifiSsids[wifiCount] = ""; wifiPasses[wifiCount] = ""; if (wifiSavedCur >= wifiCount) wifiSavedCur = max(0, wifiCount - 1); savedSsid = wifiCount ? wifiSsids[0] : ""; savedPass = wifiCount ? wifiPasses[0] : ""; savePrefs(); pulseVibro(80); } break;
        case M_OPTIONS:
          if (optCur == 0) startWifiPick();
          else if (optCur == 1) runWifiPortal();
          else if (optCur == 2) { wifiSavedCur = 0; mode = M_WIFI_SAVED; }
          else if (optCur == 3) { autoNtp = !autoNtp; savePrefs(); }
          else if (optCur == 4) {
            dndMode = !dndMode; savePrefs();
            if (dndMode) {
              if (bleInit) NimBLEDevice::getAdvertising()->stop();
              if (bleServer && bleConnHandle != 0xFFFF) bleServer->disconnect(bleConnHandle);
              WiFi.disconnect(true); WiFi.mode(WIFI_OFF); allLedsOff(); vibroStop();
              if (brightIdx > 1) brightIdx = 1;
              backlight(true);
            } else if (bleInit && !bleConn) NimBLEDevice::getAdvertising()->start();
          }
          else if (optCur == 5) { use12h = !use12h; savePrefs(); }
          else if (optCur == 6) { vibStr = wrap(vibStr + 1, 4); vibOn = vibStr > 0; savePrefs(); pulseVibro(150); }
          else if (optCur == 7) { brightIdx = wrap(brightIdx + 1, 4); savePrefs(); backlight(true); }
          else if (optCur == 8) { ledBright = wrap(ledBright + 1, 4); savePrefs(); if (ledBright == 0) allLedsOff(); ledPreviewUntil = now + 1500; pulseVibro(45); }
          else if (optCur == 9) { autoOffIdx = wrap(autoOffIdx + 1, 4); savePrefs(); }
          else if (optCur == 10) { appSleepIdx = wrap(appSleepIdx + 1, 4); savePrefs(); }
          else if (optCur == 11) { otaStatus = "CLK: START"; otaPct = -1; cachedMode = (Mode)-1; mode = M_OTA; }
          else if (optCur == 12) { rfStatus = "HOLD CLK 3S"; pulseVibro(40); }
          else if (optCur == 13) { pulseVibro(60); delay(80); ESP.restart(); }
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
      if (mode == M_CHARGE) { chargeDismissed = true; mode = M_WATCH; }
      else if (mode == M_OTA && !otaBusy) mode = M_OPTIONS;
      else if (mode == M_RF_RUN && rfDetailActive) { rfDetailActive = false; cachedMode = (Mode)-1; }
      else if (mode == M_TIMER || mode == M_STOPWATCH || mode == M_ALARM) mode = M_CLOCKS;
      else if (mode == M_CLOCKS || mode == M_OPTIONS || mode == M_APP_CAT || mode == M_RF_CAT || mode == M_PHONE || mode == M_SYS || mode == M_TIME || mode == M_ALERTS || mode == M_CALL) mode = M_MENU;
      else if (mode == M_WIFI_PASS) mode = M_WIFI_PICK;
      else if (mode == M_WIFI_PICK || mode == M_WIFI_SAVED) mode = M_OPTIONS;
      else if (mode == M_REPLY) mode = M_ALERTS;
      else if (mode == M_FLASH || mode == M_SOS || mode == M_POLICE) { backlight(true); allLedsOff(); mode = M_APPS; appHoverSince = now; appHoverCur = appCur; appDescActive = false; }
      else if (mode == M_CALC || mode == M_SUBNET || mode == M_HEX || mode == M_QR || mode == M_POMO || mode == M_AGENDA || mode == M_CAMERA || mode == M_BATGRAPH || mode == M_TOTP || mode == M_PASSGEN || mode == M_DICE || mode == M_METRO || mode == M_MORSE || mode == M_MOON || mode == M_NAV || mode == M_LEDTEST || mode == M_UNIT || mode == M_RESIST || mode == M_SIMON || mode == M_BREATH || mode == M_REACT || mode == M_COIN) { metroRun = false; probeTopLedsDigital(0, false); allLedsOff(); morseQuiz = false; mode = M_APPS; appHoverSince = now; appHoverCur = appCur; appDescActive = false; }
      else if (mode == M_APPS) mode = M_APP_CAT;
      else if (mode == M_QUICK) mode = M_WATCH;
      else if (mode == M_WATCH) mode = M_QUICK;
      else if (mode == M_RF_RUN) { if (wifiCloneActive) stopWiFiClone(); esp_wifi_set_promiscuous(false); radioOff(); mode = M_RF_MENU; rfHoverSince = now; rfHoverCur = rfCur; rfDescScroll = -1; rfDescActive = false; setLeds(0); }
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
