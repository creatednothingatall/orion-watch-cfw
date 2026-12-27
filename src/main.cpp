#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <esp_system.h>

// Working Orion Watch display baseline (IO25 intentionally untouched)
static constexpr int TFT_BL_PIN     = 36; // Active-low backlight
static constexpr int TFT_RST_PIN    = 17;
static constexpr int TFT_DC_PIN     = 18;
static constexpr int TFT_MOSI       = 19;
static constexpr int TFT_SCK        = 20;
static constexpr int SIDE_BTN_PIN   = 13;
static constexpr int JOG_A_PIN      = 34;
static constexpr int JOG_B_PIN      = 35;
static constexpr int BAT_ADC_PIN    = 12;

// Pip-Boy RGB565 palette
static constexpr uint16_t PIP_BG     = 0x0000;
static constexpr uint16_t PIP_GREEN  = 0x07E0;
static constexpr uint16_t PIP_DIM    = 0x0320;
static constexpr uint16_t PIP_AMBER  = 0xFD20;

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  TFT_DC_PIN,
  GFX_NOT_DEFINED,
  TFT_SCK,
  TFT_MOSI,
  GFX_NOT_DEFINED
);

Arduino_GFX *gfx = new Arduino_ST7735(
  bus,
  TFT_RST_PIN,
  1,     // Upright baseline
  true,  // IPS
  128,
  128,
  0, 32, 0, 32
);

static esp_reset_reason_t lastResetReason;
static uint32_t lastDrawMs = 0;
static uint32_t lastLogMs = 0;
static uint32_t btnPressCount = 0;
static bool hudCleared = false;
static int baseHH = 0, baseMM = 0, baseSS = 0;

static void parseCompileTime() {
  const char *t = __TIME__;
  baseHH = (t[0] - '0') * 10 + (t[1] - '0');
  baseMM = (t[3] - '0') * 10 + (t[4] - '0');
  baseSS = (t[6] - '0') * 10 + (t[7] - '0');
}

static void setBacklight(bool on) {
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, on ? LOW : HIGH);
}

static const char *resetReasonShort(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "PWR";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PNC";
    case ESP_RST_BROWNOUT:  return "BRN";
    case ESP_RST_DEEPSLEEP: return "SLP";
    default:                return "OTH";
  }
}

static float readBatteryVolts() {
  uint32_t mv = analogReadMilliVolts(BAT_ADC_PIN);
  return (mv / 1000.0f) * 2.0f;
}

static int batteryPercent(float volts) {
  int pct = (int)((volts - 3.30f) / (4.20f - 3.30f) * 100.0f);
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

static void drawHud() {
  if (!hudCleared) {
    gfx->fillScreen(PIP_BG);
    gfx->drawRect(1, 1, 126, 126, PIP_GREEN);
    gfx->drawFastHLine(1, 18, 126, PIP_GREEN);
    gfx->drawFastHLine(1, 78, 126, PIP_DIM);
    gfx->drawFastHLine(1, 106, 126, PIP_DIM);
    hudCleared = true;
  }

  float vbatt = readBatteryVolts();
  int bpct = batteryPercent(vbatt);

  // Header
  gfx->setTextSize(1);
  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setCursor(6, 6);
  gfx->printf("DIONOS %s", resetReasonShort(lastResetReason));

  gfx->setTextColor(PIP_AMBER, PIP_BG);
  gfx->setCursor(88, 6);
  gfx->printf("%3d%%", bpct);

  // Clock seeded from build time + uptime
  uint32_t totalSec = (uint32_t)baseHH * 3600 + (uint32_t)baseMM * 60 + baseSS + (millis() / 1000);
  uint32_t hh = (totalSec / 3600) % 24;
  uint32_t mm = (totalSec / 60) % 60;
  uint32_t ss = totalSec % 60;

  gfx->fillRect(6, 24, 116, 32, PIP_BG);
  gfx->setTextSize(3);
  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setCursor(8, 28);
  gfx->printf("%02lu:%02lu", (unsigned long)hh, (unsigned long)mm);

  gfx->setTextSize(1);
  gfx->setTextColor(PIP_DIM, PIP_BG);
  gfx->setCursor(100, 44);
  gfx->printf(":%02lu", (unsigned long)ss);

  // Date
  gfx->fillRect(6, 60, 116, 14, PIP_BG);
  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setCursor(8, 63);
  gfx->print(__DATE__);

  // Telemetry & live pin states
  int b13 = digitalRead(SIDE_BTN_PIN);
  int b34 = digitalRead(JOG_A_PIN);
  int b35 = digitalRead(JOG_B_PIN);

  gfx->fillRect(5, 82, 118, 21, PIP_BG);
  gfx->setCursor(6, 84);
  gfx->printf("%.2fV  HIT:%lu", vbatt, (unsigned long)btnPressCount);
  gfx->setCursor(6, 95);
  gfx->printf("13:%d 34:%d 35:%d", b13, b34, b35);

  // Footer
  gfx->fillRect(5, 110, 118, 14, PIP_BG);
  gfx->setTextColor(PIP_AMBER, PIP_BG);
  gfx->setCursor(6, 113);
  gfx->print("HOLD 13: RESYNC");
}

static void resyncDisplay() {
  Serial.println("DIONOS: RESYNC LCD");
  setBacklight(false);

  // Longer hard reset + settle to clear ST7735 white-screen glitches after USB replug
  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(40);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(150);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(300);

  bool busOk = bus->begin(12000000);
  bool gfxOk = gfx->begin(12000000);
  Serial.printf("DIONOS bus=%d gfx=%d\n", busOk, gfxOk);

  gfx->fillScreen(PIP_BG);
  gfx->displayOn();
  gfx->invertDisplay(true);

  hudCleared = false;
  drawHud();
  delay(40);
  setBacklight(true);
}

void setup() {
  lastResetReason = esp_reset_reason();
  parseCompileTime();

  setBacklight(false);

  Serial.begin(115200);
  delay(250);
  Serial.printf("DIONOS HUD rst=%s\n", resetReasonShort(lastResetReason));

  pinMode(SIDE_BTN_PIN, INPUT_PULLUP);
  pinMode(JOG_A_PIN, INPUT_PULLUP);
  pinMode(JOG_B_PIN, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetPinAttenuation(BAT_ADC_PIN, ADC_11db);

  resyncDisplay();
}

void loop() {
  uint32_t now = millis();

  static bool prev13 = HIGH;
  static bool prev34 = HIGH;
  static bool prev35 = HIGH;
  static uint32_t btn13HeldSince = 0;

  bool cur13 = digitalRead(SIDE_BTN_PIN);
  bool cur34 = digitalRead(JOG_A_PIN);
  bool cur35 = digitalRead(JOG_B_PIN);

  // Hold IO13 for 1.5s to force a clean LCD re-sync if replugging USB leaves it white
  if (cur13 == LOW) {
    if (btn13HeldSince == 0) btn13HeldSince = now;
    if (now - btn13HeldSince >= 1500) {
      btn13HeldSince = now + 5000; // prevent repeat trigger while still held
      resyncDisplay();
      lastDrawMs = millis();
      return;
    }
  } else {
    btn13HeldSince = 0;
  }

  if ((prev13 == HIGH && cur13 == LOW) ||
      (prev34 == HIGH && cur34 == LOW) ||
      (prev35 == HIGH && cur35 == LOW)) {
    btnPressCount++;
    Serial.printf("BTN HIT #%lu (13=%d 34=%d 35=%d)\n",
                  (unsigned long)btnPressCount, cur13, cur34, cur35);
    hudCleared = false;
    drawHud();
    lastDrawMs = now;
    delay(150);
  }
  prev13 = cur13;
  prev34 = cur34;
  prev35 = cur35;

  if (now - lastLogMs >= 1000) {
    Serial.printf("PINS 13=%d 34=%d 35=%d\n", cur13, cur34, cur35);
    lastLogMs = now;
  }

  if (now - lastDrawMs >= 500) {
    drawHud();
    lastDrawMs = now;
  }

  delay(25);
}
