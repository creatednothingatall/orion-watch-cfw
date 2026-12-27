#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <esp_system.h>

static constexpr int TFT_BL_PIN   = 36; // Active-low backlight
static constexpr int TFT_RST_PIN  = 17;
static constexpr int TFT_DC_PIN   = 18;
static constexpr int TFT_MOSI     = 19;
static constexpr int TFT_SCK      = 20;
static constexpr int BAT_ADC_PIN  = 12;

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

static uint8_t screenIdx = 0;
static uint32_t lastPageMs = 0;
static uint32_t lastDrawMs = 0;
static bool chromeDirty = true;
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

static float readBatteryVolts() {
  return (analogReadMilliVolts(BAT_ADC_PIN) / 1000.0f) * 2.0f;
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
  uint32_t sec = (uint32_t)baseHH * 3600 + (uint32_t)baseMM * 60 + baseSS + (millis() / 1000);

  gfx->setTextSize(1);
  gfx->setTextColor(PIP_AMBER, PIP_BG);
  gfx->setCursor(6, 6);
  gfx->printf("DIONOS P%u  %.2fV", (unsigned)(screenIdx + 1), vbat);

  gfx->fillRect(5, 22, 118, 83, PIP_BG);
  if (screenIdx == 0) {
    gfx->setTextSize(3);
    gfx->setTextColor(PIP_GREEN, PIP_BG);
    gfx->setCursor(8, 34);
    gfx->printf("%02lu:%02lu", (unsigned long)((sec / 3600) % 24), (unsigned long)((sec / 60) % 60));
    gfx->setTextSize(1);
    gfx->setTextColor(PIP_DIM, PIP_BG);
    gfx->setCursor(8, 72);
    gfx->print(__DATE__);
  } else if (screenIdx == 1) {
    gfx->setTextSize(1);
    gfx->setTextColor(PIP_GREEN, PIP_BG);
    gfx->setCursor(8, 32);
    gfx->printf("HEAP: %lu KB", (unsigned long)(ESP.getFreeHeap() / 1024));
    gfx->setCursor(8, 50);
    gfx->printf("UP  : %lu s", (unsigned long)(millis() / 1000));
    gfx->setCursor(8, 68);
    gfx->printf("RST : %d", (int)esp_reset_reason());
  } else {
    gfx->setTextSize(1);
    gfx->setTextColor(PIP_AMBER, PIP_BG);
    gfx->setCursor(8, 36);
    gfx->print("BTN: UNMAPPED");
    gfx->setCursor(8, 56);
    gfx->print("MODE: AUTO-CYCLE");
  }

  gfx->setTextSize(1);
  gfx->setTextColor(PIP_DIM, PIP_BG);
  gfx->setCursor(6, 114);
  gfx->print("AUTO 8s / CMD NEXT");
}

void setup() {
  parseCompileTime();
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
  drawPage();
  setBacklight(true);
}

void loop() {
  uint32_t now = millis();

  while (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    cmd.toUpperCase();
    if (cmd == "NEXT") {
      screenIdx = (screenIdx + 1) % 3;
      chromeDirty = true;
      lastPageMs = now;
      drawPage();
    }
  }

  if (now - lastPageMs >= 8000) {
    screenIdx = (screenIdx + 1) % 3;
    chromeDirty = true;
    lastPageMs = now;
    drawPage();
  } else if (now - lastDrawMs >= 1000) {
    drawPage();
    lastDrawMs = now;
  }

  delay(50);
}
