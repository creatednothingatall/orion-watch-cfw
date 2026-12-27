#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <esp_sleep.h>
#include <esp_system.h>

static constexpr int TFT_BL_PIN     = 36; // Active-low backlight
static constexpr int TFT_RST_PIN    = 17;
static constexpr int TFT_DC_PIN     = 18;
static constexpr int TFT_MOSI       = 19;
static constexpr int TFT_SCK        = 20;
static constexpr int SIDE_BTN_PIN   = 13;
static constexpr int POWEROFF_PIN   = 25; // Power-hold latch (active-low hold)

// Pip-Boy RGB565 palette
static constexpr uint16_t PIP_BG    = 0x0000;
static constexpr uint16_t PIP_GREEN = 0x07E0;
static constexpr uint16_t PIP_DIM   = 0x0320;
static constexpr uint16_t PIP_AMBER = 0xFD20;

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

static void holdPowerRail(bool keepOn) {
  pinMode(POWEROFF_PIN, OUTPUT);
  // Active-low hold: LOW keeps power rail latched; HIGH releases it
  digitalWrite(POWEROFF_PIN, keepOn ? LOW : HIGH);
}

static void setBacklight(bool on) {
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, on ? LOW : HIGH);
}

static void enterDeepSleep() {
  setBacklight(false);
  gfx->fillScreen(PIP_BG);
  gfx->displayOff();
  delay(100);
  holdPowerRail(false);
  esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(SIDE_BTN_PIN), 0);
  esp_deep_sleep_start();
}

void setup() {
  // Latch power rail first before display/SPI startup
  holdPowerRail(true);
  lastResetReason = esp_reset_reason();

  Serial.begin(115200);
  delay(350);

  pinMode(SIDE_BTN_PIN, INPUT_PULLUP);
  setBacklight(false);

  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(80);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(160);

  bool busOk = bus->begin(12000000);
  bool gfxOk = gfx->begin(12000000);
  Serial.printf("DIONOS rst=%d bus=%d gfx=%d\n", (int)lastResetReason, busOk, gfxOk);

  gfx->invertDisplay(true);
  gfx->fillScreen(PIP_BG);
  gfx->drawRect(2, 2, 124, 124, PIP_GREEN);
  gfx->drawFastHLine(2, 22, 124, PIP_DIM);

  gfx->setTextColor(PIP_AMBER, PIP_BG);
  gfx->setTextSize(1);
  gfx->setCursor(10, 8);
  gfx->printf("RST:%d  LATCH:LO", (int)lastResetReason);

  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setTextSize(2);
  gfx->setCursor(16, 40);
  gfx->print("DIONOS");

  gfx->setTextSize(1);
  gfx->setCursor(12, 72);
  gfx->print("UNPLUG USB TO TEST");
  gfx->setCursor(12, 88);
  gfx->print("HOLD 13: SLEEP");

  setBacklight(true);
}

void loop() {
  static uint32_t heldSince = 0;
  uint32_t now = millis();

  if (digitalRead(SIDE_BTN_PIN) == LOW) {
    if (heldSince == 0) heldSince = now;
    if (now - heldSince >= 2000) {
      enterDeepSleep();
    }
  } else {
    heldSince = 0;
  }

  delay(50);
}
