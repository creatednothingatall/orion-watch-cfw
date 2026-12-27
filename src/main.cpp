#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <esp_sleep.h>

static constexpr int TFT_BL_PIN   = 36; // Active-low backlight
static constexpr int TFT_RST_PIN  = 17;
static constexpr int TFT_DC_PIN   = 18;
static constexpr int TFT_MOSI     = 19;
static constexpr int TFT_SCK      = 20;
static constexpr int SIDE_BTN_PIN = 13;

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

static void setBacklight(bool on) {
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, on ? LOW : HIGH);
}

void setup() {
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
  Serial.printf("MANUAL bus=%d gfx=%d\n", busOk, gfxOk);

  gfx->invertDisplay(true);
  gfx->fillScreen(0x0000);
  gfx->drawRect(2, 2, 124, 124, 0x07E0);
  gfx->setTextColor(0x07E0, 0x0000);
  gfx->setTextSize(2);
  gfx->setCursor(14, 42);
  gfx->print("ORION");
  gfx->setTextSize(1);
  gfx->setCursor(14, 72);
  gfx->print("MANUAL BASELINE");

  setBacklight(true);
}

void loop() {
  static uint32_t heldSince = 0;
  uint32_t now = millis();

  if (digitalRead(SIDE_BTN_PIN) == LOW) {
    if (heldSince == 0) heldSince = now;
    if (now - heldSince >= 2000) {
      setBacklight(false);
      gfx->displayOff();
      esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(SIDE_BTN_PIN), 0);
      esp_deep_sleep_start();
    }
  } else {
    heldSince = 0;
  }

  delay(50);
}
