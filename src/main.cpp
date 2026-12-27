#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <esp_sleep.h>

static constexpr int TFT_BL_PIN    = 36;
static constexpr int TFT_RST_PIN   = 17;
static constexpr int TFT_DC_PIN    = 18;
static constexpr int TFT_MOSI      = 19;
static constexpr int TFT_SCK       = 20;
static constexpr int POWEROFF_PIN  = 25;
static constexpr int SIDE_BTN_PIN  = 13; // Button near the display

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  TFT_DC_PIN,
  GFX_NOT_DEFINED /* CS tied to GND */,
  TFT_SCK,
  TFT_MOSI,
  GFX_NOT_DEFINED /* MISO */
);

Arduino_GFX *gfx = new Arduino_ST7735(
  bus,
  TFT_RST_PIN,
  3 /* rotation: upright */,
  true /* IPS */,
  128 /* width */,
  128 /* height */
);

void powerOffWatch() {
  Serial.println("PWR: shutting down");
  gfx->displayOff();
  digitalWrite(TFT_BL_PIN, HIGH); // Active-low backlight OFF

  pinMode(POWEROFF_PIN, OUTPUT);
  digitalWrite(POWEROFF_PIN, HIGH);
  delay(200);

  // Fallback if USB/VBUS holds the rail up: sleep until IO13 is pressed again
  esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(SIDE_BTN_PIN), 0);
  esp_deep_sleep_start();
}

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(SIDE_BTN_PIN, INPUT_PULLUP);
  pinMode(POWEROFF_PIN, INPUT);
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, LOW); // Active-low backlight ON

  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(50);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(150);

  bool busOk = bus->begin();
  bool gfxOk = gfx->begin();
  Serial.printf("bus=%d gfx=%d\n", busOk, gfxOk);

  gfx->invertDisplay(true);
  gfx->fillScreen(0x0000);
  gfx->fillRect(0, 0, 128, 42, 0xF800);
  gfx->fillRect(0, 42, 128, 42, 0x07E0);
  gfx->fillRect(0, 84, 128, 44, 0x001F);
  gfx->setTextColor(0xFFFF, 0x0000);
  gfx->setCursor(8, 56);
  gfx->setTextSize(2);
  gfx->println("ORION OK");
}

void loop() {
  static uint32_t heldSince = 0;

  if (digitalRead(SIDE_BTN_PIN) == LOW) {
    if (heldSince == 0) heldSince = millis();
    if (millis() - heldSince >= 1500) {
      powerOffWatch();
    }
  } else {
    heldSince = 0;
  }

  delay(50);
}
