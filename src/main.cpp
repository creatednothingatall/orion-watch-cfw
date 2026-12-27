#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <esp_sleep.h>

static constexpr int TFT_BL_PIN    = 36;
static constexpr int TFT_RST_PIN   = 17;
static constexpr int TFT_DC_PIN    = 18;
static constexpr int TFT_MOSI      = 19;
static constexpr int TFT_SCK       = 20;
static constexpr int POWEROFF_PIN  = 25;
static constexpr int SIDE_BTN_PIN  = 13;

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  TFT_DC_PIN,
  GFX_NOT_DEFINED /* CS tied to GND */,
  TFT_SCK,
  TFT_MOSI,
  GFX_NOT_DEFINED /* MISO */
);

// Explicit zero offsets help prevent stale GRAM window wrap
Arduino_GFX *gfx = new Arduino_ST7735(
  bus,
  TFT_RST_PIN,
  1 /* rotation: swap to 3 if upside down */,
  true /* IPS */,
  128 /* width */,
  128 /* height */,
  0, 0, 0, 0
);

void powerOffWatch() {
  Serial.println("PWR: shutting down");
  gfx->displayOff();
  digitalWrite(TFT_BL_PIN, HIGH); // Backlight OFF (active-low)

  pinMode(POWEROFF_PIN, OUTPUT);
  digitalWrite(POWEROFF_PIN, HIGH);
  delay(200);

  esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(SIDE_BTN_PIN), 0);
  esp_deep_sleep_start();
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(POWEROFF_PIN, INPUT);
  pinMode(SIDE_BTN_PIN, INPUT_PULLUP);

  // Hold backlight OFF during reset & GRAM clear so dips don't flash white
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, HIGH);

  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(80);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(180);

  bool busOk = bus->begin(12000000);
  bool gfxOk = gfx->begin(12000000);
  Serial.printf("bus=%d gfx=%d\n", busOk, gfxOk);

  // Reset vertical scroll pointer (0x37 = VSCSAD -> 0x0000) if supported by bus
  uint8_t scrollZero[2] = {0x00, 0x00};
  bus->sendCommand(0x37);
  bus->sendData(scrollZero, sizeof(scrollZero));

  gfx->invertDisplay(true);
  gfx->fillScreen(0x0000);
  gfx->fillRect(0, 0, 128, 42, 0xF800);
  gfx->fillRect(0, 42, 128, 42, 0x07E0);
  gfx->fillRect(0, 84, 128, 44, 0x001F);
  gfx->setTextColor(0xFFFF, 0x0000);
  gfx->setCursor(8, 56);
  gfx->setTextSize(2);
  gfx->println("ORION OK");

  delay(120);
  digitalWrite(TFT_BL_PIN, LOW); // Backlight ON after draw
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
