#include <Arduino.h>
#include <Arduino_GFX_Library.h>

static constexpr int BL_PIN = 36;
static constexpr uint16_t COLOR_BLACK = 0x0000;
static constexpr uint16_t COLOR_WHITE = 0xFFFF;
static constexpr uint16_t COLOR_RED   = 0xF800;
static constexpr uint16_t COLOR_GREEN = 0x07E0;
static constexpr uint16_t COLOR_BLUE  = 0x001F;

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  18 /* DC */, -1 /* CS */, 20 /* SCK */, 19 /* MOSI */, GFX_NOT_DEFINED /* MISO */
);
Arduino_GFX *gfx = new Arduino_ST7789(
  bus, 17 /* RST */, 0 /* rotation */, false /* IPS */, 128 /* width */, 128 /* height */
);

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(BL_PIN, OUTPUT);
  digitalWrite(BL_PIN, HIGH);

  Serial.println("GFX: init start");
  if (!gfx->begin()) {
    Serial.println("GFX: begin() failed");
  }

  gfx->fillScreen(COLOR_RED);
  Serial.println("GFX: RED");
  delay(1000);

  gfx->fillScreen(COLOR_GREEN);
  Serial.println("GFX: GREEN");
  delay(1000);

  gfx->fillScreen(COLOR_BLUE);
  Serial.println("GFX: BLUE");
  delay(1000);

  gfx->fillScreen(COLOR_BLACK);
  gfx->setTextColor(COLOR_WHITE);
  gfx->setCursor(10, 56);
  gfx->setTextSize(2);
  gfx->println("ORION OK");
  Serial.println("GFX: DONE");
}

void loop() {
  delay(1000);
}
