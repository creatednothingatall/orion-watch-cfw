#include <Arduino.h>
#include <Arduino_GFX_Library.h>

static constexpr int BL_PIN = 36;
static constexpr uint16_t COLOR_BLACK = 0x0000;
static constexpr uint16_t COLOR_WHITE = 0xFFFF;
static constexpr uint16_t COLOR_RED   = 0xF800;
static constexpr uint16_t COLOR_GREEN = 0x07E0;
static constexpr uint16_t COLOR_BLUE  = 0x001F;

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  18 /* DC */, GFX_NOT_DEFINED /* CS */, 20 /* SCK */, 19 /* MOSI */, GFX_NOT_DEFINED /* MISO */
);

// Square ST7789 128x128 with explicit column/row offsets (common on square modules)
Arduino_GFX *gfx = new Arduino_ST7789(
  bus,
  17 /* RST */,
  0 /* rotation */,
  true /* IPS */,
  128 /* width */,
  128 /* height */,
  2 /* col_offset1 */,
  1 /* row_offset1 */,
  2 /* col_offset2 */,
  1 /* row_offset2 */
);

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(BL_PIN, OUTPUT);
  digitalWrite(BL_PIN, LOW); // Active-low backlight ON
  Serial.println("SQ: BL=LOW");

  if (!gfx->begin()) {
    Serial.println("SQ: begin() failed");
  }

  gfx->fillScreen(COLOR_RED);
  Serial.println("SQ: RED");
  delay(1200);

  gfx->fillScreen(COLOR_GREEN);
  Serial.println("SQ: GREEN");
  delay(1200);

  gfx->fillScreen(COLOR_BLUE);
  Serial.println("SQ: BLUE");
  delay(1200);

  gfx->fillScreen(COLOR_BLACK);
  gfx->setTextColor(COLOR_WHITE, COLOR_BLACK);
  gfx->setCursor(8, 56);
  gfx->setTextSize(2);
  gfx->println("ORION OK");
  Serial.println("SQ: DONE");
}

void loop() {
  delay(5000);
}
