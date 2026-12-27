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

// Start with ST7789 240x240 inverted (most common when active-low BL lights the glass)
Arduino_GFX *gfx = new Arduino_ST7789(
  bus, 17 /* RST */, 0 /* rotation */, true /* IPS */, 240 /* width */, 240 /* height */
);

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(BL_PIN, OUTPUT);
  digitalWrite(BL_PIN, LOW); // Backlight ON (active-low)
  Serial.println("BL=LOW (ON)");

  if (!gfx->begin()) {
    Serial.println("GFX: begin() failed");
  }

  gfx->invertDisplay(true);
  gfx->fillScreen(COLOR_RED);
  Serial.println("RED");
  delay(1500);

  gfx->fillScreen(COLOR_GREEN);
  Serial.println("GREEN");
  delay(1500);

  gfx->fillScreen(COLOR_BLUE);
  Serial.println("BLUE");
  delay(1500);

  gfx->fillScreen(COLOR_BLACK);
  gfx->setTextColor(COLOR_WHITE, COLOR_BLACK);
  gfx->setCursor(20, 110);
  gfx->setTextSize(3);
  gfx->println("ORION OK");
  Serial.println("DONE");
}

void loop() {
  delay(5000);
}
