#include <Arduino.h>
#include <Arduino_GFX_Library.h>

static constexpr int BL_PIN = 36;

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  18 /* DC */, -1 /* CS */, 20 /* SCK */, 19 /* MOSI */, GFX_NOT_DEFINED /* MISO */
);

// Try 240x240 ST7789 with IPS on first (common on small watch modules)
Arduino_GFX *gfx = new Arduino_ST7789(
  bus, 17 /* RST */, 0 /* rotation */, true /* IPS */, 240 /* width */, 240 /* height */
);

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(BL_PIN, OUTPUT);
  digitalWrite(BL_PIN, HIGH);
  Serial.println("BL=HIGH");

  if (!gfx->begin()) {
    Serial.println("GFX: begin() failed");
  }

  gfx->fillScreen(0xF800); // Red
  delay(1200);
  gfx->fillScreen(0x07E0); // Green
  delay(1200);
  gfx->fillScreen(0x001F); // Blue
  delay(1200);

  gfx->invertDisplay(true);
  gfx->fillScreen(0xFFFF);
  delay(1200);

  // Flip backlight polarity in case IO36 is active-low
  digitalWrite(BL_PIN, LOW);
  Serial.println("BL=LOW");
  gfx->invertDisplay(false);
  gfx->fillScreen(0xF800);
}

void loop() {
  delay(2000);
}
