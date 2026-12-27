#include <Arduino.h>
#include <Arduino_GFX_Library.h>

static constexpr int BL_PIN = 36;

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  18 /* DC */,
  GFX_NOT_DEFINED /* CS */,
  20 /* SCK */,
  19 /* MOSI */,
  GFX_NOT_DEFINED /* MISO */
);

// Test 1: GC9107 (common on 128x128 square panels)
Arduino_GFX *gfx = new Arduino_GC9107(
  bus,
  17 /* RST */,
  0 /* rotation */,
  true /* IPS */
);

// Test 2 (if GC9107 stays white, comment out Test 1 and uncomment below):
// Arduino_GFX *gfx = new Arduino_NV3023(
//   bus, 17 /* RST */, 0 /* rotation */, true /* IPS */
// );

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(BL_PIN, OUTPUT);
  digitalWrite(BL_PIN, LOW); // Active-low backlight ON

  if (!gfx->begin()) {
    Serial.println("GFX: begin() failed");
  }

  gfx->fillScreen(0xF800); // Red
  gfx->fillRect(0, 32, 128, 32, 0x07E0); // Green band
  gfx->fillRect(0, 64, 128, 32, 0x001F); // Blue band
  gfx->fillRect(0, 96, 128, 32, 0x0000); // Black band
  gfx->drawRect(0, 0, 128, 128, 0xFFFF); // White border
  Serial.println("GC9107: DONE");
}

void loop() {
  delay(5000);
}
