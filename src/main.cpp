#include <Arduino.h>
#include <Arduino_GFX_Library.h>

static constexpr int TFT_BL_PIN  = 32;
static constexpr int TFT_RST_PIN = 21;
static constexpr int TFT_DC_PIN  = 22;
static constexpr int TFT_MOSI    = 23;
static constexpr int TFT_SCK     = 24;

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
  0 /* rotation */,
  false /* IPS */,
  128 /* width */,
  128 /* height */
);

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, HIGH);

  // Manual hardware reset pulse matching schematic TFT_RESET (IO21)
  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(50);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(150);

  Serial.print("bus->begin: ");
  Serial.println(bus->begin());
  Serial.print("gfx->begin: ");
  Serial.println(gfx->begin());

  gfx->fillScreen(0xF800); // Red
  delay(1000);
  gfx->fillScreen(0x07E0); // Green
  delay(1000);
  gfx->fillScreen(0x001F); // Blue
  delay(1000);
  gfx->fillScreen(0x0000);
  gfx->setTextColor(0xFFFF, 0x0000);
  gfx->setCursor(10, 56);
  gfx->setTextSize(2);
  gfx->println("ORION OK");
  Serial.println("SCHEMATIC TFT DONE");
}

void loop() {
  delay(2000);
}
