#include <Arduino.h>
#include <Arduino_GFX_Library.h>

static constexpr int TFT_BL_PIN  = 36;
static constexpr int TFT_RST_PIN = 17;
static constexpr int TFT_DC_PIN  = 18;
static constexpr int TFT_MOSI    = 19;
static constexpr int TFT_SCK     = 20;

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
  1 /* rotation: use 1 (90 CW) or 3 (270 CW) if upside down */,
  true /* IPS */,
  128 /* width */,
  128 /* height */
);

void setup() {
  Serial.begin(115200);
  delay(800);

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
  delay(2000);
}
