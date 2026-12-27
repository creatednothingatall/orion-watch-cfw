#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <esp_sleep.h>
#include <esp_system.h>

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

static esp_reset_reason_t lastResetReason;
static esp_sleep_wakeup_cause_t lastWakeCause;
static uint32_t bootMs = 0;
static bool blTurnedOff = false;

static void setBacklight(bool on) {
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, on ? LOW : HIGH); // Active-low
}

void setup() {
  lastResetReason = esp_reset_reason();
  lastWakeCause = esp_sleep_get_wakeup_cause();

  Serial.begin(115200);
  delay(350);
  Serial.printf("BARE BOOT rst=%d wake=%d\n", (int)lastResetReason, (int)lastWakeCause);

  pinMode(SIDE_BTN_PIN, INPUT_PULLUP);
  setBacklight(false);

  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(80);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(160);

  bool busOk = bus->begin(12000000);
  bool gfxOk = gfx->begin(12000000);
  Serial.printf("BARE bus=%d gfx=%d\n", busOk, gfxOk);

  gfx->invertDisplay(true);
  gfx->fillScreen(0x0000);
  gfx->drawRect(2, 2, 124, 124, 0x07E0);

  gfx->setTextColor(0x07E0, 0x0000);
  gfx->setTextSize(2);
  gfx->setCursor(14, 24);
  gfx->print("DIONOS");

  gfx->setTextSize(1);
  gfx->setCursor(14, 52);
  gfx->printf("RST:%d  WAKE:%d", (int)lastResetReason, (int)lastWakeCause);
  gfx->setCursor(14, 70);
  gfx->print("NO IO25 TOUCHED");
  gfx->setCursor(14, 88);
  gfx->print("BL OFF IN 3s");

  bootMs = millis();
  setBacklight(true);
}

void loop() {
  uint32_t now = millis();

  // Turn backlight off after 3 seconds to isolate backlight current draw on battery
  if (!blTurnedOff && (now - bootMs >= 3000)) {
    setBacklight(false);
    blTurnedOff = true;
    Serial.println("BL OFF - UNPLUG USB NOW");
  }

  // Side button (IO13) tap toggles backlight back on/off so you can check if it's still alive
  static bool prevBtn = HIGH;
  bool curBtn = digitalRead(SIDE_BTN_PIN);
  if (prevBtn == HIGH && curBtn == LOW) {
    setBacklight(blTurnedOff);
    blTurnedOff = !blTurnedOff;
    delay(200);
  }
  prevBtn = curBtn;

  delay(25);
}
