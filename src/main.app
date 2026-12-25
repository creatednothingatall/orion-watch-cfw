#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <RTClib.h>

// Orion Watch v1.0 Pinout
#define I2C_SDA 8
#define I2C_SCL 9

#define TFT_CS  10
#define TFT_DC  11
#define TFT_RST 15
#define TFT_BL  36

#define BTN_SIDE   14
#define LEVER_LEFT 1
#define LEVER_PUSH 2
#define LEVER_RIGHT 3

Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);
RTC_PCF8563 rtc;

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);

  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);

  pinMode(BTN_SIDE, INPUT_PULLUP);
  pinMode(LEVER_LEFT, INPUT_PULLUP);
  pinMode(LEVER_PUSH, INPUT_PULLUP);
  pinMode(LEVER_RIGHT, INPUT_PULLUP);

  tft.initR(INITR_144GREENTAB);
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextWrap(false);

  tft.setCursor(10, 20);
  tft.setTextColor(ST77XX_CYAN);
  tft.setTextSize(2);
  tft.println("ORION OS");

  tft.setCursor(10, 50);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(1);
  tft.println("v0.1 Boot OK");

  if (!rtc.begin(&Wire)) {
    tft.setCursor(10, 70);
    tft.setTextColor(ST77XX_RED);
    tft.println("RTC: NOT FOUND");
  } else {
    tft.setCursor(10, 70);
    tft.setTextColor(ST77XX_GREEN);
    tft.println("RTC: READY");
  }
}

void loop() {
  delay(100);
}
