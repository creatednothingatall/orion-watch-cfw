#include <Arduino.h>
#include <TFT_eSPI.h>

static constexpr int BL_PIN = 36;
TFT_eSPI tft = TFT_eSPI();

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(BL_PIN, OUTPUT);
  digitalWrite(BL_PIN, HIGH);

  tft.init();
  tft.setRotation(0);
  tft.fillScreen(TFT_RED);
  Serial.println("TFT: RED");
  delay(1500);

  tft.fillScreen(TFT_GREEN);
  Serial.println("TFT: GREEN");
  delay(1500);

  tft.fillScreen(TFT_BLUE);
  Serial.println("TFT: BLUE");
  delay(1500);

  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setCursor(10, 56);
  tft.print("ORION OK");
  Serial.println("TFT: READY");
}

void loop() {
  delay(5000);
}
