#include <Arduino.h>
#include <TFT_eSPI.h>

TFT_eSPI tft = TFT_eSPI();
TFT_eSprite faceSprite = TFT_eSprite(&tft);

void drawCenteredBoot(const char* title, const char* subtitle) {
  tft.fillScreen(TFT_BLACK);
  tft.setTextDatum(MC_DATUM);

  const int cx = tft.width() / 2;
  const int cy = tft.height() / 2;

  tft.setTextColor(TFT_CYAN, TFT_BLACK);
  tft.drawString(title, cx, cy - 16, 4);

  tft.setTextColor(TFT_SILVER, TFT_BLACK);
  tft.drawString(subtitle, cx, cy + 16, 2);
}

void drawCenteredWatchFace(const char* timeStr, const char* dateStr) {
  if (faceSprite.width() == 0) {
    faceSprite.createSprite(tft.width(), tft.height());
  }

  faceSprite.fillSprite(TFT_BLACK);
  faceSprite.setTextDatum(MC_DATUM);

  const int cx = faceSprite.width() / 2;
  const int cy = faceSprite.height() / 2;

  faceSprite.setTextColor(TFT_WHITE, TFT_BLACK);
  faceSprite.drawString(timeStr, cx, cy - 10, 7);

  faceSprite.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  faceSprite.drawString(dateStr, cx, cy + 34, 2);

  faceSprite.pushSprite(0, 0);
}

void setup() {
  Serial.begin(115200);
  tft.init();
  tft.setRotation(0);

#ifdef TFT_BL
  pinMode(TFT_BL, OUTPUT);
  digitalWrite(TFT_BL, HIGH);
#endif

  drawCenteredBoot("ORION OS", "BOOTING...");
  delay(1200);
}

void loop() {
  static unsigned long lastTick = 0;
  static uint32_t secs = 0;

  if (millis() - lastTick >= 1000) {
    lastTick = millis();
    secs++;

    char timeBuf[8];
    char dateBuf[16];
    snprintf(timeBuf, sizeof(timeBuf), "%02lu:%02lu", (secs / 60) % 24, secs % 60);
    snprintf(dateBuf, sizeof(dateBuf), "SAT 26 DEC");

    drawCenteredWatchFace(timeBuf, dateBuf);
  }
}
