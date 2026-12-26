#include <Arduino.h>

static constexpr int BL_PIN = 36;

void setup() {
  Serial.begin(115200);
  delay(800);

  pinMode(BL_PIN, OUTPUT);
  digitalWrite(BL_PIN, HIGH);

  Serial.println("ALIVE: setup() reached, NO TFT_eSPI");
}

void loop() {
  static uint32_t tick = 0;
  static bool blState = true;

  delay(1000);
  tick++;
  blState = !blState;
  digitalWrite(BL_PIN, blState ? HIGH : LOW);

  Serial.printf("TICK %lu | IO36=%d\n", static_cast<unsigned long>(tick), blState ? 1 : 0);
}
