#include <Arduino.h>

static constexpr int BL_PIN = 36;

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(BL_PIN, OUTPUT);
  digitalWrite(BL_PIN, HIGH);

  Serial.println("OK: Orion base booted");
}

void loop() {
  static uint32_t sec = 0;
  delay(1000);
  sec++;
  Serial.printf("UP %lu s\n", static_cast<unsigned long>(sec));
}
