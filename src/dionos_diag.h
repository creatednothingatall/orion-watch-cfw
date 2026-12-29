#pragma once
#include <Arduino.h>

struct BatteryDiag {
  float refPinV = 0.0f;
  float battCal = 4.30f;
  bool valid = false;
  bool charging = false;
};

static inline void formatDiagLine(const BatteryDiag &d, char *out, size_t len) {
  if (d.charging) {
    snprintf(out, len, "CAL:%.2f (CHG)", d.battCal);
  } else if (d.valid) {
    snprintf(out, len, "CAL:%.2f (%.2fV)", d.battCal, d.refPinV);
  } else {
    snprintf(out, len, "CAL:%.2f (R:%.2fV)", d.battCal, d.refPinV);
  }
}
