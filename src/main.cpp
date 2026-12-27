#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <esp_sleep.h>
#include <WiFi.h>

// Display & hardware pins (Orion Watch baseline)
static constexpr int TFT_BL_PIN     = 36;
static constexpr int TFT_RST_PIN    = 17;
static constexpr int TFT_DC_PIN     = 18;
static constexpr int TFT_MOSI       = 19;
static constexpr int TFT_SCK        = 20;
static constexpr int POWEROFF_PIN   = 25;
static constexpr int SIDE_BTN_PIN   = 13;

// Schematic controls & telemetry
static constexpr int BAT_ADC_PIN    = 12;
static constexpr int USB_DET_PIN    = 14;
static constexpr int JOG_PUSH_PIN   = 35;

// Pip-Boy RGB565 palette
static constexpr uint16_t PIP_BG     = 0x0000;
static constexpr uint16_t PIP_GREEN  = 0x07E0;
static constexpr uint16_t PIP_DIM    = 0x0320;
static constexpr uint16_t PIP_AMBER  = 0xFD20;

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  TFT_DC_PIN,
  GFX_NOT_DEFINED,
  TFT_SCK,
  TFT_MOSI,
  GFX_NOT_DEFINED
);

Arduino_GFX *panel = new Arduino_ST7735(
  bus,
  TFT_RST_PIN,
  1,     // Upright baseline
  true,  // IPS
  128,
  128,
  0, 0, 0, 0
);

// Offscreen 128x128 RGB565 framebuffer so partial draws never clip or leave strips
Arduino_Canvas *fb = new Arduino_Canvas(128, 128, panel, 0, 0);

enum UiState {
  STATE_BOOT,
  STATE_WATCHFACE,
  STATE_MENU
};

static UiState uiState = STATE_BOOT;
static uint32_t bootStartMs = 0;
static uint32_t lastDrawMs = 0;
static int menuIndex = 0; // 0 = Power Off, 1 = Reboot, 2 = Back
static bool menuNeedsRedraw = true;

#if defined(CONFIG_IDF_TARGET_ESP32S3)
extern "C" float temperatureRead();
#endif

static void setBacklight(bool on) {
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, on ? LOW : HIGH);
}

static void scrubEntireGramBlack() {
  // Force normal display mode and clear 132x162 GRAM backing store
  bus->sendCommand(0x13);

  bus->sendCommand(0x2A);
  bus->sendData(0x00);
  bus->sendData(0x00);
  bus->sendData(0x00);
  bus->sendData(0x83); // 131

  bus->sendCommand(0x2B);
  bus->sendData(0x00);
  bus->sendData(0x00);
  bus->sendData(0x00);
  bus->sendData(0xA1); // 161

  bus->sendCommand(0x2C);
  const uint32_t totalPixels = 132UL * 162UL;
  for (uint32_t i = 0; i < totalPixels; i++) {
    bus->sendData(0x00);
    bus->sendData(0x00);
  }
}

static void flushCanvas() {
  fb->flush();
}

static void powerOffWatch() {
  Serial.println("DIONOS: POWER OFF");
  setBacklight(false);
  fb->fillScreen(PIP_BG);
  flushCanvas();
  scrubEntireGramBlack();
  panel->displayOff();

  pinMode(POWEROFF_PIN, OUTPUT);
  digitalWrite(POWEROFF_PIN, HIGH);
  delay(200);

  esp_sleep_enable_ext0_wakeup(static_cast<gpio_num_t>(SIDE_BTN_PIN), 0);
  esp_deep_sleep_start();
}

static void rebootWatch() {
  Serial.println("DIONOS: REBOOT");
  setBacklight(false);
  delay(120);
  ESP.restart();
}

static float readBatteryVolts() {
  uint32_t raw = analogReadMilliVolts(BAT_ADC_PIN);
  return (raw / 1000.0f) * 2.0f;
}

static int batteryPercent(float volts) {
  int pct = (int)((volts - 3.30f) / (4.20f - 3.30f) * 100.0f);
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

static void drawBootScreen(uint32_t elapsedMs) {
  const int progress = min(100, (int)((elapsedMs * 100) / 2000));

  fb->fillScreen(PIP_BG);
  fb->drawRect(2, 2, 124, 124, PIP_GREEN);
  fb->drawRect(5, 5, 118, 118, PIP_DIM);

  fb->setTextColor(PIP_GREEN, PIP_BG);
  fb->setTextSize(2);
  fb->setCursor(16, 16);
  fb->print("DIONOS");

  fb->setTextSize(1);
  fb->setTextColor(PIP_DIM, PIP_BG);
  fb->setCursor(14, 38);
  fb->print("PIP-OS REV 1.0");

  fb->setTextColor(PIP_GREEN, PIP_BG);
  fb->setCursor(12, 58);
  fb->print(progress < 35 ? "INIT SPI BUS..." :
            progress < 70 ? "READ TELEMETRY." :
                            "HUD READY");

  int scanY = 10 + (int)((elapsedMs / 35) % 106);
  fb->drawFastHLine(7, scanY, 114, PIP_DIM);

  fb->drawRect(12, 80, 104, 14, PIP_GREEN);
  int fillW = (100 * progress) / 100;
  if (fillW > 0) {
    fb->fillRect(14, 82, fillW, 10, PIP_GREEN);
  }

  fb->setTextColor(PIP_GREEN, PIP_BG);
  fb->setCursor(44, 102);
  fb->printf("%3d%%", progress);

  flushCanvas();
}

static void drawWatchFace() {
  fb->fillScreen(PIP_BG);
  fb->drawRect(1, 1, 126, 126, PIP_GREEN);
  fb->drawFastHLine(1, 18, 126, PIP_GREEN);
  fb->drawFastHLine(1, 78, 126, PIP_DIM);
  fb->drawFastHLine(1, 106, 126, PIP_DIM);

  float vbatt = readBatteryVolts();
  int bpct = batteryPercent(vbatt);
  bool usbPresent = (digitalRead(USB_DET_PIN) == HIGH);

  // Header
  fb->setTextSize(1);
  fb->setTextColor(PIP_GREEN, PIP_BG);
  fb->setCursor(6, 6);
  fb->print("DIONOS");

  fb->setTextColor(usbPresent ? PIP_AMBER : PIP_GREEN, PIP_BG);
  fb->setCursor(82, 6);
  fb->printf("%s%3d%%", usbPresent ? "+" : "", bpct);

  // Clock (uptime until RTC sync)
  uint32_t sec = millis() / 1000;
  uint32_t hh = (sec / 3600) % 100;
  uint32_t mm = (sec / 60) % 60;
  uint32_t ss = sec % 60;

  fb->setTextSize(3);
  fb->setTextColor(PIP_GREEN, PIP_BG);
  fb->setCursor(8, 28);
  fb->printf("%02lu:%02lu", (unsigned long)hh, (unsigned long)mm);

  fb->setTextSize(1);
  fb->setTextColor(PIP_DIM, PIP_BG);
  fb->setCursor(100, 44);
  fb->printf(":%02lu", (unsigned long)ss);

  // Date
  fb->setTextColor(PIP_GREEN, PIP_BG);
  fb->setCursor(8, 63);
  fb->print("2026-12-27  SUN");

  // Telemetry
  uint32_t freeHeapKb = ESP.getFreeHeap() / 1024;
  float chipTemp = 0.0f;
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  chipTemp = temperatureRead();
#endif

  fb->setCursor(6, 84);
  fb->printf("%.2fV  HEAP %luK", vbatt, (unsigned long)freeHeapKb);

  fb->setCursor(6, 95);
  if (chipTemp > 0.0f && chipTemp < 120.0f) {
    fb->printf("%.1fC  %luMHz", chipTemp, (unsigned long)getCpuFrequencyMhz());
  } else {
    fb->printf("CPU %luMHz", (unsigned long)getCpuFrequencyMhz());
  }

  // Footer
  fb->setTextColor(PIP_AMBER, PIP_BG);
  fb->setCursor(6, 113);
  fb->print("JOG:PWR  13:OFF");

  flushCanvas();
}

static void drawPowerMenu() {
  fb->fillScreen(PIP_BG);
  fb->drawRect(3, 3, 122, 122, PIP_GREEN);
  fb->fillRect(3, 3, 122, 20, PIP_GREEN);

  fb->setTextSize(1);
  fb->setTextColor(PIP_BG, PIP_GREEN);
  fb->setCursor(24, 9);
  fb->print("POWER MENU");

  const char *items[3] = {
    "POWER OFF",
    "REBOOT",
    "BACK TO HUD"
  };

  for (int i = 0; i < 3; i++) {
    int y = 34 + i * 24;
    bool sel = (i == menuIndex);
    fb->fillRect(10, y - 3, 108, 18, sel ? PIP_GREEN : PIP_BG);
    fb->setTextColor(sel ? PIP_BG : PIP_GREEN, sel ? PIP_GREEN : PIP_BG);
    fb->setCursor(18, y + 2);
    fb->print(items[i]);
  }

  fb->setTextColor(PIP_DIM, PIP_BG);
  fb->setCursor(10, 111);
  fb->print("JOG:CYC/OK 13:OFF");

  flushCanvas();
}

void setup() {
  Serial.begin(115200);
  delay(350);

  pinMode(POWEROFF_PIN, INPUT);
  pinMode(SIDE_BTN_PIN, INPUT_PULLUP);
  pinMode(JOG_PUSH_PIN, INPUT_PULLUP);
  pinMode(USB_DET_PIN, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(BAT_ADC_PIN, ADC_11db);

  setBacklight(false);

  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(80);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(160);

  bool busOk = bus->begin(12000000);
  bool gfxOk = fb->begin(12000000);
  Serial.printf("DIONOS bus=%d fb=%d\n", busOk, gfxOk);

  panel->invertDisplay(true);
  scrubEntireGramBlack();

  bootStartMs = millis();
  drawBootScreen(0);
  setBacklight(true);
}

void loop() {
  uint32_t now = millis();

  // Hold side button (IO13) = power off
  static uint32_t sideHoldStart = 0;
  if (digitalRead(SIDE_BTN_PIN) == LOW) {
    if (sideHoldStart == 0) sideHoldStart = now;
    if (now - sideHoldStart >= 1500) {
      powerOffWatch();
    }
  } else {
    sideHoldStart = 0;
  }

  static bool prevJogPush = HIGH;
  bool curJogPush = digitalRead(JOG_PUSH_PIN);
  bool jogPressed = (prevJogPush == HIGH && curJogPush == LOW);
  prevJogPush = curJogPush;

  if (uiState == STATE_BOOT) {
    uint32_t elapsed = now - bootStartMs;
    if (now - lastDrawMs >= 90) {
      drawBootScreen(elapsed);
      lastDrawMs = now;
    }
    if (elapsed >= 2100) {
      uiState = STATE_WATCHFACE;
      lastDrawMs = 0;
    }
    delay(20);
    return;
  }

  if (uiState == STATE_WATCHFACE) {
    if (jogPressed) {
      uiState = STATE_MENU;
      menuIndex = 0;
      menuNeedsRedraw = true;
      delay(180);
      return;
    }
    if (now - lastDrawMs >= 500) {
      drawWatchFace();
      lastDrawMs = now;
    }
  } else if (uiState == STATE_MENU) {
    if (jogPressed) {
      if (menuIndex == 0) {
        powerOffWatch();
      } else if (menuIndex == 1) {
        rebootWatch();
      } else {
        uiState = STATE_WATCHFACE;
        lastDrawMs = 0;
      }
      delay(180);
      return;
    }

    static uint32_t lastCycleMs = 0;
    if (curJogPush == LOW && (now - lastCycleMs >= 650)) {
      menuIndex = (menuIndex + 1) % 3;
      menuNeedsRedraw = true;
      lastCycleMs = now;
    }

    if (menuNeedsRedraw) {
      drawPowerMenu();
      menuNeedsRedraw = false;
    }
  }

  delay(25);
}
