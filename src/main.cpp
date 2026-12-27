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
static constexpr int SIDE_BTN_PIN   = 13; // Button near display (active-low)

// Schematic controls & telemetry
static constexpr int BAT_ADC_PIN    = 12; // Battery sense
static constexpr int USB_DET_PIN    = 14; // USB detect (if wired; fallback safe)
static constexpr int JOG_LEFT_PIN   = 34; // Lever left
static constexpr int JOG_PUSH_PIN   = 35; // Jog wheel push
static constexpr int JOG_RIGHT_PIN  = 36; // Shared with BL on schematic notes; guarded below

// Pip-Boy RGB565 palette
static constexpr uint16_t PIP_BG     = 0x0000;
static constexpr uint16_t PIP_GREEN  = 0x07E0;
static constexpr uint16_t PIP_DIM    = 0x0320;
static constexpr uint16_t PIP_AMBER  = 0xFD20;
static constexpr uint16_t PIP_WHITE  = 0xFFFF;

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
  0, 0, 0, 0
);

enum UiState {
  STATE_BOOT,
  STATE_WATCHFACE,
  STATE_MENU
};

static UiState uiState = STATE_BOOT;
static uint32_t bootStartMs = 0;
static uint32_t lastDrawMs = 0;
static int menuIndex = 0; // 0 = Power Off, 1 = Reboot, 2 = Resume
static bool menuNeedsRedraw = true;
static bool watchNeedsFullClear = true;

#if defined(CONFIG_IDF_TARGET_ESP32S3)
extern "C" float temperatureRead();
#endif

static void setBacklight(bool on) {
  // Active-low backlight
  pinMode(TFT_BL_PIN, OUTPUT);
  digitalWrite(TFT_BL_PIN, on ? LOW : HIGH);
}

static void powerOffWatch() {
  Serial.println("DIONOS: POWER OFF");
  setBacklight(false);
  gfx->fillScreen(PIP_BG);
  gfx->displayOff();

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
  // Calibrate divider multiplier if your board uses a different ratio
  uint32_t raw = analogRead(BAT_ADC_PIN);
  float vPin = (raw / 4095.0f) * 3.3f;
  return vPin * 2.0f;
}

static int batteryPercent(float volts) {
  int pct = (int)((volts - 3.30f) / (4.20f - 3.30f) * 100.0f);
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

static void drawBootScreen(uint32_t elapsedMs) {
  const int progress = min(100, (int)((elapsedMs * 100) / 2200));

  if (elapsedMs < 80) {
    gfx->fillScreen(PIP_BG);
    gfx->drawRect(2, 2, 124, 124, PIP_GREEN);
    gfx->drawRect(5, 5, 118, 118, PIP_DIM);
  }

  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setTextSize(2);
  gfx->setCursor(16, 18);
  gfx->print("DIONOS");

  gfx->setTextSize(1);
  gfx->setCursor(16, 40);
  gfx->setTextColor(PIP_DIM, PIP_BG);
  gfx->print("ROBCO-ISH REV 1.0");

  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setCursor(12, 58);
  gfx->print(progress < 35 ? "INIT SPI BUS..." :
             progress < 70 ? "CALIBRATING ADC..." :
                             "MOUNTING HUD...");

  // CRT scanline flicker accent
  int scanY = 10 + (int)((elapsedMs / 35) % 108);
  gfx->drawFastHLine(6, scanY, 116, PIP_DIM);

  // Progress bar
  gfx->drawRect(12, 82, 104, 14, PIP_GREEN);
  int fillW = (100 * progress) / 100;
  if (fillW > 0) {
    gfx->fillRect(14, 84, fillW, 10, PIP_GREEN);
  }

  gfx->setCursor(44, 104);
  gfx->printf("%3d%%", progress);
}

static void drawWatchFace() {
  if (watchNeedsFullClear) {
    gfx->fillScreen(PIP_BG);
    gfx->drawRect(1, 1, 126, 126, PIP_GREEN);
    gfx->drawFastHLine(1, 18, 126, PIP_GREEN);
    gfx->drawFastHLine(1, 78, 126, PIP_DIM);
    gfx->drawFastHLine(1, 104, 126, PIP_DIM);
    watchNeedsFullClear = false;
  }

  // Top bar: DIONOS + USB/BAT status
  float vbatt = readBatteryVolts();
  int bpct = batteryPercent(vbatt);
  bool usbPresent = (digitalRead(USB_DET_PIN) == HIGH);

  gfx->setTextSize(1);
  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setCursor(6, 6);
  gfx->print("DIONOS");

  gfx->setTextColor(usbPresent ? PIP_AMBER : PIP_GREEN, PIP_BG);
  gfx->setCursor(74, 6);
  gfx->printf("%s%d%%", usbPresent ? "+" : "", bpct);

  // Center clock (uptime until RTC/NTP sync is wired)
  uint32_t sec = millis() / 1000;
  uint32_t hh = (sec / 3600) % 100;
  uint32_t mm = (sec / 60) % 60;
  uint32_t ss = sec % 60;

  gfx->setTextSize(3);
  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setCursor(8, 28);
  gfx->printf("%02lu:%02lu", (unsigned long)hh, (unsigned long)mm);

  gfx->setTextSize(1);
  gfx->setTextColor(PIP_DIM, PIP_BG);
  gfx->setCursor(98, 44);
  gfx->printf(":%02lu", (unsigned long)ss);

  gfx->setCursor(10, 62);
  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->print("2026-12-27  SUN");

  // Telemetry grid
  uint32_t freeHeapKb = ESP.getFreeHeap() / 1024;
  float chipTemp = 0.0f;
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  chipTemp = temperatureRead();
#endif

  gfx->setCursor(6, 84);
  gfx->printf("BAT %.2fV  HEAP %luK", vbatt, (unsigned long)freeHeapKb);

  gfx->setCursor(6, 94);
  if (chipTemp > 0.0f && chipTemp < 120.0f) {
    gfx->printf("TEMP %.1fC  CPU %dM", chipTemp, getCpuFrequencyMhz());
  } else {
    gfx->printf("CPU %dMHz  FLASH 8M", getCpuFrequencyMhz());
  }

  // Bottom prompt
  gfx->setTextColor(PIP_AMBER, PIP_BG);
  gfx->setCursor(6, 112);
  gfx->print("[JOG] PWR  [13] OFF");
}

static void drawPowerMenu() {
  if (menuNeedsRedraw) {
    gfx->fillScreen(PIP_BG);
    gfx->drawRect(4, 4, 120, 120, PIP_GREEN);
    gfx->fillRect(4, 4, 120, 20, PIP_GREEN);
    gfx->setTextSize(1);
    gfx->setTextColor(PIP_BG, PIP_GREEN);
    gfx->setCursor(16, 10);
    gfx->print("POWER MENU");

    const char *items[3] = {
      "POWER OFF",
      "REBOOT",
      "BACK TO HUD"
    };

    for (int i = 0; i < 3; i++) {
      int y = 36 + i * 24;
      bool selected = (i == menuIndex);
      if (selected) {
        gfx->fillRect(12, y - 4, 104, 18, PIP_GREEN);
        gfx->setTextColor(PIP_BG, PIP_GREEN);
      } else {
        gfx->fillRect(12, y - 4, 104, 18, PIP_BG);
        gfx->setTextColor(PIP_GREEN, PIP_BG);
      }
      gfx->setCursor(20, y + 1);
      gfx->print(items[i]);
    }

    gfx->setTextColor(PIP_DIM, PIP_BG);
    gfx->setCursor(12, 110);
    gfx->print("JOG: SEL  HOLD13:OFF");
    menuNeedsRedraw = false;
  }
}

void setup() {
  Serial.begin(115200);
  delay(350);

  pinMode(POWEROFF_PIN, INPUT);
  pinMode(SIDE_BTN_PIN, INPUT_PULLUP);
  pinMode(JOG_PUSH_PIN, INPUT_PULLUP);
  pinMode(USB_DET_PIN, INPUT);
  analogReadResolution(12);

  setBacklight(false);

  pinMode(TFT_RST_PIN, OUTPUT);
  digitalWrite(TFT_RST_PIN, LOW);
  delay(80);
  digitalWrite(TFT_RST_PIN, HIGH);
  delay(160);

  bool busOk = bus->begin(12000000);
  bool gfxOk = gfx->begin(12000000);
  Serial.printf("DIONOS bus=%d gfx=%d\n", busOk, gfxOk);

  // Reset vertical scroll pointer so stale GRAM never wraps
  bus->sendCommand(0x37);
  bus->sendData(0x00);
  bus->sendData(0x00);

  gfx->invertDisplay(true);
  bootStartMs = millis();
  drawBootScreen(0);
  setBacklight(true);
}

void loop() {
  uint32_t now = millis();

  // Direct hold on side button (IO13) = instant power off
  static uint32_t sideHoldStart = 0;
  if (digitalRead(SIDE_BTN_PIN) == LOW) {
    if (sideHoldStart == 0) sideHoldStart = now;
    if (now - sideHoldStart >= 1500) {
      powerOffWatch();
    }
  } else {
    sideHoldStart = 0;
  }

  // Jog wheel push button (IO35) edge detection
  static bool prevJogPush = HIGH;
  bool curJogPush = digitalRead(JOG_PUSH_PIN);
  bool jogPressed = (prevJogPush == HIGH && curJogPush == LOW);
  prevJogPush = curJogPush;

  if (uiState == STATE_BOOT) {
    uint32_t elapsed = now - bootStartMs;
    if (now - lastDrawMs >= 80) {
      drawBootScreen(elapsed);
      lastDrawMs = now;
    }
    if (elapsed >= 2300) {
      uiState = STATE_WATCHFACE;
      watchNeedsFullClear = true;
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
        watchNeedsFullClear = true;
      }
      delay(180);
      return;
    }

    // Cycle menu items periodically on jog push-hold or optional IO34 tap
    static uint32_t lastCycleMs = 0;
    if (curJogPush == LOW && (now - lastCycleMs >= 650)) {
      menuIndex = (menuIndex + 1) % 3;
      menuNeedsRedraw = true;
      lastCycleMs = now;
    }

    if (menuNeedsRedraw) {
      drawPowerMenu();
    }
  }

  delay(25);
}
