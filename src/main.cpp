#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <Wire.h>

// Display & hardware pins (Orion Watch working baseline)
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
static constexpr int JOG_LEFT_PIN   = 34;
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

Arduino_GFX *gfx = new Arduino_ST7735(
  bus,
  TFT_RST_PIN,
  1,     // Upright baseline
  true,  // IPS
  128,
  128,
  0, 32, 0, 32
);

enum UiState {
  STATE_BOOT,
  STATE_WATCHFACE,
  STATE_MENU
};

static UiState uiState = STATE_BOOT;
static uint32_t bootStartMs = 0;
static uint32_t lastDrawMs = 0;
static int menuIndex = 0;
static bool menuNeedsRedraw = true;
static bool watchNeedsFullClear = true;
static esp_reset_reason_t lastResetReason;

// Seeded from firmware compile time until RTC/BLE sync is wired
static int baseHH = 0, baseMM = 0, baseSS = 0;

#if defined(CONFIG_IDF_TARGET_ESP32S3)
extern "C" float temperatureRead();
#endif

static void parseCompileTime() {
  // __TIME__ format: "HH:MM:SS"
  const char *t = __TIME__;
  baseHH = (t[0] - '0') * 10 + (t[1] - '0');
  baseMM = (t[3] - '0') * 10 + (t[4] - '0');
  baseSS = (t[6] - '0') * 10 + (t[7] - '0');
}

static void setBacklight(bool on) {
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
  uint32_t raw = analogReadMilliVolts(BAT_ADC_PIN);
  return (raw / 1000.0f) * 2.0f;
}

static int batteryPercent(float volts) {
  int pct = (int)((volts - 3.30f) / (4.20f - 3.30f) * 100.0f);
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}

static const char *resetReasonShort(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "PWR";
    case ESP_RST_SW:       return "SW";
    case ESP_RST_PANIC:    return "PNC";
    case ESP_RST_BROWNOUT: return "BRN";
    case ESP_RST_DEEPSLEEP:return "SLP";
    default:               return "OTH";
  }
}

static void drawBootScreen(uint32_t elapsedMs, bool firstFrame) {
  const int progress = min(100, (int)((elapsedMs * 100) / 1800));

  if (firstFrame) {
    gfx->fillScreen(PIP_BG);
    gfx->drawRect(2, 2, 124, 124, PIP_GREEN);
    gfx->drawRect(5, 5, 118, 118, PIP_DIM);
  }

  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setTextSize(2);
  gfx->setCursor(16, 16);
  gfx->print("DIONOS");

  gfx->setTextSize(1);
  gfx->setTextColor(PIP_DIM, PIP_BG);
  gfx->setCursor(14, 38);
  gfx->printf("PIP-OS  RST:%s", resetReasonShort(lastResetReason));

  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->fillRect(12, 56, 104, 12, PIP_BG);
  gfx->setCursor(12, 58);
  gfx->print(progress < 35 ? "INIT SPI BUS..." :
             progress < 70 ? "CHECK POWER..." :
                             "HUD READY");

  gfx->drawRect(12, 80, 104, 14, PIP_GREEN);
  int fillW = (100 * progress) / 100;
  gfx->fillRect(14, 82, 100, 10, PIP_BG);
  if (fillW > 0) {
    gfx->fillRect(14, 82, fillW, 10, PIP_GREEN);
  }

  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setCursor(44, 102);
  gfx->printf("%3d%%", progress);
}

static void drawWatchFace() {
  if (watchNeedsFullClear) {
    gfx->fillScreen(PIP_BG);
    gfx->drawRect(1, 1, 126, 126, PIP_GREEN);
    gfx->drawFastHLine(1, 18, 126, PIP_GREEN);
    gfx->drawFastHLine(1, 78, 126, PIP_DIM);
    gfx->drawFastHLine(1, 106, 126, PIP_DIM);
    watchNeedsFullClear = false;
  }

  float vbatt = readBatteryVolts();
  int bpct = batteryPercent(vbatt);

  // Header
  gfx->setTextSize(1);
  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setCursor(6, 6);
  gfx->printf("DIONOS %s", resetReasonShort(lastResetReason));

  gfx->setTextColor(PIP_AMBER, PIP_BG);
  gfx->setCursor(88, 6);
  gfx->printf("%3d%%", bpct);

  // Clock seeded from compile time + uptime
  uint32_t totalSec = (uint32_t)baseHH * 3600 + (uint32_t)baseMM * 60 + baseSS + (millis() / 1000);
  uint32_t hh = (totalSec / 3600) % 24;
  uint32_t mm = (totalSec / 60) % 60;
  uint32_t ss = totalSec % 60;

  gfx->fillRect(6, 24, 116, 32, PIP_BG);
  gfx->setTextSize(3);
  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setCursor(8, 28);
  gfx->printf("%02lu:%02lu", (unsigned long)hh, (unsigned long)mm);

  gfx->setTextSize(1);
  gfx->setTextColor(PIP_DIM, PIP_BG);
  gfx->setCursor(100, 44);
  gfx->printf(":%02lu", (unsigned long)ss);

  // Date
  gfx->fillRect(6, 60, 116, 14, PIP_BG);
  gfx->setTextColor(PIP_GREEN, PIP_BG);
  gfx->setCursor(8, 63);
  gfx->print(__DATE__);

  // Live pin diagnostics + battery
  int j34 = digitalRead(JOG_LEFT_PIN);
  int j35 = digitalRead(JOG_PUSH_PIN);
  int b13 = digitalRead(SIDE_BTN_PIN);

  gfx->fillRect(5, 82, 118, 21, PIP_BG);
  gfx->setCursor(6, 84);
  gfx->printf("%.2fV  H:%luK", vbatt, (unsigned long)(ESP.getFreeHeap() / 1024));

  gfx->setCursor(6, 95);
  gfx->printf("34:%d 35:%d 13:%d", j34, j35, b13);

  // Footer
  gfx->fillRect(5, 110, 118, 14, PIP_BG);
  gfx->setTextColor(PIP_AMBER, PIP_BG);
  gfx->setCursor(6, 113);
  gfx->print("JOG:PWR  13:OFF");
}

static void drawPowerMenu() {
  if (!menuNeedsRedraw) return;

  gfx->fillScreen(PIP_BG);
  gfx->drawRect(3, 3, 122, 122, PIP_GREEN);
  gfx->fillRect(3, 3, 122, 20, PIP_GREEN);

  gfx->setTextSize(1);
  gfx->setTextColor(PIP_BG, PIP_GREEN);
  gfx->setCursor(24, 9);
  gfx->print("POWER MENU");

  const char *items[3] = {
    "POWER OFF",
    "REBOOT",
    "BACK TO HUD"
  };

  for (int i = 0; i < 3; i++) {
    int y = 34 + i * 24;
    bool sel = (i == menuIndex);
    gfx->fillRect(10, y - 3, 108, 18, sel ? PIP_GREEN : PIP_BG);
    gfx->setTextColor(sel ? PIP_BG : PIP_GREEN, sel ? PIP_GREEN : PIP_BG);
    gfx->setCursor(18, y + 2);
    gfx->print(items[i]);
  }

  gfx->setTextColor(PIP_DIM, PIP_BG);
  gfx->setCursor(10, 111);
  gfx->print("JOG:CYC/OK 13:OFF");
  menuNeedsRedraw = false;
}

void setup() {
  // Lower CPU clock slightly to reduce peak battery current draw
  setCpuFrequencyMhz(160);
  lastResetReason = esp_reset_reason();
  parseCompileTime();

  Serial.begin(115200);
  delay(350);
  Serial.printf("DIONOS boot rst=%s\n", resetReasonShort(lastResetReason));

  pinMode(POWEROFF_PIN, INPUT);
  pinMode(SIDE_BTN_PIN, INPUT_PULLUP);
  pinMode(JOG_LEFT_PIN, INPUT_PULLUP);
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
  bool gfxOk = gfx->begin(12000000);
  Serial.printf("DIONOS bus=%d gfx=%d\n", busOk, gfxOk);

  gfx->invertDisplay(true);
  gfx->fillScreen(PIP_BG);

  bootStartMs = millis();
  drawBootScreen(0, true);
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
    if (now - lastDrawMs >= 80) {
      drawBootScreen(elapsed, false);
      lastDrawMs = now;
    }
    if (elapsed >= 1900) {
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
    if (now - lastDrawMs >= 400) {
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
