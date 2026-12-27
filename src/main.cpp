#include <Arduino.h>
#include <Arduino_GFX_Library.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_system.h>
#include <sys/time.h>
#include <time.h>
#include <cmath>
#include <cstdlib>
#include <vector>

// Confirmed Orion Watch display, battery, RTC & radio pins (schematic v1.0)
static constexpr int TFT_BL_PIN   = 36; // Active-low backlight
static constexpr int TFT_RST_PIN  = 17;
static constexpr int TFT_DC_PIN   = 18;
static constexpr int TFT_MOSI     = 19;
static constexpr int TFT_SCK      = 20;
static constexpr int BAT_ADC_PIN  = 12;
static constexpr int I2C_SDA_PIN  = 8;
static constexpr int I2C_SCL_PIN  = 9;
static constexpr uint8_t PCF8563_ADDR = 0x51;

// Confirmed Orion Watch button, power & haptic pins (schematic v1.0)
static constexpr int BTN_BACK_PIN   = 14; // SW4: Back / Power (active-HIGH)
static constexpr int BTN_PWR_OFF    = 21; // POWEROFF latch
static constexpr int VIBRO_PIN      = 37; // Vibration motor drive
static constexpr int LEVER_RIGHT    = 38; // Jog wheel direction 1 (active-HIGH)
static constexpr int LEVER_PUSH     = 39; // Jog wheel click (active-HIGH)
static constexpr int LEVER_LEFT     = 40; // Jog wheel direction 2 (active-HIGH)

// Nordic UART Service UUIDs
#define SERVICE_UUID           "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID_RX "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
#define CHARACTERISTIC_UUID_TX "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

static const char *const DEVICE_NAME = "CircuitMess Orion Watch";

// Pip-Boy 3000 RGB565 palette
static constexpr uint16_t PB_BG      = 0x0000;
static constexpr uint16_t PB_BRIGHT  = 0x07E0;
static constexpr uint16_t PB_MID     = 0x0540;
static constexpr uint16_t PB_DIM     = 0x0200;
static constexpr uint16_t PB_AMBER   = 0xFD20;
static constexpr uint16_t PB_WARN    = 0xF800;

Arduino_DataBus *bus = new Arduino_ESP32SPI(
  TFT_DC_PIN, GFX_NOT_DEFINED, TFT_SCK, TFT_MOSI, GFX_NOT_DEFINED
);
Arduino_GFX *gfx = new Arduino_ST7735(
  bus, TFT_RST_PIN, 1, true, 128, 128, 0, 32, 0, 32
);

Preferences prefs;

enum UiMode {
  MODE_WATCH = 0,
  MODE_MENU,
  MODE_TIME,
  MODE_SYS,
  MODE_RF_MENU,
  MODE_RF_RUN,
  MODE_ALERTS,
  MODE_OPTIONS
};

static UiMode uiMode = MODE_WATCH;
static int menuCursor = 0;
static int rfCursor   = 0;
static int optCursor  = 0;

static const char *const MENU_ITEMS[] = {
  "STAT FACE",
  "TIME SYNC",
  "SYS INFO",
