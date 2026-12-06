#pragma once
#include <Arduino.h>

namespace Config {
// Erst nach mechanischer Inbetriebnahme auf true setzen. Alle Wege sind Beispiele!
constexpr bool CONFIGURATION_CONFIRMED = false;
constexpr float X_RSENSE_OHM = 0.075f;
constexpr float Z_RSENSE_OHM = 0.075f;
constexpr uint16_t X_CURRENT_MA = 600; // RMS; 600 mA RMS entspricht ca. 849 mA Spitze.
constexpr uint16_t Z_CURRENT_MA = 600;
constexpr uint16_t MICROSTEPS = 16;
constexpr bool X_REVERSE = false;
constexpr bool Z_REVERSE = false;

constexpr uint8_t X_CS = 49;
constexpr uint8_t Z_CS = 48;
constexpr uint8_t JOYSTICK_UP = 27;
constexpr uint8_t JOYSTICK_DOWN = 28;
constexpr uint8_t JOYSTICK_RIGHT = 29;
constexpr uint8_t JOYSTICK_LEFT = 30;
constexpr uint8_t Z_HOME_SWITCH = 31;
constexpr uint8_t MAGNET_RELAY = 23;
constexpr uint8_t SNOWGLOBE_RELAY = 22; // Beide Schneekugeln gemeinsam.
constexpr uint8_t STANDBY_LED = 12;
constexpr uint8_t START_BUTTON = 11;
constexpr uint8_t RELAY_ON = HIGH; // Bei active-low-Modulen auf LOW setzen.

struct Hood {
  int32_t x;
  int32_t bottomZ;
  uint8_t lightA;
  uint8_t lightB;
  uint8_t brightnessA;
  uint8_t brightnessB;
};
constexpr uint8_t HOOD_COUNT = 4;
constexpr Hood HOODS[HOOD_COUNT] = {
  {2000, 10000, 2, 3, 200, 200},
  {6000, 10000, 4, 5, 200, 200},
  {10000, 10000, 6, 7, 200, 200},
  {14000, 10000, 8, 9, 200, 200}
};
constexpr uint8_t PARK_HOOD = 0;

// X=0 am linken StallGuard-Anschlag, Z=0 am oberen Taster, Z positiv nach unten.
// Positionswerte sind TMC-XACTUAL-Einheiten bei obiger Microstep-Einstellung.
constexpr int32_t X_MIN = 300; // Abstand zum Referenzanschlag.
constexpr int32_t X_MAX = 16000;
constexpr int32_t Z_MIN = 300; // Abstand zum oberen Taster im Normalbetrieb.
constexpr int32_t Z_MAX = 10500;
constexpr int32_t Z_LIFT = 1000;
constexpr int32_t Z_FREE_LIMIT = 7000; // X darf nur bei Z <= diesem Wert fahren.
constexpr int32_t PLATE_X_TOLERANCE = 150;
constexpr int32_t RELEASE_LIFT = 1000;
constexpr int32_t LIGHT_LIFT_THRESHOLD = 100;
constexpr int32_t JOG_STEPS = 100; // Ein Tastendruck faehrt hoechstens dieses Reststueck.
constexpr int32_t X_HOME_BACKOFF = 500;
constexpr int32_t Z_HOME_BACKOFF = 500;
constexpr int32_t X_HOME_MAX_TRAVEL = 18000;
constexpr int32_t Z_HOME_MAX_TRAVEL = 12000;

// Rohe TMC-Rampenregister, NICHT Schritte/s! Auf reale Mechanik abstimmen.
constexpr uint32_t X_VMAX = 12000;
constexpr uint32_t Z_VMAX = 8000;
constexpr uint16_t ACCELERATION = 200;
constexpr uint32_t X_HOME_VMAX = 6000;
constexpr uint32_t Z_HOME_VMAX = 4000;
constexpr uint32_t Z_HOME_SLOW_VMAX = 1000;
constexpr int8_t X_STALL_THRESHOLD = 0; // -64..63; nur experimentell bestimmbar.
constexpr uint32_t X_STALL_TCOOLTHRS = 0xFFFFF;
constexpr uint32_t X_STALL_ARM_MS = 300;
constexpr uint32_t HOME_TIMEOUT_MS = 30000;
constexpr uint32_t MOVE_TIMEOUT_MS = 30000;
constexpr uint32_t DEBOUNCE_MS = 25;
constexpr uint32_t MAGNET_SETTLE_MS = 300;
constexpr uint32_t MAGNET_RELEASE_MS = 300;
constexpr uint32_t SHOW_TIME_MS = 5000;
constexpr uint32_t STANDBY_TIMEOUT_MS = 180000;
constexpr uint32_t CONTROL_PERIOD_MS = 10;
constexpr uint32_t HEALTH_PERIOD_MS = 100;
}

static_assert(Config::X_CURRENT_MA > 0 && Config::X_CURRENT_MA <= 707,
              "X: maximal 1 A Spitzenstrom (707 mA RMS)");
static_assert(Config::Z_CURRENT_MA > 0 && Config::Z_CURRENT_MA <= 707,
              "Z: maximal 1 A Spitzenstrom (707 mA RMS)");
static_assert(Config::PARK_HOOD < Config::HOOD_COUNT, "Ungueltige Parkhaube");
