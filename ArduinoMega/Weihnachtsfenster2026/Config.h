#pragma once
#include <Arduino.h>

// Set to 1 to enable diagnostic messages on Serial; 0 removes all serial I/O.
#ifndef CRANE_SERIAL_OUTPUT
#define CRANE_SERIAL_OUTPUT 0
#endif

namespace Config {
// Alle Werte fuer Mechanik und Treiber sind Beispiele. Bewegung erst nach dem
// vollstaendigen Einmessen der Anlage mit CONFIGURATION_CONFIRMED freigeben.
constexpr bool CONFIGURATION_CONFIRMED = false;

// Sense-Widerstand und Phasenstrom muessen zum konkreten TMC5160-Modul passen.
constexpr float X_RSENSE_OHM = 0.075f;
constexpr float Z_RSENSE_OHM = 0.075f;
constexpr uint16_t X_CURRENT_MA = 600; // RMS; 600 mA RMS entspricht ca. 849 mA Spitze.
constexpr uint16_t Z_CURRENT_MA = 600;
constexpr uint16_t MOTOR_FULL_STEPS_PER_REV = 200;
constexpr uint16_t MICROSTEPS = 256;
constexpr bool X_REVERSE = true; // X=0 links: Referenzfahrt (negativ) faehrt nach links.
constexpr bool Z_REVERSE = false;

// Naeherungswerte der Mechanik. Fuer X wird der 20-mm-Antrieb als Riemenscheibe
// angenommen; X_TRAVEL_MM ist der ungefaehre Gesamtweg.
// Bei Z wird 74/20 als Zahnraduebersetzung angenommen. Mehrere Seillagen
// vergroessern den effektiven Trommeldurchmesser und veraendern den Weg pro Umdrehung.
constexpr float CRANE_PI = 3.14159265f;
constexpr float X_DRIVE_DIAMETER_MM = 20.0f;
constexpr float Z_MOTOR_GEAR_DIAMETER_MM = 20.0f;
constexpr float Z_DRUM_GEAR_DIAMETER_MM = 74.0f;
constexpr float Z_CABLE_DRUM_DIAMETER_MM = 65.0f;
constexpr int32_t X_TRAVEL_MM = 1300;
constexpr int32_t Z_TRAVEL_MM = 330;
// Fuer die angegebenen Durchmesser ergeben sich etwa 815 X- bzw. 928 Z-Schritte/mm.
constexpr float X_STEPS_PER_MM =
    MOTOR_FULL_STEPS_PER_REV * MICROSTEPS / (CRANE_PI * X_DRIVE_DIAMETER_MM);
constexpr float Z_STEPS_PER_MM = MOTOR_FULL_STEPS_PER_REV * MICROSTEPS * Z_DRUM_GEAR_DIAMETER_MM /
                                 (CRANE_PI * Z_CABLE_DRUM_DIAMETER_MM * Z_MOTOR_GEAR_DIAMETER_MM);

// Rundet positive Millimeterwerte auf die naechste TMC-XACTUAL-Einheit.
constexpr int32_t stepsForMm(float distanceMm, float stepsPerMm) {
  return static_cast<int32_t>(distanceMm * stepsPerMm + 0.5f);
}

// Pinbelegung am Mega 2560. SPI verwendet Hardware-SCK/MOSI/MISO an Pin 52/51/50.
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

// Jede Haube hat eine X-Mitte, eine sichere Z-Ablageposition und zwei PWM-Ausgaenge.
// bottomZ muss mechanisch entlasten; es gibt keinen Sensor, der die Ablage bestaetigt.
struct Hood {
  int32_t x;
  int32_t bottomZ;
  uint8_t lightA;
  uint8_t lightB;
  uint8_t brightnessA;
  uint8_t brightnessB;
};
constexpr uint8_t HOOD_COUNT = 4;
// X-Mitten und Ablagepositionen sind Beispiele in Millimetern; auf der Anlage
// messen und anpassen. Pins und Helligkeiten ebenfalls pruefen.
constexpr Hood HOODS[HOOD_COUNT] = {
    {stepsForMm(160, X_STEPS_PER_MM), stepsForMm(310, Z_STEPS_PER_MM), 2, 3, 255, 255},
    {stepsForMm(485, X_STEPS_PER_MM), stepsForMm(310, Z_STEPS_PER_MM), 4, 5, 255, 255},
    {stepsForMm(815, X_STEPS_PER_MM), stepsForMm(310, Z_STEPS_PER_MM), 6, 7, 255, 255},
    {stepsForMm(1140, X_STEPS_PER_MM), stepsForMm(310, Z_STEPS_PER_MM), 8, 9, 255, 255}};
constexpr uint8_t PARK_HOOD = 0;

// Kalibrierte Achskoordinaten: X=0 am linken StallGuard-Anschlag; Z=0 am oberen
// Taster und positive Z-Werte nach unten. Werte sind TMC-XACTUAL-Einheiten.
// X_MIN/Z_MIN halten Abstand zu den Referenzpunkten. X/Z_MAX begrenzen den Fahrweg.
constexpr int32_t X_MIN = stepsForMm(10, X_STEPS_PER_MM);               // Sicherheitsabstand links.
constexpr int32_t X_MAX = stepsForMm(X_TRAVEL_MM - 10, X_STEPS_PER_MM); // 10 mm Reserve.
constexpr int32_t Z_MIN = stepsForMm(10, Z_STEPS_PER_MM); // Abstand zum oberen Taster.
constexpr int32_t Z_MAX = stepsForMm(Z_TRAVEL_MM - 10, Z_STEPS_PER_MM); // 10 mm Reserve.
constexpr int32_t Z_LIFT = stepsForMm(30, Z_STEPS_PER_MM);
constexpr int32_t Z_FREE_LIMIT = stepsForMm(220, Z_STEPS_PER_MM);
constexpr int32_t PLATE_X_TOLERANCE = stepsForMm(10, X_STEPS_PER_MM);
constexpr int32_t RELEASE_LIFT = stepsForMm(30, Z_STEPS_PER_MM);
constexpr int32_t LIGHT_LIFT_THRESHOLD = stepsForMm(5, Z_STEPS_PER_MM);

// Freifahrwege nach einem Tastkontakt begrenzen die Suchfahrt und vermeiden
// wiederholtes Anfahren des Endanschlags.
constexpr int32_t X_HOME_BACKOFF = stepsForMm(10, X_STEPS_PER_MM);
constexpr int32_t Z_HOME_BACKOFF = stepsForMm(10, Z_STEPS_PER_MM);
constexpr int32_t X_HOME_MAX_TRAVEL = stepsForMm(X_TRAVEL_MM + 20, X_STEPS_PER_MM);
constexpr int32_t Z_HOME_MAX_TRAVEL = stepsForMm(Z_TRAVEL_MM + 10, Z_STEPS_PER_MM);

// TMC-Rampenwerte sind Registerwerte, keine Schritte pro Sekunde.
// Langsame Referenzfahrten und StallGuard brauchen mechanische Versuche.
constexpr uint32_t X_VMAX = 12000;
constexpr uint32_t Z_VMAX = 8000;
constexpr uint16_t ACCELERATION = 200;
constexpr uint32_t X_HOME_VMAX = 6000;
constexpr uint32_t Z_HOME_VMAX = 4000;
constexpr uint32_t Z_HOME_SLOW_VMAX = 1000;
constexpr int8_t X_STALL_THRESHOLD = 0; // -64..63; nur experimentell bestimmbar.
constexpr uint32_t X_STALL_TCOOLTHRS = 0xFFFFF;
constexpr uint32_t X_STALL_ARM_MS = 300;

// Zeitgrenzen, Tasterentprellung und nicht blockierende Ablaufzeiten in Millisekunden.
constexpr uint32_t HOME_TIMEOUT_MS = 300000; // X-Suche ueber den ganzen Weg dauert ca. 4 min.
constexpr uint32_t MOVE_TIMEOUT_MS = 180000; // Voller X-Weg dauert bei X_VMAX ca. 2 min.
constexpr uint32_t DEBOUNCE_MS = 25;
constexpr uint32_t MAGNET_SETTLE_MS = 300;
constexpr uint32_t MAGNET_RELEASE_MS = 300;
constexpr uint32_t SHOW_TIME_MS = 5000;
constexpr uint32_t LAMP_TEST_MS = 2000; // Je Haube beim Start, nacheinander.
constexpr uint32_t STANDBY_TIMEOUT_MS = 180000;
constexpr uint32_t CONTROL_PERIOD_MS = 10;
constexpr uint32_t HEALTH_PERIOD_MS = 100;
} // namespace Config

static_assert(Config::X_CURRENT_MA > 0 && Config::X_CURRENT_MA <= 707,
              "X: maximal 1 A Spitzenstrom (707 mA RMS)");
static_assert(Config::Z_CURRENT_MA > 0 && Config::Z_CURRENT_MA <= 707,
              "Z: maximal 1 A Spitzenstrom (707 mA RMS)");
static_assert(Config::MICROSTEPS == 256, "Mechanik-Kalibrierung erwartet 256 Mikroschritte");
static_assert(Config::PARK_HOOD < Config::HOOD_COUNT, "Ungueltige Parkhaube");
