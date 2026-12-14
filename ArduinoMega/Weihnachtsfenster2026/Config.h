#pragma once
#include <Arduino.h>

// Set to 1 to enable diagnostic messages on Serial; 0 removes all serial I/O.
#ifndef CRANE_SERIAL_OUTPUT
#define CRANE_SERIAL_OUTPUT 1
#endif

namespace Config {
// Haubenpositionen und Sicherheitsabstaende vor dem Betrieb an der Anlage pruefen.
constexpr bool CONFIGURATION_CONFIRMED = true;

// Sense-Widerstand und Phasenstrom muessen zum konkreten TMC5160-Modul passen.
constexpr float X_RSENSE_OHM = 0.075f;
constexpr float Z_RSENSE_OHM = 0.075f;
constexpr uint16_t X_CURRENT_MA = 700; // RMS
constexpr uint16_t Z_CURRENT_MA = 700;
constexpr uint16_t MOTOR_FULL_STEPS_PER_REV = 200;
constexpr uint16_t MICROSTEPS = 256;
// Referenzfahrt sucht in negativer Richtung und muss nach links zum X-Taster
// fahren. Faehrt X beim Start nach rechts, sofort ausschalten und umstellen.
constexpr bool X_REVERSE = false;
constexpr bool Z_REVERSE = true;

// Naeherungswerte der Mechanik. Fuer X wird der 20-mm-Antrieb als Riemenscheibe
// angenommen; X_TRAVEL_MM ist der ungefaehre Gesamtweg.
// Bei Z wird 74/20 als Zahnraduebersetzung angenommen. Mehrere Seillagen
// vergroessern den effektiven Trommeldurchmesser und veraendern den Weg pro Umdrehung.
constexpr float CRANE_PI = 3.14159265f;
constexpr float X_DRIVE_DIAMETER_MM = 20.0f;
constexpr float Z_MOTOR_GEAR_DIAMETER_MM = 20.0f;
constexpr float Z_DRUM_GEAR_DIAMETER_MM = 74.0f;
constexpr float Z_CABLE_DRUM_DIAMETER_MM = 65.0f;
constexpr int32_t X_TRAVEL_MM = 1250;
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
constexpr uint8_t JOYSTICK_RIGHT = 30;
constexpr uint8_t JOYSTICK_LEFT = 29;
constexpr uint8_t Z_HOME_SWITCH = 31;
constexpr uint8_t X_HOME_SWITCH = 32;
constexpr uint8_t MAGNET_RELAY = 23;
constexpr uint8_t SNOWGLOBE_RELAY = 22; // Beide Schneekugeln gemeinsam.
constexpr uint8_t STANDBY_LED = 12;
constexpr uint8_t START_BUTTON = 11;
constexpr uint8_t RELAY_ON = HIGH; // Bei active-low-Modulen auf LOW setzen.
constexpr uint8_t BACKGROUND_LED = 9;
// PWM-Helligkeit 0..255 fuer Hintergrund und Hauben.
constexpr uint8_t BACKGROUND_BRIGHTNESS = 255;
constexpr uint32_t BACKGROUND_FADE_MS = 2000;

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
constexpr int32_t HOOD_BOTTOM_Z = stepsForMm(235, Z_STEPS_PER_MM);
// X-Mitten und Ablagepositionen sind Beispiele in Millimetern; auf der Anlage
// messen und anpassen. Pins und Helligkeiten ebenfalls pruefen.
constexpr Hood HOODS[HOOD_COUNT] = {
    {stepsForMm(26, X_STEPS_PER_MM), HOOD_BOTTOM_Z, 2, 7, 200, 200},
    {stepsForMm(416, X_STEPS_PER_MM), HOOD_BOTTOM_Z, 5, 5, 200, 200},
    {stepsForMm(820, X_STEPS_PER_MM), HOOD_BOTTOM_Z, 26, 8, 255, 100},
    {stepsForMm(1217, X_STEPS_PER_MM), HOOD_BOTTOM_Z, 3, 4, 200, 200}};
constexpr uint8_t PARK_HOOD = 0;

// Kalibrierte Achskoordinaten: X=0 am linken Taster; Z=0 am oberen
// Taster und positive Z-Werte nach unten. Werte sind TMC-XACTUAL-Einheiten.
// X_MIN/Z_MIN halten Abstand zu den Referenzpunkten. X/Z_MAX begrenzen den Fahrweg.
constexpr int32_t X_MIN = stepsForMm(10, X_STEPS_PER_MM);               // Sicherheitsabstand links.
constexpr int32_t X_MAX = stepsForMm(X_TRAVEL_MM - 10, X_STEPS_PER_MM); // 10 mm Reserve.
constexpr int32_t Z_MIN = stepsForMm(10, Z_STEPS_PER_MM); // Abstand zum oberen Taster.
constexpr int32_t Z_MAX = stepsForMm(Z_TRAVEL_MM - 10, Z_STEPS_PER_MM); // 10 mm Reserve.
constexpr int32_t Z_LIFT = stepsForMm(30, Z_STEPS_PER_MM);
// Anzeigehoehe der gehobenen Haube; kleinerer Z-Wert bedeutet hoeher.
constexpr int32_t Z_SHOW = stepsForMm(15, Z_STEPS_PER_MM);
constexpr int32_t Z_FREE_LIMIT = stepsForMm(220, Z_STEPS_PER_MM);
constexpr int32_t PLATE_X_TOLERANCE = stepsForMm(10, X_STEPS_PER_MM);
// Beispielwert: Den Kontaktbereich jeder Haube messen und anpassen.
// Greifen nur unterhalb der freien Fahrgrenze und innerhalb der Toleranz vor bottomZ.
constexpr int32_t PICKUP_Z_TOLERANCE = stepsForMm(5, Z_STEPS_PER_MM);
constexpr int32_t RELEASE_LIFT = stepsForMm(24, Z_STEPS_PER_MM);
constexpr int32_t LIGHT_LIFT_THRESHOLD = stepsForMm(5, Z_STEPS_PER_MM);

// Freifahrwege nach einem Tastkontakt begrenzen die Suchfahrt und vermeiden
// wiederholtes Anfahren des Endanschlags.
constexpr int32_t X_HOME_BACKOFF = stepsForMm(10, X_STEPS_PER_MM);
constexpr int32_t Z_HOME_BACKOFF = stepsForMm(10, Z_STEPS_PER_MM);
constexpr int32_t X_HOME_MAX_TRAVEL = stepsForMm(X_TRAVEL_MM + 20, X_STEPS_PER_MM);
constexpr int32_t Z_HOME_MAX_TRAVEL = stepsForMm(Z_TRAVEL_MM + 10, Z_STEPS_PER_MM);

// TMC-Rampenwerte sind Registerwerte, keine Schritte pro Sekunde. Nach
// Tastkontakt faehrt der Kran mindestens 100 ms weiter und benoetigt dann
// zusaetzlich Bremsweg. Schalterposition und Geschwindigkeit darauf auslegen.
constexpr uint32_t X_VMAX = 100000;
constexpr uint32_t Z_VMAX = 50000;
constexpr uint16_t ACCELERATION = 1500;
constexpr uint32_t X_HOME_VMAX = 20000;
constexpr uint32_t X_HOME_SLOW_VMAX = 5000;
constexpr uint32_t Z_HOME_VMAX = 30000;
constexpr uint32_t Z_HOME_SLOW_VMAX = 1000;

// Zeitgrenzen, Tasterentprellung und nicht blockierende Ablaufzeiten in Millisekunden.
constexpr uint32_t HOME_TIMEOUT_MS = 30000;
// Bei 256 Mikroschritten kann die schnelle Z-Suche ueber 33 cm laenger als
// 30 Sekunden dauern; der Suchweg ist weiterhin separat begrenzt.
constexpr uint32_t Z_HOME_FAST_TIMEOUT_MS = 90000;
constexpr uint32_t MOVE_TIMEOUT_MS = 30000;
constexpr uint32_t DEBOUNCE_MS = 25;
constexpr uint32_t HOME_SWITCH_DEBOUNCE_MS = 100;
constexpr uint32_t MAGNET_SETTLE_MS = 300;
constexpr uint32_t MAGNET_RELEASE_MS = 300;
constexpr uint32_t SHOW_TIME_MS = 10000;
// LED-Test beim Einschalten: erst Hintergrund, danach jede Haube einzeln
// nacheinander mit beiden Kanaelen.
constexpr uint32_t LED_TEST_BACKGROUND_MS = 1000;
constexpr uint32_t LED_TEST_HOODS_MS = 2000; // Je Haube.
// Inaktivitaet bezieht sich auf Startknopf und Joystick, nicht auf Motorbewegung.
constexpr uint32_t STANDBY_TIMEOUT_MS = 300000;
constexpr uint32_t STANDBY_LED_ON_MS = 1500;
constexpr uint32_t STANDBY_LED_OFF_MS = 1000;
constexpr uint32_t CONTROL_PERIOD_MS = 10;
constexpr uint32_t HEALTH_PERIOD_MS = 100;
// Niedriger SPI-Takt ist stoerfester; TMCStepper-Standard waeren 2 MHz.
constexpr uint32_t SPI_SPEED_HZ = 500000;
} // namespace Config

static_assert(Config::X_CURRENT_MA > 0 && Config::X_CURRENT_MA <= 707,
              "X: maximal 1 A Spitzenstrom (707 mA RMS)");
static_assert(Config::Z_CURRENT_MA > 0 && Config::Z_CURRENT_MA <= 707,
              "Z: maximal 1 A Spitzenstrom (707 mA RMS)");
static_assert(Config::HOME_SWITCH_DEBOUNCE_MS >= 100, "Endschalter mindestens 100 ms entprellen");
static_assert(Config::HOME_TIMEOUT_MS > Config::HOME_SWITCH_DEBOUNCE_MS,
              "Endschalter-Zeitlimit muss laenger als die Entprellung sein");
static_assert(Config::MICROSTEPS == 256, "Mechanik-Kalibrierung erwartet 256 Mikroschritte");
static_assert(Config::PARK_HOOD < Config::HOOD_COUNT, "Ungueltige Parkhaube");
static_assert(Config::STANDBY_LED_ON_MS > 0 && Config::STANDBY_LED_OFF_MS > 0,
              "Standby-LED-Zeiten muessen positiv sein");
