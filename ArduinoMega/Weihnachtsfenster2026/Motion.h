#pragma once
#include "Config.h"
#include <TMCStepper.h>

// Kapselt einen TMC5160 im internen Rampengenerator-Modus. Der Treiber erzeugt
// die Motorbewegung selbst; der Mega fragt Position, Geschwindigkeit und Status ab.
class Axis {
public:
  TMC5160Stepper driver;

  // Letzte vom Treiber gelesene Werte und aktuelle Fahranforderung.
  int32_t position = 0;
  int32_t velocity = 0;
  int32_t target = 0;
  uint32_t rampStatus = 0;
  uint32_t commandAt = 0;
  bool moving = false;
  bool velocityMode = false;

  Axis(uint8_t cs, float rsense) : driver(cs, rsense) {
  }

  // Bereitet Chopper, Strom und interne Rampe vor. Der Chopper bleibt aus,
  // bis enable(true) den Leistungsteil einschaltet.
  void begin(uint16_t current, bool reverse, float hold) {
    driver.begin();
    driver.RAMPMODE(3);
    driver.toff(0);
    driver.GSTAT(7); // Nur beim Start: Power-on-Reset und alte Fehler quittieren.
    driver.GCONF(0);
    driver.shaft(reverse);
    driver.en_pwm_mode(false); // SpreadCycle fuer StallGuard.
    driver.microsteps(Config::MICROSTEPS);
    driver.rms_current(current, hold);
    driver.blank_time(24);
    driver.hysteresis_start(4);
    driver.hysteresis_end(2);
    driver.semin(0); // Kein CoolStep waehrend Referenzfahrt.
    driver.SW_MODE(0);
    driver.VSTART(0);
    driver.VSTOP(10);
    driver.v1(0);
    driver.a1(Config::ACCELERATION);
    driver.AMAX(Config::ACCELERATION);
    driver.DMAX(Config::ACCELERATION);
    driver.d1(Config::ACCELERATION);
    driver.TZEROWAIT(0);
    driver.VMAX(0);
    driver.XTARGET(driver.XACTUAL());
    target = driver.XACTUAL();
    sample();
  }

  // TMC toff=0 deaktiviert die Motorphasen; ein positiver Wert aktiviert sie.
  void enable(bool enabled) {
    driver.toff(enabled ? 4 : 0);
  }

  // Liest Positionswerte und konsumiert RAMP_STAT genau einmal, weil das
  // Stall-Ereignisbit beim Lesen geloescht wird.
  void sample() {
    position = driver.XACTUAL();
    velocity = driver.VACTUAL();
    // RAMP_STAT ist read-to-clear: genau einmal lesen und Stall-Ereignis speichern.
    rampStatus = driver.RAMP_STAT();
  }

  // Eine Achse gilt erst als angekommen, wenn Position und Geschwindigkeit
  // zum Ziel passen und keine Konstantfahrt aktiv ist.
  bool arrived() const {
    return !velocityMode && position == target && velocity == 0;
  }

  // Positionierfahrt mit der autonomen Beschleunigungsrampe des TMC5160.
  void moveTo(int32_t destination, uint32_t speed, uint32_t now) {
    target = destination;
    commandAt = now;
    velocityMode = false;
    moving = true;
    driver.VMAX(speed);
    driver.XTARGET(target);
    driver.RAMPMODE(0);
  }

  // Bremst eine laufende Positionierfahrt mit der normalen Rampe ab. Das neue
  // Ziel liegt hinter dem Bremsweg v^2 / (256 * AMAX) plus einem Regelzyklus
  // Reserve und bleibt innerhalb [lowest, highest].
  void decelerate(int32_t lowest, int32_t highest, uint32_t now) {
    const int32_t speed = abs(velocity);
    const int32_t brake = static_cast<int32_t>(static_cast<int64_t>(speed) * speed /
                                               (256L * Config::ACCELERATION)) +
                          speed / 64 + 1;
    int32_t stop = position;
    if (velocity > 0) {
      stop += brake;
    } else if (velocity < 0) {
      stop -= brake;
    }
    target = constrain(stop, lowest, highest);
    commandAt = now;
    driver.XTARGET(target);
  }

  // Konstantfahrt in negativer Richtung, nur fuer die begrenzte Referenzsuche.
  void seekNegative(uint32_t speed, uint32_t now) {
    commandAt = now;
    velocityMode = true;
    moving = true;
    driver.VMAX(speed);
    driver.RAMPMODE(2);
  }

  // Stoppt die Rampe und haelt die aktuelle Position. Den Motorstrom nicht
  // abschalten, solange die vertikale Last noch haengt.
  void freeze() {
    driver.RAMPMODE(3); // Sofort halten; Strom nicht abschalten, Z koennte absinken.
    driver.VMAX(0);
    moving = false;
    velocityMode = false;
    target = position;
    driver.XTARGET(target);
  }

  // Setzt die Treiberkoordinate nach erkanntem Referenzpunkt auf null.
  void zero() {
    freeze();
    driver.XACTUAL(0);
    driver.XTARGET(0);
    position = 0;
    target = 0;
  }
};

// Entprellt einen gegen GND geschalteten Taster und unterscheidet Flanke,
// stabilen Zustand und ein waehrend der Entprellung gehaltenes Signal.
class Button {
public:
  explicit Button(uint8_t pin) : pin_(pin) {
  }
  void begin(uint32_t now) {
    pinMode(pin_, INPUT_PULLUP);
    raw_ = digitalRead(pin_) == LOW;
    down_ = raw_;
    changedAt_ = now;
  }
  // Muss regelmaessig aus loop() aufgerufen werden; blockiert nicht.
  void update(uint32_t now) {
    pressed_ = false;
    const bool value = digitalRead(pin_) == LOW;
    if (value != raw_) {
      raw_ = value;
      changedAt_ = now;
    }
    if (raw_ != down_ && now - changedAt_ >= Config::DEBOUNCE_MS) {
      down_ = raw_;
      pressed_ = down_;
    }
  }
  bool down() const {
    return down_;
  }
  bool held() const {
    return down_ && raw_;
  }
  bool pressed() const {
    return pressed_;
  }

private:
  uint8_t pin_;
  bool raw_ = false;
  bool down_ = false;
  bool pressed_ = false;
  uint32_t changedAt_ = 0;
};

enum class State : uint8_t {
  LOCKED,              // Konfiguration nicht bestaetigt: keine Bewegung.
  HOME_Z_RELEASE,      // Einen beim Einschalten gedrueckten Z-Taster freifahren.
  HOME_Z_FAST,         // Obere Z-Referenz schnell suchen.
  HOME_Z_FAST_CONTACT, // Kontakt entprellen und Z auf null setzen.
  HOME_Z_BACKOFF,      // Z-Taster freifahren.
  HOME_Z_SLOW,         // Referenzpunkt langsam und wiederholbar anfahren.
  HOME_Z_SLOW_CONTACT, // Zweiten Kontakt entprellen und als Nullpunkt speichern.
  HOME_Z_CLEAR,        // Z anheben, bevor die X-Referenzfahrt beginnt.
  HOME_X_SEEK,         // Linken X-Anschlag mit StallGuard suchen.
  HOME_X_BACKOFF,      // X-Anschlag freifahren.
  PARK_RAISE,          // Erst anheben, damit die seitliche Fahrt frei ist.
  PARK_ALIGN,          // X ueber der konfigurierten Parkhaube ausrichten.
  PARK_LOWER,          // Z bis zur kalibrierten, mechanisch entlasteten Position.
  PARK_SETTLE,         // Magnet sicher loesen, dann Motorstrom abschalten.
  STANDBY,             // Motoren aus, Schneekugeln an; Starttaster weckt den Kran.
  WAKE_RAISE,          // Motoren aktivieren und Haken vor Joystickfreigabe anheben.
  MANUAL,              // Kontinuierliche Joystickfahrt und Standby-Ueberwachung.
  PICK_ALIGN,          // X exakt auf die erkannte Eisenplatte ausrichten.
  PICK_LOWER,          // Nur ueber der Platte automatisch ganz absenken.
  MAGNET_SETTLE,       // Magnet anziehen lassen, bevor gehoben wird.
  LIFT,                // Haube heben und deren beide PWM-Lichter einschalten.
  SHOW,                // Haube oben fuer die konfigurierte Zeit zeigen.
  LOWER,               // Haube auf dieselbe Eisenplatte zuruecksetzen.
  RELEASE,             // Magnet loesen und auf den Abwurf warten.
  CLEAR,               // Haken von der Platte abheben.
  FAULT                // Bewegung einfrieren und Last/Motorstrom beibehalten.
};
