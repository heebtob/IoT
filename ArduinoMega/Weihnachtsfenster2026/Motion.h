#pragma once
#include "Config.h"
#include <TMCStepper.h>

// Kapselt einen TMC5160 im internen Rampengenerator-Modus. Der Treiber erzeugt
// die Motorbewegung selbst; der Mega fragt Position, Geschwindigkeit und Status
// ab.
class Axis {
public:
  TMC5160Stepper driver;

  // Letzte vom Treiber gelesene Werte und aktuelle Fahranforderung.
  int32_t position = 0;
  int32_t velocity = 0;
  int32_t target = 0;
  uint32_t commandAt = 0;
  bool moving = false;
  bool velocityMode = false;
  bool readError = false;

  Axis(uint8_t cs, float rsense) : driver(cs, rsense) {}

  // Bereitet Chopper, Strom und interne Rampe vor. Der Chopper bleibt aus,
  // bis enable(true) den Leistungsteil einschaltet.
  void begin(uint16_t current, bool reverse, float hold) {
    driver.begin();
    driver.VMAX(0);
    driver.RAMPMODE(1);
    driver.toff(0);
    driver.GSTAT(
        7); // Nur beim Start: Power-on-Reset und alte Fehler quittieren.
    driver.GCONF(0);
    driver.shaft(reverse);
    driver.en_pwm_mode(false); // SpreadCycle fuer die Motoransteuerung.
    driver.microsteps(Config::MICROSTEPS);
    driver.rms_current(current, hold);
    driver.blank_time(24);
    driver.hysteresis_start(4);
    driver.hysteresis_end(2);
    driver.semin(0); // CoolStep deaktivieren.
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

  static void orderPair(int32_t &smaller, int32_t &larger) {
    if (smaller > larger) {
      const int32_t value = smaller;
      smaller = larger;
      larger = value;
    }
  }

  // TMC toff=0 deaktiviert die Motorphasen; ein positiver Wert aktiviert sie.
  void enable(bool enabled) { driver.toff(enabled ? 4 : 0); }

  // Liest Position und Geschwindigkeit vom Treiber. Ein einzelnes gekipptes
  // Bit auf der SPI-Leitung darf keinen Positionssprung vortaeuschen: Von drei
  // Lesungen wird der Median verwendet, der einen einzelnen Ausreisser
  // unabhaengig von dessen Groesse verwirft. Liegt auch der Median nicht nahe
  // bei einer zweiten Lesung, wird readError gesetzt.
  void sample() {
    int32_t low = driver.XACTUAL();
    int32_t mid = driver.XACTUAL();
    int32_t high = driver.XACTUAL();
    orderPair(low, mid);
    orderPair(mid, high);
    orderPair(low, mid);
    readError = min(mid - low, high - mid) > Config::MICROSTEPS;
    if (!readError) {
      position = mid;
    }
    velocity = driver.VACTUAL();
    // Abgeschlossene Fahrten nicht weiter auf Zeit ueberwachen.
    if (moving && arrived()) {
      moving = false;
    }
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
  // Reserve, aber nie hinter dem bisherigen (bereits geprueften) Ziel.
  void decelerate(uint32_t now) {
    const int32_t speed = abs(velocity);
    const int32_t brake =
        static_cast<int32_t>(static_cast<int64_t>(speed) * speed /
                             (256L * Config::ACCELERATION)) +
        speed / 64 + 1;
    int32_t stop = position;
    if (velocity > 0) {
      stop += brake;
    } else if (velocity < 0) {
      stop -= brake;
    }
    target = constrain(stop, min(position, target), max(position, target));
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

  // Bremst mit der eingestellten Rampe bis zum Stillstand. Modus 3 wuerde
  // dagegen die aktuelle Geschwindigkeit beibehalten. Motorstrom beibehalten.
  void freeze() {
    driver.VMAX(0);
    driver.RAMPMODE(velocity < 0 ? 2 : 1);
    moving = false;
    velocityMode = false;
    target = position;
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
  explicit Button(uint8_t pin, uint32_t debounceMs = Config::DEBOUNCE_MS)
      : pin_(pin), debounceMs_(debounceMs) {}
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
    if (raw_ != down_ && now - changedAt_ >= debounceMs_) {
      down_ = raw_;
      pressed_ = down_;
    }
  }
  // Auch nach dem Einschalten muss der Eingang erst unveraendert bleiben.
  bool stable(uint32_t now) const {
    return raw_ == down_ && now - changedAt_ >= debounceMs_;
  }

  bool down() const { return down_; }
  bool held() const { return down_ && raw_; }
  bool pressed() const { return pressed_; }

private:
  uint8_t pin_;
  uint32_t debounceMs_;
  bool raw_ = false;
  bool down_ = false;
  bool pressed_ = false;
  uint32_t changedAt_ = 0;
};

enum class State : uint8_t {
  LOCKED,           // Konfiguration nicht bestaetigt: keine Bewegung.
  LED_TEST_BACKGROUND, // Einschalttest: Hintergrund kurz einschalten.
  LED_TEST_HOODS,      // Einschalttest: Hauben einzeln nacheinander einschalten.
  HOME_SWITCH_INIT, // Vor dem Referenzieren beide Taster stabil einlesen.
  HOME_Z_RELEASE,   // Einen beim Start gedrueckten Z-Taster freifahren.
  HOME_Z_FAST,      // Obere Z-Referenz schnell suchen.
  HOME_Z_FAST_CONTACT, // Stillstand abwarten und Z auf null setzen.
  HOME_Z_BACKOFF,      // Z-Taster freifahren.
  HOME_Z_SLOW,         // Referenzpunkt langsam und wiederholbar anfahren.
  HOME_Z_SLOW_CONTACT, // Stillstand abwarten und Nullpunkt speichern.
  HOME_Z_CLEAR,        // Z anheben, bevor die X-Referenzfahrt beginnt.
  HOME_X_RELEASE, // Einen beim Start gedrueckten X-Taster freifahren.
  HOME_X_FAST,    // X-Taster schnell suchen.
  HOME_X_FAST_CONTACT, // Nach dem ersten Kontakt Stillstand abwarten.
  HOME_X_BACKOFF,      // X-Taster freifahren.
  HOME_X_SLOW,         // X-Taster langsam erneut suchen.
  HOME_X_SLOW_CONTACT, // Nach dem zweiten Kontakt X nullen.
  HOME_X_CLEAR,        // X-Taster nach dem Nullpunkt freifahren.
  PARK_RAISE,          // Erst anheben, damit die seitliche Fahrt frei ist.
  PARK_ALIGN,          // X ueber der konfigurierten Parkhaube ausrichten.
  PARK_LOWER,    // Z bis zur kalibrierten, mechanisch entlasteten Position.
  PARK_SETTLE,   // Magnet sicher loesen, dann Motorstrom abschalten.
  STANDBY,       // Motoren aus, Kugeln an, Startknopf blinkt; Start referenziert.
  MANUAL,        // Kontinuierliche Joystickfahrt und Standby-Ueberwachung.
  MAGNET_SETTLE, // Magnet anziehen lassen, bevor gehoben wird.
  LIFT,          // Haube heben und deren beide PWM-Lichter einschalten.
  SHOW,          // Haube oben fuer die konfigurierte Zeit zeigen.
  LOWER,         // Haube auf dieselbe Eisenplatte zuruecksetzen.
  RELEASE,       // Magnet loesen und auf den Abwurf warten.
  CLEAR,         // Haken von der Platte abheben.
  FAULT          // Bewegung einfrieren und Last/Motorstrom beibehalten.
};

struct TMCStatus {
  uint32_t ioin = 0;
  uint32_t drvStatus = 0;
  uint8_t gstat = 0;
  int32_t velocity = 0;
  int32_t previousVelocity = 0;
  int32_t position = 0;
  int32_t target = 0;
  uint32_t capturedAt = 0;
  State state = State::LOCKED;
  bool warningActive = false;
};
