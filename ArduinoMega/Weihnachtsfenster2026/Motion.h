#pragma once
#include <TMCStepper.h>
#include "Config.h"

class Axis {
public:
  TMC5160Stepper driver;
  int32_t position = 0;
  int32_t velocity = 0;
  int32_t target = 0;
  uint32_t rampStatus = 0;
  uint32_t commandAt = 0;
  bool moving = false;
  bool velocityMode = false;

  Axis(uint8_t cs, float rsense) : driver(cs, rsense) {}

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

  void enable(bool enabled) { driver.toff(enabled ? 4 : 0); }

  void sample() {
    position = driver.XACTUAL();
    velocity = driver.VACTUAL();
    // RAMP_STAT ist read-to-clear: genau einmal lesen und Stall-Ereignis speichern.
    rampStatus = driver.RAMP_STAT();
  }

  bool arrived() const {
    return !velocityMode && position == target && velocity == 0;
  }

  void moveTo(int32_t destination, uint32_t speed, uint32_t now) {
    target = destination;
    commandAt = now;
    velocityMode = false;
    moving = true;
    driver.VMAX(speed);
    driver.XTARGET(target);
    driver.RAMPMODE(0);
  }

  void seekNegative(uint32_t speed, uint32_t now) {
    commandAt = now;
    velocityMode = true;
    moving = true;
    driver.VMAX(speed);
    driver.RAMPMODE(2);
  }

  void freeze() {
    driver.RAMPMODE(3); // Sofort halten; Strom nicht abschalten, Z koennte absinken.
    driver.VMAX(0);
    moving = false;
    velocityMode = false;
    target = position;
    driver.XTARGET(target);
  }

  void zero() {
    freeze();
    driver.XACTUAL(0);
    driver.XTARGET(0);
    position = target = 0;
  }
};

class Button {
public:
  explicit Button(uint8_t pin) : pin_(pin) {}
  void begin(uint32_t now) {
    pinMode(pin_, INPUT_PULLUP);
    raw_ = down_ = digitalRead(pin_) == LOW;
    changedAt_ = now;
  }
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
  bool down() const { return down_; }
  bool held() const { return down_ && raw_; }
  bool pressed() const { return pressed_; }
private:
  uint8_t pin_;
  bool raw_ = false;
  bool down_ = false;
  bool pressed_ = false;
  uint32_t changedAt_ = 0;
};

enum class State : uint8_t {
  LOCKED, HOME_Z_RELEASE, HOME_Z_FAST, HOME_Z_FAST_CONTACT,
  HOME_Z_BACKOFF, HOME_Z_SLOW, HOME_Z_SLOW_CONTACT, HOME_Z_CLEAR,
  HOME_X_SEEK, HOME_X_BACKOFF,
  PARK_RAISE, PARK_ALIGN, PARK_LOWER, PARK_SETTLE, STANDBY,
  WAKE_RAISE, MANUAL, PICK_ALIGN, PICK_LOWER, MAGNET_SETTLE,
  LIFT, SHOW, LOWER, RELEASE, CLEAR, FAULT
};
