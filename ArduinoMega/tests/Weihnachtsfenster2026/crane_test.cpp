#include <cassert>
#include <iostream>
#include "fakes/Arduino.h"

uint32_t fakeNow = 0;
uint8_t pins[70];
uint8_t pwm[70];

#include "../../Weihnachtsfenster2026/Weihnachtsfenster2026.ino"

bool simulateHomeSwitch = false;

void advance(uint32_t duration) {
  for (uint32_t elapsed = 0; elapsed < duration; elapsed += CONTROL_PERIOD_MS) {
    fakeNow += CONTROL_PERIOD_MS;
    xAxis.driver.tick();
    zAxis.driver.tick();
    if (simulateHomeSwitch)
      pins[Z_HOME_SWITCH] = zAxis.driver.physical <= 0 ? LOW : HIGH;
    loop();
  }
}

void until(State expected, uint32_t limit = 10000) {
  for (uint32_t elapsed = 0; elapsed < limit && state != expected;
       elapsed += CONTROL_PERIOD_MS) advance(CONTROL_PERIOD_MS);
  if (state != expected)
    std::cerr << "Expected state " << static_cast<int>(expected)
              << ", got " << static_cast<int>(state) << ", X=" << xAxis.position
              << ", Z=" << zAxis.position << "\n";
  assert(state == expected);
}

void position(Axis &axis, int32_t value) {
  axis.driver.actual = axis.driver.target = axis.driver.physical = value;
  axis.driver.velocity = 0;
  axis.driver.mode = 0;
  axis.target = value;
  axis.velocityMode = false;
  axis.sample();
}

void reset() {
  std::fill_n(pins, 70, HIGH);
  std::fill_n(pwm, 70, 0);
  fakeNow = 1000;
  simulateHomeSwitch = false;
  xAxis = Axis(X_CS, X_RSENSE_OHM);
  zAxis = Axis(Z_CS, Z_RSENSE_OHM);
  startButton = Button(START_BUTTON);
  upButton = Button(JOYSTICK_UP);
  downButton = Button(JOYSTICK_DOWN);
  leftButton = Button(JOYSTICK_LEFT);
  rightButton = Button(JOYSTICK_RIGHT);
  homeButton = Button(Z_HOME_SWITCH);
  startButton.begin(fakeNow);
  upButton.begin(fakeNow);
  downButton.begin(fakeNow);
  leftButton.begin(fakeNow);
  rightButton.begin(fakeNow);
  homeButton.begin(fakeNow);
  xAxis.begin(X_CURRENT_MA, false, 0.5f);
  zAxis.begin(Z_CURRENT_MA, false, 1.0f);
  xAxis.enable(true);
  zAxis.enable(true);
  position(xAxis, HOODS[0].x);
  position(zAxis, Z_LIFT);
  state = State::MANUAL;
  stateAt = lastMovementAt = lastControlAt = lastHealthAt = fakeNow;
  activeHood = PARK_HOOD;
  xReferenced = zReferenced = true;
  stallArmed = false;
  joystickReleased = true;
  contactStable = false;
  magnet(false);
  relay(SNOWGLOBE_RELAY, false);
}

void testManualPlateGateAndRelease() {
  reset();
  position(xAxis, 4000); // Keine Eisenplatte.
  position(zAxis, Z_FREE_LIMIT);
  pins[JOYSTICK_DOWN] = LOW;
  advance(100);
  assert(state == State::MANUAL && zAxis.target == Z_FREE_LIMIT);
  assert(!magnetOn);
  position(zAxis, Z_FREE_LIMIT + 1000);
  pins[JOYSTICK_DOWN] = HIGH;
  pins[JOYSTICK_RIGHT] = LOW;
  advance(100);
  assert(xAxis.target == 4000); // Kein seitliches Ziehen unter der Fahrhoehe.

  reset();
  pins[JOYSTICK_UP] = LOW;
  pins[JOYSTICK_DOWN] = LOW;
  advance(100);
  assert(zAxis.target == Z_LIFT); // Gegenlaeufige Taster.
  pins[JOYSTICK_DOWN] = HIGH;
  advance(40);
  const int32_t targetAtRelease = zAxis.target;
  pins[JOYSTICK_UP] = HIGH;
  advance(100);
  assert(zAxis.position >= targetAtRelease - JOG_STEPS);
  assert(state == State::MANUAL);
}

void testFullPickupAndLightsForEveryHood() {
  for (uint8_t hood = 0; hood < HOOD_COUNT; ++hood) {
    reset();
    position(xAxis, HOODS[hood].x + PLATE_X_TOLERANCE);
    position(zAxis, Z_FREE_LIMIT);
    pins[JOYSTICK_DOWN] = LOW;
    until(State::PICK_LOWER);
    assert(xAxis.position == HOODS[hood].x);
    assert(!magnetOn);
    until(State::MAGNET_SETTLE);
    assert(magnetOn && zAxis.position == HOODS[hood].bottomZ);
    assert(pwm[HOODS[hood].lightA] == 0);
    until(State::LIFT);
    assert(pwm[HOODS[hood].lightA] == 0); // Nicht nur wegen Magnet eingeschaltet.
    until(State::SHOW);
    assert(magnetOn && pwm[HOODS[hood].lightA] == HOODS[hood].brightnessA);
    assert(pwm[HOODS[hood].lightB] == HOODS[hood].brightnessB);
    for (uint8_t other = 0; other < HOOD_COUNT; ++other)
      if (other != hood) assert(pwm[HOODS[other].lightA] == 0);
    const uint32_t showStarted = stateAt;
    advance(SHOW_TIME_MS - CONTROL_PERIOD_MS);
    assert(state == State::SHOW);
    advance(CONTROL_PERIOD_MS);
    assert(state == State::LOWER && fakeNow - showStarted == SHOW_TIME_MS);
    assert(magnetOn && pwm[HOODS[hood].lightA] != 0);
    until(State::RELEASE);
    assert(zAxis.position == HOODS[hood].bottomZ);
    assert(!magnetOn && pwm[HOODS[hood].lightA] == 0);
    until(State::MANUAL);
    assert(zAxis.position == HOODS[hood].bottomZ - RELEASE_LIFT);
    advance(100);
    assert(state == State::MANUAL); // DOWN bleibt gehalten: kein neuer Griff.
    pins[JOYSTICK_DOWN] = HIGH;
    advance(40);
    assert(joystickReleased);
  }
}

void testStandbyAndStartEdge() {
  reset();
  position(xAxis, HOODS[2].x);
  position(zAxis, Z_FREE_LIMIT);
  pins[JOYSTICK_DOWN] = LOW;
  joystickReleased = false;
  lastMovementAt = fakeNow - STANDBY_TIMEOUT_MS + CONTROL_PERIOD_MS;
  runState(fakeNow);
  assert(state == State::MANUAL);
  advance(CONTROL_PERIOD_MS);
  assert(state == State::PARK_RAISE);
  assert(pins[SNOWGLOBE_RELAY] != RELAY_ON);
  until(State::STANDBY);
  assert(xAxis.position == HOODS[PARK_HOOD].x);
  assert(zAxis.position == HOODS[PARK_HOOD].bottomZ);
  assert(xAxis.driver.chopper == 0 && zAxis.driver.chopper == 0);
  assert(!magnetOn && pins[SNOWGLOBE_RELAY] == RELAY_ON);
  pins[JOYSTICK_RIGHT] = LOW;
  advance(100);
  assert(state == State::STANDBY);
  pins[START_BUTTON] = LOW;
  advance(10);
  assert(state == State::STANDBY); // Entprellung.
  advance(30);
  assert(state == State::WAKE_RAISE);
  assert(pins[SNOWGLOBE_RELAY] != RELAY_ON);
  until(State::MANUAL);
  assert(zAxis.position == Z_LIFT);
}

void testFaultPreservesSuspendedLoad() {
  reset();
  magnet(true);
  zAxis.driver.status = 1UL << 25; // Uebertemperatur.
  advance(HEALTH_PERIOD_MS);
  assert(state == State::FAULT && magnetOn);
  assert(xAxis.driver.chopper != 0 && zAxis.driver.chopper != 0);
  assert(xAxis.driver.mode == 3 && zAxis.driver.mode == 3);
  pins[START_BUTTON] = LOW;
  advance(100);
  assert(state == State::FAULT);

  reset();
  xAxis.driver.status = 1UL << 15; // fsactive ist kein Fehler.
  assert(driverHealthy(xAxis));
  xAxis.driver.ioin |= 1UL << 6;
  assert(!driverHealthy(xAxis));
  xAxis.driver.ioin = 0x30000000;
  xAxis.driver.ioin |= 1UL << 4; // Externes DRV_ENN deaktiviert den Leistungsteil.
  assert(!driverHealthy(xAxis));
  xAxis.driver.ioin = 0x30000000;
  xAxis.driver.gstat = 1;
  assert(!driverHealthy(xAxis));
}

void testHomingAndMissingSensors() {
  reset();
  xReferenced = zReferenced = false;
  position(xAxis, 0);
  position(zAxis, 0);
  xAxis.driver.physical = 5000;
  zAxis.driver.physical = 2000;
  simulateHomeSwitch = true;
  startZSeek(false, fakeNow);
  until(State::STANDBY, 20000);
  assert(xReferenced && zReferenced);
  assert(xAxis.position == HOODS[PARK_HOOD].x);
  assert(zAxis.position == HOODS[PARK_HOOD].bottomZ);

  reset();
  xReferenced = zReferenced = false;
  position(xAxis, 0);
  position(zAxis, 0);
  xAxis.driver.physical = 5000;
  pins[Z_HOME_SWITCH] = LOW;
  homeButton.begin(fakeNow);
  simulateHomeSwitch = true;
  enter(State::HOME_Z_RELEASE, fakeNow);
  zAxis.moveTo(Z_HOME_BACKOFF, Z_HOME_VMAX, fakeNow);
  until(State::STANDBY, 20000);
  assert(xReferenced && zReferenced); // Einschalten mit bereits gedruecktem Taster.

  reset();
  xReferenced = zReferenced = false;
  startZSeek(false, fakeNow);
  advance(100);
  assert(state == State::HOME_Z_FAST);
  fakeNow = stateAt + HOME_TIMEOUT_MS;
  assert(!checkSafety(fakeNow) && state == State::FAULT);

  reset();
  state = State::HOME_X_SEEK;
  pins[Z_HOME_SWITCH] = LOW;
  assert(!checkSafety(fakeNow) && state == State::FAULT);

  reset();
  state = State::HOME_X_SEEK;
  stallArmed = true;
  xReferenced = false;
  homeStartPosition = xAxis.position;
  xAxis.position -= X_HOME_MAX_TRAVEL + 1;
  assert(!checkSafety(fakeNow) && state == State::FAULT);
}

void testRolloverAndConfigurationLock() {
  reset();
  fakeNow = 0xFFFFFF00u;
  lastControlAt = lastHealthAt = lastMovementAt = fakeNow;
  advance(500);
  assert(state == State::MANUAL);
  fakeNow = lastMovementAt + STANDBY_TIMEOUT_MS;
  runState(fakeNow);
  assert(state == State::PARK_RAISE);

  reset();
  state = State::LOCKED;
  setup();
  assert(state == State::LOCKED);
  assert(xAxis.driver.chopper == 0 && zAxis.driver.chopper == 0);
  assert(!magnetOn && pins[SNOWGLOBE_RELAY] != RELAY_ON);
}

int main() {
  assert(configurationValid());
  testManualPlateGateAndRelease();
  testFullPickupAndLightsForEveryHood();
  testStandbyAndStartEdge();
  testFaultPreservesSuspendedLoad();
  testHomingAndMissingSensors();
  testRolloverAndConfigurationLock();
  std::cout << "Crane state-machine tests passed\n";
}
