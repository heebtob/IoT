#pragma once
#include <cstdint>
#include <algorithm>

// Nur Register-/Bewegungsmodell, keine Simulation der Motorphysik.
class TMC5160Stepper {
public:
  int32_t actual = 0, target = 0, velocity = 0, physical = 0;
  uint32_t speed = 0, events = 0, status = 0, ioin = 0x30000000;
  uint8_t mode = 3, chopper = 0, gstat = 0;
  bool sgStop = false;
  TMC5160Stepper(uint8_t, float) {}
  void begin() { actual = target = 0; }
  void RAMPMODE(uint8_t value) { mode = value; if (value == 3) velocity = 0; }
  void toff(uint8_t value) { chopper = value; }
  void GSTAT(uint8_t value) { gstat &= ~value; }
  uint8_t GSTAT() { return gstat; }
  uint32_t IOIN() { return ioin; }
  uint32_t DRV_STATUS() { return status; }
  uint32_t RAMP_STAT() { uint32_t value = events; events = 0; return value; }
  int32_t XACTUAL() { return actual; }
  void XACTUAL(int32_t value) { actual = value; }
  int32_t VACTUAL() { return velocity; }
  void XTARGET(int32_t value) { target = value; }
  void VMAX(uint32_t value) { speed = value; }
  void sg_stop(bool value) { sgStop = value; }
  void GCONF(uint32_t) {}
  void shaft(bool) {}
  void en_pwm_mode(bool) {}
  void microsteps(uint16_t) {}
  void rms_current(uint16_t, float) {}
  void blank_time(uint8_t) {}
  void hysteresis_start(uint8_t) {}
  void hysteresis_end(int8_t) {}
  void semin(uint8_t) {}
  void SW_MODE(uint32_t) {}
  void VSTART(uint32_t) {}
  void VSTOP(uint32_t) {}
  void v1(uint32_t) {}
  void a1(uint16_t) {}
  void AMAX(uint16_t) {}
  void DMAX(uint16_t) {}
  void d1(uint16_t) {}
  void TZEROWAIT(uint16_t) {}
  void TCOOLTHRS(uint32_t) {}
  void THIGH(uint32_t) {}
  void sgt(int8_t) {}
  void sfilt(bool) {}

  void tick() {
    if (!chopper || mode == 3) { velocity = 0; return; }
    int32_t delta = 0;
    if (mode == 2) {
      delta = -50;
      velocity = -static_cast<int32_t>(speed);
      if (sgStop && physical + delta <= 0) {
        delta = -physical;
        velocity = 0;
        events |= 1UL << 6;
      }
    } else if (mode == 0) {
      delta = std::max(-200, std::min(200, target - actual));
      velocity = delta == 0 ? 0 : (delta > 0 ? 1 : -1);
    }
    actual += delta;
    physical += delta;
    if (mode == 0 && actual == target) velocity = 0;
  }
};
