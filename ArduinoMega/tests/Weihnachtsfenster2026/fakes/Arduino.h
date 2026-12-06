#pragma once
#include <cstdint>
#include <cstdlib>
#include <algorithm>

constexpr uint8_t HIGH = 1, LOW = 0, OUTPUT = 1, INPUT_PULLUP = 2, SS = 53;
struct __FlashStringHelper {};
#define F(text) reinterpret_cast<const __FlashStringHelper *>(text)

extern uint32_t fakeNow;
extern uint8_t pins[70];
extern uint8_t pwm[70];
inline uint32_t millis() { return fakeNow; }
inline void pinMode(uint8_t, uint8_t) {}
inline void digitalWrite(uint8_t pin, uint8_t value) { pins[pin] = value; }
inline int digitalRead(uint8_t pin) { return pins[pin]; }
inline void analogWrite(uint8_t pin, uint8_t value) { pwm[pin] = value; }
template<class T> T min(T a, T b) { return std::min(a, b); }
template<class T> T max(T a, T b) { return std::max(a, b); }
template<class T> T constrain(T value, T low, T high) {
  return min(high, max(low, value));
}
struct FakeSerial {
  void begin(int) {}
  template<class T> void print(T) {}
  template<class T> void println(T) {}
};
static FakeSerial Serial;
