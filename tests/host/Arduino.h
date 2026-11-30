#pragma once
#include <algorithm>
#include <cstring>
#include <string>
#include <stddef.h>
#include <stdint.h>
#include "freertos/task.h"

constexpr int LOW = 0, HIGH = 1, OUTPUT = 1, INPUT = 0, ADC_11db = 3, MSBFIRST = 1;
void pinMode(int pin, int mode);
void digitalWrite(int pin, int value);
void analogSetPinAttenuation(int pin, int attenuation);
int analogRead(int pin);
int analogReadMilliVolts(int pin);
void shiftOut(int data, int clock, int order, uint8_t value);

using std::max;
using std::min;
template<class T, class L, class H>
T constrain(T value, L low, H high) {
  return std::max(static_cast<T>(low), std::min(value, static_cast<T>(high)));
}
inline void delay(unsigned long) {}
struct String : std::string {
  using std::string::string;
  using std::string::append;
  bool isEmpty() const { return empty(); }
  bool reserve(size_t capacity) { std::string::reserve(capacity); return true; }
  String& append(const char* text) { std::string::append(text); return *this; }
};
