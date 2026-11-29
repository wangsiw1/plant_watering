#pragma once
#include <stdint.h>

// Clear the hardware outputs at app entry, before Arduino or RTC checks.
void valveBegin();
// Turn on indexed valve (default 0 for single-valve compatibility)
void valveOn(uint8_t idx = 0);
// Turn off indexed valve (default 0)
void valveOff(uint8_t idx = 0);
// Set valves by bitmask (bit 0 is pot 0). Returns false after shutdown is latched.
bool valveSetMask(uint16_t mask);
bool valveIsShuttingDown();

class ValveBatterySampling {
 public:
  ValveBatterySampling();
  ~ValveBatterySampling();
  ValveBatterySampling(const ValveBatterySampling&) = delete;
  ValveBatterySampling& operator=(const ValveBatterySampling&) = delete;

  explicit operator bool() const { return held_; }
  void latchShutdown();

 private:
  bool held_ = false;
};
