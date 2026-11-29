#include "Sensor.h"
#include <Arduino.h>
#include "HardwareConfig.h"
#include "Pump.h"
#include <atomic>

namespace {
std::atomic<int> tankMv{-1};
}

void sensorBegin() {
  analogSetPinAttenuation(TANK_SENSOR_PIN, ADC_11db);
  pinMode(TANK_SENSOR_PIN, INPUT);
  readTankLevel();
}

void readTankLevel() {
  int sample = analogReadMilliVolts(TANK_SENSOR_PIN);
  int previous = tankMv.exchange(sample);
  if (previous > TANK_LOW_THRESHOLD_MV && sample <= TANK_LOW_THRESHOLD_MV) stopPump();
}

int getTankLevel() {
  return max(0, tankMv.load());
}

bool tankSensorIsReady() {
  return tankMv.load() >= 0;
}

bool isTankLow() {
  return tankSensorIsReady() && getTankLevel() <= TANK_LOW_THRESHOLD_MV;
}

bool isTankSafe() {
  return tankMv.load() > TANK_LOW_THRESHOLD_MV;
}
