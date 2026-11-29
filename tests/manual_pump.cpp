#include <unity.h>
#include <vector>
#include "HardwareConfig.h"
#include "Pump.h"
#include "Sensor.h"
#include "esp_timer.h"
#include "config.h"

void hostRunPumpTask();
extern TickType_t hostPumpWait;

namespace {
int tankMv;
int64_t nowUs;
PumpMode pumpMode() {
  RuntimeSnapshot runtime{};
  getRuntimeSnapshot(runtime);
  return runtime.pump;
}
std::vector<int> pumpWrites;

void sample(int mv) {
  tankMv = mv;
  if (tankSensorIsReady()) readTankLevel();
  else sensorBegin();
}

void tankMustBeReadyAndStrictlyAboveThreshold() {
  pumpBegin();
  TEST_ASSERT_FALSE(tankSensorIsReady());
  TEST_ASSERT_FALSE(startManualPump(1));
  tankMv = 2800;
  sensorBegin();
  TEST_ASSERT_TRUE(tankSensorIsReady());
  TEST_ASSERT_FALSE(startManualPump(1));
  TEST_ASSERT_TRUE(pumpMode() == PumpMode::Off);
  sample(2801);
  TEST_ASSERT_TRUE(startManualPump(1));
  TEST_ASSERT_TRUE(pumpMode() == PumpMode::Manual);
  sample(2800);
  TEST_ASSERT_TRUE(pumpMode() == PumpMode::Off);
}

void timeoutRoundsUpAndStopsAtDeadline() {
  nowUs = 8000000;
  sample(3000);
  TEST_ASSERT_TRUE(startManualPump(1));
  TEST_ASSERT_EQUAL_UINT32(1000, hostPumpWait);
  nowUs += 999001;
  hostRunPumpTask();
  TEST_ASSERT_TRUE(pumpMode() == PumpMode::Manual);
  TEST_ASSERT_EQUAL_UINT32(1, hostPumpWait);
  nowUs += 999;
  hostRunPumpTask();
  TEST_ASSERT_TRUE(pumpMode() == PumpMode::Off);
}

void staleAutomaticStopCannotSwitchOffManualPump() {
  sample(3000);
  TEST_ASSERT_TRUE(setAutoEnabled(true));
  RuntimeSnapshot autoMode{};
  getRuntimeSnapshot(autoMode);
  TEST_ASSERT_TRUE(startAutomaticPump(autoMode.modeGeneration));
  TEST_ASSERT_TRUE(setAutoEnabled(false));
  TEST_ASSERT_EQUAL_INT(LOW, pumpWrites.back());
  TEST_ASSERT_TRUE(startManualPump(1));
  stopAutomaticPump(autoMode.modeGeneration);
  TEST_ASSERT_EQUAL_INT(HIGH, pumpWrites.back());
  TEST_ASSERT_TRUE(setAutoEnabled(true));
  TEST_ASSERT_EQUAL_INT(LOW, pumpWrites.back());
  TEST_ASSERT_FALSE(startAutomaticPump(autoMode.modeGeneration));
  TEST_ASSERT_FALSE(startManualPump(1));
  TEST_ASSERT_TRUE(setAutoEnabled(false));
}
}

void pinMode(int, int) {}
void analogSetPinAttenuation(int, int) {}
int analogReadMilliVolts(int) { return tankMv; }
void digitalWrite(int pin, int value) {
  TEST_ASSERT_EQUAL_INT(PUMP_PIN, pin);
  pumpWrites.push_back(value);
}
int64_t esp_timer_get_time() { return nowUs; }
void autoRecoverySetArmed(bool) {}

void setup() {
  UNITY_BEGIN();
  RUN_TEST(tankMustBeReadyAndStrictlyAboveThreshold);
  RUN_TEST(timeoutRoundsUpAndStopsAtDeadline);
  RUN_TEST(staleAutomaticStopCannotSwitchOffManualPump);
  UNITY_END();
}
