#include <unity.h>
#include <vector>
#include "HardwareConfig.h"
#include "Pump.h"
#include "Sensor.h"
#include "esp_timer.h"
#include "freertos/timers.h"

struct HostTimer {
  void (*callback)(TimerHandle_t);
  TickType_t periodMs;
};
namespace {
HostTimer timer{};
int tankMv;
int64_t nowUs;
bool timerAvailable = true;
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
  TEST_ASSERT_FALSE(pumpIsOn());
  sample(2801);
  TEST_ASSERT_TRUE(startManualPump(1));
  TEST_ASSERT_TRUE(pumpIsOn());
  TEST_ASSERT_TRUE(manualPumpIsActive());
  sample(2800);
  timer.callback(&timer);
  TEST_ASSERT_FALSE(pumpIsOn());
  TEST_ASSERT_FALSE(manualPumpIsActive());
}

void timeoutRoundsUpAndStopsAtDeadline() {
  nowUs = 8000000;
  sample(3000);
  TEST_ASSERT_TRUE(startManualPump(1));
  TEST_ASSERT_EQUAL_UINT32(100, timer.periodMs);
  nowUs += 999001;
  timer.callback(&timer);
  TEST_ASSERT_TRUE(pumpIsOn());
  TEST_ASSERT_EQUAL_UINT32(1, timer.periodMs);
  nowUs += 999;
  timer.callback(&timer);
  TEST_ASSERT_FALSE(manualPumpIsActive());
  TEST_ASSERT_FALSE(pumpIsOn());
}

void timerFailureLeavesOutputOffAtStartAndDuringRun() {
  sample(3000);
  timerAvailable = false;
  TEST_ASSERT_FALSE(startManualPump(1));
  TEST_ASSERT_FALSE(pumpIsOn());
  timerAvailable = true;
  TEST_ASSERT_TRUE(startManualPump(1));
  timerAvailable = false;
  timer.callback(&timer);
  TEST_ASSERT_FALSE(pumpIsOn());
  TEST_ASSERT_FALSE(manualPumpIsActive());
  timerAvailable = true;
}

void cancelledManualTimerCannotStopALaterAutomaticBatch() {
  sample(3000);
  TEST_ASSERT_TRUE(startManualPump(1));
  stopManualPump();
  TEST_ASSERT_FALSE(pumpIsOn());
  pumpOn();
  pumpWrites.clear();
  timer.callback(&timer);
  TEST_ASSERT_TRUE(pumpWrites.empty());
  TEST_ASSERT_TRUE(pumpIsOn());
  pumpOff();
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
TimerHandle_t xTimerCreate(const char*, TickType_t, int, void*, void (*callback)(TimerHandle_t)) {
  timer.callback = callback;
  return &timer;
}
int xTimerChangePeriod(TimerHandle_t, TickType_t period, TickType_t) {
  timer.periodMs = period;
  return timerAvailable ? pdPASS : pdFALSE;
}
int xTimerStop(TimerHandle_t, TickType_t) { return pdPASS; }

void setup() {
  UNITY_BEGIN();
  RUN_TEST(tankMustBeReadyAndStrictlyAboveThreshold);
  RUN_TEST(timeoutRoundsUpAndStopsAtDeadline);
  RUN_TEST(timerFailureLeavesOutputOffAtStartAndDuringRun);
  RUN_TEST(cancelledManualTimerCannotStopALaterAutomaticBatch);
  UNITY_END();
}
