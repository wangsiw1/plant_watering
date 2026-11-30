#include <unity.h>
#include <chrono>
#include <future>
#include <vector>
#include "AutomaticCommand.h"
#include "BluetoothProtocol.h"
#include "HardwareConfig.h"
#include "Pump.h"
#include "Sensor.h"
#include "esp_timer.h"

void hostRunPumpTask();
extern TickType_t hostPumpWait;

namespace {
int tankMv;
int64_t nowUs;
bool windowOpen = true;
std::promise<void>* pumpOffSignal = nullptr;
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

void automaticCommandsCheckThePumpAndWindowAtEachStart() {
  sample(3000);
  TEST_ASSERT_TRUE(setAutoEnabled(true));
  RuntimeSnapshot state{};
  getRuntimeSnapshot(state);
  AutomaticCommand water(state.modeGeneration, BT_TLV::TYPE_CMD_WATER);
  AutomaticCommand probe(state.modeGeneration, BT_TLV::TYPE_CMD_PROBE);
  int starts = 0;
  auto start = [&] { ++starts; return true; };
  TEST_ASSERT_TRUE(probe.tryStart(start));
  TEST_ASSERT_FALSE(water.tryStart(start));
  TEST_ASSERT_TRUE(startAutomaticPump(state.modeGeneration));
  TEST_ASSERT_TRUE(water.tryStart(start));
  windowOpen = false;
  TEST_ASSERT_TRUE(water.current());
  TEST_ASSERT_FALSE(water.tryStart(start));
  TEST_ASSERT_TRUE(probe.tryStart(start));
  windowOpen = true;
  TEST_ASSERT_FALSE(water.tryStart([] { return false; }));
  TEST_ASSERT_TRUE(setAutoEnabled(false));
  TEST_ASSERT_TRUE(setAutoEnabled(true));
  getRuntimeSnapshot(state);
  TEST_ASSERT_TRUE(startAutomaticPump(state.modeGeneration));
  TEST_ASSERT_FALSE(water.tryStart(start));
  TEST_ASSERT_FALSE(probe.tryStart(start));
  TEST_ASSERT_EQUAL_INT(3, starts);
  TEST_ASSERT_TRUE(setAutoEnabled(false));
}

void disablingAutoStopsThePumpBeforeWaitingForAnInFlightRadioStart() {
  sample(3000);
  TEST_ASSERT_TRUE(setAutoEnabled(true));
  RuntimeSnapshot state{};
  getRuntimeSnapshot(state);
  TEST_ASSERT_TRUE(startAutomaticPump(state.modeGeneration));
  AutomaticCommand water(state.modeGeneration, BT_TLV::TYPE_CMD_WATER);
  std::promise<void> enteredRadio, releaseRadio, pumpOff;
  auto release = releaseRadio.get_future();
  pumpOffSignal = &pumpOff;
  auto sending = std::async(std::launch::async, [&] {
    return water.tryStart([&] {
      enteredRadio.set_value();
      release.wait();
      return true;
    });
  });
  enteredRadio.get_future().wait();
  auto disabling = std::async(std::launch::async, [] { return setAutoEnabled(false); });
  pumpOff.get_future().wait();
  bool waiting = disabling.wait_for(std::chrono::milliseconds(30)) == std::future_status::timeout;
  releaseRadio.set_value();
  bool started = sending.get();
  bool disabled = disabling.get();
  pumpOffSignal = nullptr;
  TEST_ASSERT_TRUE(waiting);
  TEST_ASSERT_TRUE(started);
  TEST_ASSERT_TRUE(disabled);
  TEST_ASSERT_FALSE(water.current());
}
}

void pinMode(int, int) {}
void analogSetPinAttenuation(int, int) {}
int analogReadMilliVolts(int) { return tankMv; }
void digitalWrite(int pin, int value) {
  TEST_ASSERT_EQUAL_INT(PUMP_PIN, pin);
  pumpWrites.push_back(value);
  if (value == LOW && pumpOffSignal) pumpOffSignal->set_value();
}
int64_t esp_timer_get_time() { return nowUs; }
void autoRecoverySetArmed(bool) {}
bool wateringWindowOpenNow() { return windowOpen; }

void setup() {
  UNITY_BEGIN();
  RUN_TEST(tankMustBeReadyAndStrictlyAboveThreshold);
  RUN_TEST(timeoutRoundsUpAndStopsAtDeadline);
  RUN_TEST(staleAutomaticStopCannotSwitchOffManualPump);
  RUN_TEST(automaticCommandsCheckThePumpAndWindowAtEachStart);
  RUN_TEST(disablingAutoStopsThePumpBeforeWaitingForAnInFlightRadioStart);
  UNITY_END();
}
