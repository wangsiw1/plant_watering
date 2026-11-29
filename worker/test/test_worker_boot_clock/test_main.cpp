#include <Arduino.h>
#include <unity.h>

#include "WorkerBootClock.h"

namespace {

void assertLed(uint32_t elapsedMs, bool expected) {
  TEST_ASSERT_EQUAL(expected, workerBootRtcFaultLedOn(elapsedMs));
}

void testRtcSourceValidation() {
  TEST_ASSERT_TRUE(
      workerBootRtcSourceIsExternal(SOC_RTC_SLOW_CLK_SRC_XTAL32K));
  TEST_ASSERT_FALSE(
      workerBootRtcSourceIsExternal(SOC_RTC_SLOW_CLK_SRC_RC_SLOW));
  TEST_ASSERT_FALSE(
      workerBootRtcSourceIsExternal(SOC_RTC_SLOW_CLK_SRC_RC_FAST_D256));
  TEST_ASSERT_FALSE(workerBootRtcSourceIsExternal(
      SOC_RTC_SLOW_CLK_SRC_INVALID));
}

void testFaultPatternBoundaries() {
  assertLed(0, true);
  assertLed(99, true);
  assertLed(100, false);
  assertLed(199, false);
  assertLed(200, true);
  assertLed(299, true);
  assertLed(300, false);
  assertLed(399, false);
  assertLed(400, true);
  assertLed(499, true);
  assertLed(500, false);
  assertLed(1999, false);
  assertLed(2000, true);
}

void testFaultRetryBoundary() {
  TEST_ASSERT_FALSE(workerBootRtcFaultShouldRetry(0));
  TEST_ASSERT_FALSE(workerBootRtcFaultShouldRetry(59999));
  TEST_ASSERT_TRUE(workerBootRtcFaultShouldRetry(60000));
  TEST_ASSERT_TRUE(workerBootRtcFaultShouldRetry(60001));
}

}  // namespace

void setup() {
  delay(2000);
  UNITY_BEGIN();
  RUN_TEST(testRtcSourceValidation);
  RUN_TEST(testFaultPatternBoundaries);
  RUN_TEST(testFaultRetryBoundary);
  UNITY_END();
}

#ifdef ARDUINO
extern "C" void app_main() {
  initArduino();
  Serial.begin(115200);
  setup();
  for (;;) delay(1000);
}
#endif
