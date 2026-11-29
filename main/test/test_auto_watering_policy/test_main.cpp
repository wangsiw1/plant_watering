#include <Arduino.h>
#include <unity.h>

#include "AutoWateringPolicy.h"

namespace {

void testCooldownBoundaries() {
  TEST_ASSERT_TRUE(autoWateringCooldownComplete(1000, 0, 60));
  TEST_ASSERT_FALSE(autoWateringCooldownComplete(1059, 1000, 60));
  TEST_ASSERT_TRUE(autoWateringCooldownComplete(1060, 1000, 60));
  TEST_ASSERT_TRUE(autoWateringCooldownComplete(2000, 1000, 60));
  TEST_ASSERT_FALSE(autoWateringCooldownComplete(999, 1000, 60));
}

void testPotsWithDifferentIntervalsAreSelectedIndependently() {
  TEST_ASSERT_FALSE(autoWateringPotEligible(
      1500, 1000, 600, 1200, 2500, 2000));
  TEST_ASSERT_TRUE(autoWateringPotEligible(
      1500, 1000, 300, 1200, 2500, 2000));
  TEST_ASSERT_FALSE(autoWateringPotEligible(
      1500, 1000, 300, 100, 2500, 2000));
  TEST_ASSERT_FALSE(autoWateringPotEligible(
      1500, 1000, 300, 1200, 1900, 2000));
}

void testCompletedMaskUpdatesOnlySuccessfulPots() {
  uint32_t history[4] = {10, 20, 30, 40};
  TEST_ASSERT_TRUE(applyCompletedAutoWatering(
      history, 4, static_cast<uint16_t>((1u << 1) | (1u << 3)), 100));
  TEST_ASSERT_EQUAL_UINT32(10, history[0]);
  TEST_ASSERT_EQUAL_UINT32(100, history[1]);
  TEST_ASSERT_EQUAL_UINT32(30, history[2]);
  TEST_ASSERT_EQUAL_UINT32(100, history[3]);

  TEST_ASSERT_FALSE(applyCompletedAutoWatering(
      history, 4, static_cast<uint16_t>((1u << 1) | (1u << 3)), 100));
  TEST_ASSERT_FALSE(applyCompletedAutoWatering(history, 4, 0x0F, 0));
}

void testConfiguredLimits() {
  TEST_ASSERT_EQUAL_UINT32(60, WATER_INTERVAL_MIN);
  TEST_ASSERT_EQUAL_UINT32(2419200, WATER_INTERVAL_MAX);
  TEST_ASSERT_EQUAL_UINT32(3600, DEFAULT_WATER_INTERVAL);
  TEST_ASSERT_FALSE(validWaterInterval(59));
  TEST_ASSERT_TRUE(validWaterInterval(60));
  TEST_ASSERT_TRUE(validWaterInterval(2419200));
  TEST_ASSERT_FALSE(validWaterInterval(2419201));
}

}  // namespace

void setup() {
  delay(2000);
  UNITY_BEGIN();
  RUN_TEST(testCooldownBoundaries);
  RUN_TEST(testPotsWithDifferentIntervalsAreSelectedIndependently);
  RUN_TEST(testCompletedMaskUpdatesOnlySuccessfulPots);
  RUN_TEST(testConfiguredLimits);
  UNITY_END();
}

void loop() {}
