#include <Arduino.h>
#include <unity.h>

#include "StatusLed.h"

namespace {

void assertBrightness(StatusLedPattern pattern, uint32_t elapsedMs,
                      uint8_t expected) {
  TEST_ASSERT_EQUAL_UINT8(
      expected, statusLedPatternBrightness(pattern, elapsedMs));
}

void testWifiBreathingBoundaries() {
  assertBrightness(StatusLedPattern::WIFI_BREATHING, 0, 26);
  assertBrightness(StatusLedPattern::WIFI_BREATHING, 1000, 179);
  assertBrightness(StatusLedPattern::WIFI_BREATHING, 2000, 26);
  assertBrightness(StatusLedPattern::WIFI_BREATHING, 3000, 179);
}

void testOtaBoundaries() {
  assertBrightness(StatusLedPattern::OTA_UPDATING, 0, 255);
  assertBrightness(StatusLedPattern::OTA_UPDATING, 99, 255);
  assertBrightness(StatusLedPattern::OTA_UPDATING, 100, 0);
  assertBrightness(StatusLedPattern::OTA_UPDATING, 199, 0);
  assertBrightness(StatusLedPattern::OTA_UPDATING, 200, 255);
}

void testTankLowBoundaries() {
  assertBrightness(StatusLedPattern::TANK_LOW, 0, 255);
  assertBrightness(StatusLedPattern::TANK_LOW, 499, 255);
  assertBrightness(StatusLedPattern::TANK_LOW, 500, 0);
  assertBrightness(StatusLedPattern::TANK_LOW, 999, 0);
  assertBrightness(StatusLedPattern::TANK_LOW, 1000, 255);
}

void testWateringBoundaries() {
  assertBrightness(StatusLedPattern::WATERING, 0, 255);
  assertBrightness(StatusLedPattern::WATERING, 99, 255);
  assertBrightness(StatusLedPattern::WATERING, 100, 0);
  assertBrightness(StatusLedPattern::WATERING, 199, 0);
  assertBrightness(StatusLedPattern::WATERING, 200, 255);
  assertBrightness(StatusLedPattern::WATERING, 299, 255);
  assertBrightness(StatusLedPattern::WATERING, 300, 0);
  assertBrightness(StatusLedPattern::WATERING, 399, 0);
  assertBrightness(StatusLedPattern::WATERING, 400, 255);
  assertBrightness(StatusLedPattern::WATERING, 499, 255);
  assertBrightness(StatusLedPattern::WATERING, 500, 0);
  assertBrightness(StatusLedPattern::WATERING, 2999, 0);
  assertBrightness(StatusLedPattern::WATERING, 3000, 255);
}

void testSyncBoundaries() {
  assertBrightness(StatusLedPattern::SYNCING, 0, 255);
  assertBrightness(StatusLedPattern::SYNCING, 299, 255);
  assertBrightness(StatusLedPattern::SYNCING, 300, 0);
  assertBrightness(StatusLedPattern::SYNCING, 2999, 0);
  assertBrightness(StatusLedPattern::SYNCING, 3000, 255);
}

void testConnectedFlashBoundaries() {
  assertBrightness(StatusLedPattern::WIFI_CONNECTED, 0, 255);
  assertBrightness(StatusLedPattern::WIFI_CONNECTED, 249, 255);
  assertBrightness(StatusLedPattern::WIFI_CONNECTED, 250, 0);
}

void testConnectedTransitionProducesOneFlash() {
  StatusLedConnectionState state{};
  TEST_ASSERT_FALSE(statusLedUpdateConnectionFlash(state, false, 0));
  TEST_ASSERT_TRUE(statusLedUpdateConnectionFlash(state, true, 100));
  TEST_ASSERT_TRUE(statusLedUpdateConnectionFlash(state, true, 349));
  TEST_ASSERT_FALSE(statusLedUpdateConnectionFlash(state, true, 350));
  TEST_ASSERT_FALSE(statusLedUpdateConnectionFlash(state, true, 500));
  TEST_ASSERT_FALSE(statusLedUpdateConnectionFlash(state, false, 600));
  TEST_ASSERT_TRUE(statusLedUpdateConnectionFlash(state, true, 700));
}

void testPatternChangeRestartsPhase() {
  StatusLedPatternState state{};
  TEST_ASSERT_EQUAL_UINT32(
      0, statusLedUpdatePatternPhase(
             state, StatusLedPattern::OTA_UPDATING, 100));
  TEST_ASSERT_EQUAL_UINT32(
      75, statusLedUpdatePatternPhase(
              state, StatusLedPattern::OTA_UPDATING, 175));
  TEST_ASSERT_EQUAL_UINT32(
      0, statusLedUpdatePatternPhase(state, StatusLedPattern::TANK_LOW, 200));
  TEST_ASSERT_EQUAL_UINT32(
      40, statusLedUpdatePatternPhase(state, StatusLedPattern::TANK_LOW, 240));
}

void testPriorityAndReadiness() {
  StatusLedInputs inputs{};
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(StatusLedPattern::WIFI_BREATHING),
      static_cast<uint8_t>(statusLedSelectPattern(inputs)));

  inputs.tankLow = true;
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(StatusLedPattern::WIFI_BREATHING),
      static_cast<uint8_t>(statusLedSelectPattern(inputs)));

  inputs.tankSensorReady = true;
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(StatusLedPattern::TANK_LOW),
      static_cast<uint8_t>(statusLedSelectPattern(inputs)));

  inputs.otaActive = true;
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(StatusLedPattern::OTA_UPDATING),
      static_cast<uint8_t>(statusLedSelectPattern(inputs)));

  inputs.otaActive = false;
  inputs.tankLow = false;
  inputs.wifiConnected = true;
  inputs.wifiJustConnected = true;
  inputs.watering = true;
  inputs.syncing = true;
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(StatusLedPattern::WIFI_CONNECTED),
      static_cast<uint8_t>(statusLedSelectPattern(inputs)));

  inputs.wifiJustConnected = false;
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(StatusLedPattern::WATERING),
      static_cast<uint8_t>(statusLedSelectPattern(inputs)));

  inputs.watering = false;
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(StatusLedPattern::SYNCING),
      static_cast<uint8_t>(statusLedSelectPattern(inputs)));

  inputs.syncing = false;
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(StatusLedPattern::OFF),
      static_cast<uint8_t>(statusLedSelectPattern(inputs)));
}

}  // namespace

void setup() {
  delay(2000);
  UNITY_BEGIN();
  RUN_TEST(testWifiBreathingBoundaries);
  RUN_TEST(testOtaBoundaries);
  RUN_TEST(testTankLowBoundaries);
  RUN_TEST(testWateringBoundaries);
  RUN_TEST(testSyncBoundaries);
  RUN_TEST(testConnectedFlashBoundaries);
  RUN_TEST(testConnectedTransitionProducesOneFlash);
  RUN_TEST(testPatternChangeRestartsPhase);
  RUN_TEST(testPriorityAndReadiness);
  UNITY_END();
}

void loop() {}
