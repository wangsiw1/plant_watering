#include <Arduino.h>
#include <unity.h>

#include "AutoRecovery.h"

namespace {

void testOnlyCrashAndWatchdogReasonsAreEligible() {
  const esp_reset_reason_t eligible[] = {
      ESP_RST_PANIC,
      ESP_RST_INT_WDT,
      ESP_RST_TASK_WDT,
      ESP_RST_WDT,
  };
  for (esp_reset_reason_t reason : eligible) {
    TEST_ASSERT_TRUE(autoRecoveryResetIsEligible(reason));
  }

  const esp_reset_reason_t ineligible[] = {
      ESP_RST_UNKNOWN,
      ESP_RST_POWERON,
      ESP_RST_EXT,
      ESP_RST_SW,
      ESP_RST_DEEPSLEEP,
      ESP_RST_BROWNOUT,
      ESP_RST_SDIO,
  };
  for (esp_reset_reason_t reason : ineligible) {
    TEST_ASSERT_FALSE(autoRecoveryResetIsEligible(reason));
  }
}

void testRecordValidation() {
  AutoRecoveryRecord armed = autoRecoveryMakeRecord(true);
  TEST_ASSERT_TRUE(autoRecoveryRecordIsValid(armed));
  TEST_ASSERT_EQUAL_UINT32(1, armed.armed);

  AutoRecoveryRecord disarmed = autoRecoveryMakeRecord(false);
  TEST_ASSERT_TRUE(autoRecoveryRecordIsValid(disarmed));
  TEST_ASSERT_EQUAL_UINT32(0, disarmed.armed);

  armed.magic ^= 1u;
  TEST_ASSERT_FALSE(autoRecoveryRecordIsValid(armed));

  armed = autoRecoveryMakeRecord(true);
  armed.version += 1u;
  TEST_ASSERT_FALSE(autoRecoveryRecordIsValid(armed));

  armed = autoRecoveryMakeRecord(true);
  armed.armed = 2u;
  armed.check = autoRecoveryRecordCheck(armed);
  TEST_ASSERT_FALSE(autoRecoveryRecordIsValid(armed));

  armed = autoRecoveryMakeRecord(true);
  armed.check ^= 1u;
  TEST_ASSERT_FALSE(autoRecoveryRecordIsValid(armed));
}

void testResumeRequiresEligibleResetAndArmedValidRecord() {
  AutoRecoveryRecord armed = autoRecoveryMakeRecord(true);
  AutoRecoveryRecord disarmed = autoRecoveryMakeRecord(false);

  TEST_ASSERT_TRUE(autoRecoveryShouldResume(ESP_RST_PANIC, armed));
  TEST_ASSERT_FALSE(autoRecoveryShouldResume(ESP_RST_POWERON, armed));
  TEST_ASSERT_FALSE(autoRecoveryShouldResume(ESP_RST_PANIC, disarmed));

  armed.check ^= 1u;
  TEST_ASSERT_FALSE(autoRecoveryShouldResume(ESP_RST_TASK_WDT, armed));
}

}  // namespace

void setup() {
  delay(2000);
  UNITY_BEGIN();
  RUN_TEST(testOnlyCrashAndWatchdogReasonsAreEligible);
  RUN_TEST(testRecordValidation);
  RUN_TEST(testResumeRequiresEligibleResetAndArmedValidRecord);
  UNITY_END();
}

void loop() {}
