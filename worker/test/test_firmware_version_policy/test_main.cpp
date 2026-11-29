#include <Arduino.h>
#include <unity.h>

#include "FirmwareVersionPolicy.h"

namespace {

void testFirmwareVersionPolicy() {
  constexpr uint32_t current = 4;
  constexpr uint32_t minimum = 2;
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(FirmwareVersionDecision::BELOW_MINIMUM),
      static_cast<uint8_t>(firmwareVersionDecision(current, 1, minimum)));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(FirmwareVersionDecision::ALLOW),
      static_cast<uint8_t>(firmwareVersionDecision(current, 2, minimum)));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(FirmwareVersionDecision::ALLOW),
      static_cast<uint8_t>(firmwareVersionDecision(current, 3, minimum)));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(FirmwareVersionDecision::ALREADY_INSTALLED),
      static_cast<uint8_t>(firmwareVersionDecision(current, 4, minimum)));
  TEST_ASSERT_EQUAL_UINT8(
      static_cast<uint8_t>(FirmwareVersionDecision::ALLOW),
      static_cast<uint8_t>(firmwareVersionDecision(current, 5, minimum)));
}

}  // namespace

void setup() {
  delay(2000);
  UNITY_BEGIN();
  RUN_TEST(testFirmwareVersionPolicy);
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
