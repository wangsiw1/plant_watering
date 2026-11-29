#include <unity.h>
#include "Battery.h"
#include "Sensor.h"
#include "Valve.h"
#include "esp_mac.h"
#include "esp_timer.h"

namespace {
int64_t nowUs;
int batteryAdcMv;
unsigned batteryReads;
uint8_t channel;

void snapshotUsesPreviousBatteryDuringValveRecovery() {
  valveBegin();
  battBegin();
  sensorBegin();
  batteryAdcMv = 2400;
  readWorkerSensors();
  WorkerSensorSnapshot initial{};
  TEST_ASSERT_TRUE(getWorkerSensorSnapshot(initial));
  TEST_ASSERT_UINT16_WITHIN(1, 4000, initial.batteryMv);
  TEST_ASSERT_EQUAL_UINT(10, batteryReads);
  for (int pot = 0; pot < WORKER_POT_COUNT; ++pot) {
    TEST_ASSERT_EQUAL_UINT16(1800 + pot * 100, initial.soils[pot]);
  }

  valveSetMask(4);
  batteryAdcMv = 2500;
  readWorkerSensors();
  TEST_ASSERT_EQUAL_UINT(10, batteryReads);
  const int64_t closingUs = nowUs;
  valveSetMask(0);
  nowUs = closingUs + 4999999;
  TEST_ASSERT_FALSE(valveBeginBatterySampling());
  WorkerSensorSnapshot blocked{};
  TEST_ASSERT_TRUE(getWorkerSensorSnapshot(blocked));
  TEST_ASSERT_EQUAL_UINT16(initial.batteryMv, blocked.batteryMv);

  nowUs = closingUs + 5000000;
  readWorkerSensors();
  TEST_ASSERT_EQUAL_UINT(20, batteryReads);
  WorkerSensorSnapshot recovered{};
  TEST_ASSERT_TRUE(getWorkerSensorSnapshot(recovered));
  TEST_ASSERT_UINT16_WITHIN(1, 4166, recovered.batteryMv);
}
}

void pinMode(int, int) {}
void analogSetPinAttenuation(int, int) {}
int analogRead(int) { return 0; }
void shiftOut(int, int, int, uint8_t) {}
void digitalWrite(int pin, int value) {
  const int selects[] = {MUX_SEL_PIN0, MUX_SEL_PIN1, MUX_SEL_PIN2};
  for (unsigned bit = 0; bit < 3; ++bit) {
    if (pin == selects[bit]) channel = (channel & ~(1u << bit)) | (value << bit);
  }
}
int analogReadMilliVolts(int pin) {
  if (pin == BATT_ADC_PIN) {
    ++batteryReads;
    return batteryAdcMv;
  }
  return pin == MUX_ADC_PIN ? 1800 + channel * 100 : 0;
}
void esp_read_mac(uint8_t mac[6], esp_mac_type_t) { std::fill_n(mac, 6, 0); }
int64_t esp_timer_get_time() { return nowUs; }
void vTaskDelay(TickType_t ticks) { nowUs += ticks * 1000LL; }

void setup() {
  UNITY_BEGIN();
  RUN_TEST(snapshotUsesPreviousBatteryDuringValveRecovery);
  UNITY_END();
}
