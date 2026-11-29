#include <unity.h>
#include "Battery.h"
#include "Sensor.h"
#include "Valve.h"
#include "driver/gpio.h"
#include "esp_mac.h"
#include "esp_timer.h"

namespace {
int64_t nowUs;
int batteryAdcMv;
unsigned batteryReads;
unsigned soilReads;
uint8_t channel;
uint32_t pinLevels[32];
uint8_t shiftedMask;
uint8_t latchedMask;
unsigned latchWrites;

void bootLatchesZeroBeforeSampling() {
  pinLevels[SHIFT_DATA_PIN] = HIGH;
  pinLevels[SHIFT_CLOCK_PIN] = HIGH;
  pinLevels[SHIFT_LATCH_PIN] = HIGH;
  shiftedMask = latchedMask = 0xFF;
  valveBegin();
  TEST_ASSERT_EQUAL_UINT8(0, latchedMask);
  TEST_ASSERT_EQUAL_UINT(1, latchWrites);
  TEST_ASSERT_FALSE(valveIsShuttingDown());
}

void snapshotUsesPreviousBatteryDuringValveRecovery() {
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

  TEST_ASSERT_TRUE(valveSetMask(4));
  TEST_ASSERT_EQUAL_UINT8(4, latchedMask);
  batteryAdcMv = 2500;
  readWorkerSensors();
  TEST_ASSERT_EQUAL_UINT(10, batteryReads);
  valveSetMask(0);
  const int64_t closingUs = nowUs;
  nowUs = closingUs + 4999999;
  TEST_ASSERT_FALSE(static_cast<bool>(ValveBatterySampling{}));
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

void lowBatteryReleasesSamplingLockAndLatchesValvesOff() {
  batteryAdcMv = 1900;
  const unsigned previousSoilReads = soilReads;
  TEST_ASSERT_TRUE(readWorkerSensors() == BatteryStatus::ShutdownRequired);
  TEST_ASSERT_EQUAL_UINT(previousSoilReads, soilReads);
  TEST_ASSERT_TRUE(valveIsShuttingDown());
  TEST_ASSERT_FALSE(valveSetMask(1));
  valveOn(2);
  TEST_ASSERT_FALSE(static_cast<bool>(ValveBatterySampling{}));
  TEST_ASSERT_EQUAL_UINT8(0, latchedMask);
  TEST_ASSERT_EQUAL_UINT(LOW, pinLevels[SHUTDOWN_PIN]);
  battRequestPowerOff();
  TEST_ASSERT_EQUAL_UINT(HIGH, pinLevels[SHUTDOWN_PIN]);
}
}

void pinMode(int, int) {}
void analogSetPinAttenuation(int, int) {}
int analogRead(int) { return 0; }
void digitalWrite(int pin, int value) {
  pinLevels[pin] = value;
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
  if (pin != MUX_ADC_PIN) return 0;
  ++soilReads;
  return 1800 + channel * 100;
}
esp_err_t gpio_config(const gpio_config_t* config) {
  TEST_ASSERT_EQUAL_INT(GPIO_MODE_OUTPUT, config->mode);
  for (const int pin : {SHIFT_DATA_PIN, SHIFT_CLOCK_PIN, SHIFT_LATCH_PIN}) {
    TEST_ASSERT_TRUE(config->pin_bit_mask & (1ULL << pin));
    TEST_ASSERT_EQUAL_UINT(LOW, pinLevels[pin]);
  }
  return ESP_OK;
}
esp_err_t gpio_set_level(gpio_num_t pin, uint32_t level) {
  if (level == HIGH && pinLevels[pin] == LOW) {
    if (pin == SHIFT_CLOCK_PIN) shiftedMask = (shiftedMask << 1) | pinLevels[SHIFT_DATA_PIN];
    if (pin == SHIFT_LATCH_PIN) {
      latchedMask = shiftedMask;
      ++latchWrites;
    }
  }
  pinLevels[pin] = level;
  return ESP_OK;
}
void esp_rom_delay_us(uint32_t us) { nowUs += us; }
void esp_read_mac(uint8_t mac[6], esp_mac_type_t) { std::fill_n(mac, 6, 0); }
int64_t esp_timer_get_time() { return nowUs; }
void vTaskDelay(TickType_t ticks) { nowUs += ticks * 1000LL; }

void setup() {
  UNITY_BEGIN();
  RUN_TEST(bootLatchesZeroBeforeSampling);
  RUN_TEST(snapshotUsesPreviousBatteryDuringValveRecovery);
  RUN_TEST(lowBatteryReleasesSamplingLockAndLatchesValvesOff);
  UNITY_END();
}
