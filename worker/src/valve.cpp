#include "Valve.h"
#include "HardwareConfig.h"

#include <atomic>
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/semphr.h"

namespace {
constexpr int64_t BATTERY_RECOVERY_US = 5000000LL;
constexpr uint16_t VALVE_MASK_ALL = (1u << WORKER_POT_COUNT) - 1u;

uint16_t gValveState = 0;
int64_t gBatteryBlockedUntilUs = 0;
SemaphoreHandle_t gValveBatteryMutex = nullptr;
std::atomic<bool> gShuttingDown{false};

#if WORKER_POT_COUNT == 1
constexpr auto VALVE_GPIO = static_cast<gpio_num_t>(VALVE_PIN);
constexpr gpio_num_t VALVE_GPIOS[] = {VALVE_GPIO};

void writeValveOutputs(uint16_t mask) {
  gpio_set_level(VALVE_GPIO, mask != 0);
}
#else
constexpr auto DATA_GPIO = static_cast<gpio_num_t>(SHIFT_DATA_PIN);
constexpr auto CLOCK_GPIO = static_cast<gpio_num_t>(SHIFT_CLOCK_PIN);
constexpr auto LATCH_GPIO = static_cast<gpio_num_t>(SHIFT_LATCH_PIN);
constexpr gpio_num_t VALVE_GPIOS[] = {DATA_GPIO, CLOCK_GPIO, LATCH_GPIO};

void writeValveOutputs(uint16_t mask) {
  // Shift the highest bit of the farthest register first, then latch together.
  for (int bit = SHIFT_REG_CHIPS * 8 - 1; bit >= 0; --bit) {
    gpio_set_level(DATA_GPIO, (mask >> bit) & 1u);
    esp_rom_delay_us(1);
    gpio_set_level(CLOCK_GPIO, 1);
    esp_rom_delay_us(1);
    gpio_set_level(CLOCK_GPIO, 0);
  }
  gpio_set_level(LATCH_GPIO, 1);
  esp_rom_delay_us(1);
  gpio_set_level(LATCH_GPIO, 0);
}
#endif

bool applyValveMaskLocked(uint16_t mask) {
  if (gShuttingDown.load()) return false;
  writeValveOutputs(mask);
  if (gValveState != 0 && mask == 0) {
    gBatteryBlockedUntilUs = esp_timer_get_time() + BATTERY_RECOVERY_US;
  }
  gValveState = mask;
  return true;
}

void updateValveBit(uint8_t index, bool enabled) {
  if (WORKER_POT_COUNT == 1) index = 0;
  if (index >= WORKER_POT_COUNT) return;
  const uint16_t flag = 1u << index;
  xSemaphoreTake(gValveBatteryMutex, portMAX_DELAY);
  const uint16_t mask = enabled ? gValveState | flag : gValveState & ~flag;
  applyValveMaskLocked(mask);
  xSemaphoreGive(gValveBatteryMutex);
}
}  // namespace

void valveBegin() {
  gpio_config_t config{};
  for (gpio_num_t pin : VALVE_GPIOS) {
    // Preload low before handing the pin over to GPIO output.
    ESP_ERROR_CHECK(gpio_set_level(pin, 0));
    config.pin_bit_mask |= 1ULL << pin;
  }
  config.mode = GPIO_MODE_OUTPUT;
  ESP_ERROR_CHECK(gpio_config(&config));
  writeValveOutputs(0);

  gValveBatteryMutex = xSemaphoreCreateMutex();
  ESP_ERROR_CHECK(gValveBatteryMutex ? ESP_OK : ESP_ERR_NO_MEM);
}

void valveOn(uint8_t idx) { updateValveBit(idx, true); }
void valveOff(uint8_t idx) { updateValveBit(idx, false); }

bool valveSetMask(uint16_t mask) {
  xSemaphoreTake(gValveBatteryMutex, portMAX_DELAY);
  const bool applied = applyValveMaskLocked(mask & VALVE_MASK_ALL);
  xSemaphoreGive(gValveBatteryMutex);
  return applied;
}

bool valveIsShuttingDown() { return gShuttingDown.load(); }

ValveBatterySampling::ValveBatterySampling() {
  xSemaphoreTake(gValveBatteryMutex, portMAX_DELAY);
  held_ = !gShuttingDown.load() && gValveState == 0 &&
          esp_timer_get_time() >= gBatteryBlockedUntilUs;
  if (!held_) xSemaphoreGive(gValveBatteryMutex);
}

ValveBatterySampling::~ValveBatterySampling() {
  if (held_) xSemaphoreGive(gValveBatteryMutex);
}

void ValveBatterySampling::latchShutdown() {
  if (!held_) return;
  // Block new valve operations before releasing the reservation to any waiters.
  gShuttingDown.store(true);
  writeValveOutputs(0);
}
