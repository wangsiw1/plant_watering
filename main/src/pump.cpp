#include "Pump.h"
#include <Arduino.h>
#include "HardwareConfig.h"
#include "Utility.h"
#include "Sensor.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"

namespace {
volatile bool gPumpActive = false;
}

void pumpBegin() {
  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(PUMP_PIN, LOW);
  gPumpActive = false;
}

void pumpOn() {
  LOG("Pump on");
  digitalWrite(PUMP_PIN, HIGH);
  gPumpActive = true;
}

void pumpOff() {
  LOG("Pump off");
  digitalWrite(PUMP_PIN, LOW);
  gPumpActive = false;
}

bool pumpIsOn() {
  return gPumpActive;
}

// One-shot timer used to turn the pump off without allocating a task.
static TimerHandle_t sPumpOffTimer = nullptr;
static SemaphoreHandle_t sManualPumpMutex = nullptr;
static bool sManualPumpActive = false;
static int64_t sManualPumpDeadlineUs = 0;
constexpr uint32_t MANUAL_PUMP_TANK_CHECK_MS = 100;

static void pumpOffTimerCallback(TimerHandle_t xTimer) {
  if (!sManualPumpMutex) return;
  xSemaphoreTake(sManualPumpMutex, portMAX_DELAY);
  if (!sManualPumpActive) {
    xSemaphoreGive(sManualPumpMutex);
    return;
  }

  if (!isTankSafe()) {
    int tankLevel = getTankLevel();
    bool tankReady = tankSensorIsReady();
    sManualPumpActive = false;
    sManualPumpDeadlineUs = 0;
    pumpOff();
    xSemaphoreGive(sManualPumpMutex);
    LOG("Manual pump safety stop reason=tank_unsafe tank_ready=%u tank_mv=%d",
        tankReady ? 1u : 0u, tankLevel);
    return;
  }

  int64_t nowUs = esp_timer_get_time();
  if (nowUs < sManualPumpDeadlineUs) {
    uint32_t remainingMs = static_cast<uint32_t>(
        (sManualPumpDeadlineUs - nowUs + 999) / 1000);
    uint32_t nextCheckMs = min(remainingMs, MANUAL_PUMP_TANK_CHECK_MS);
    TickType_t remainingTicks = pdMS_TO_TICKS(nextCheckMs);
    if (remainingTicks == 0) remainingTicks = 1;
    if (xTimerChangePeriod(xTimer, remainingTicks, 0) == pdPASS) {
      xSemaphoreGive(sManualPumpMutex);
      return;
    }
  }

  sManualPumpActive = false;
  sManualPumpDeadlineUs = 0;
  pumpOff();
  xSemaphoreGive(sManualPumpMutex);
}

bool ensureManualPumpResources() {
  if (!sManualPumpMutex) sManualPumpMutex = xSemaphoreCreateMutex();
  if (!sManualPumpMutex) return false;
  if (!sPumpOffTimer) {
    sPumpOffTimer = xTimerCreate("pumpOff", pdMS_TO_TICKS(10000), pdFALSE,
                                nullptr, pumpOffTimerCallback);
  }
  return sPumpOffTimer != nullptr;
}

bool manualPumpIsActive() {
  if (!sManualPumpMutex) return false;
  xSemaphoreTake(sManualPumpMutex, portMAX_DELAY);
  bool active = sManualPumpActive;
  xSemaphoreGive(sManualPumpMutex);
  return active;
}

void stopManualPump() {
  if (!sManualPumpMutex) return;
  xSemaphoreTake(sManualPumpMutex, portMAX_DELAY);
  bool wasActive = sManualPumpActive;
  sManualPumpActive = false;
  sManualPumpDeadlineUs = 0;
  if (wasActive) pumpOff();
  xSemaphoreGive(sManualPumpMutex);
  if (sPumpOffTimer) xTimerStop(sPumpOffTimer, 0);
}

bool startManualPump(uint8_t timeoutSeconds) {
  if (!isTankSafe()) return false;
  if (!ensureManualPumpResources()) return false;
  TickType_t firstCheckTicks = pdMS_TO_TICKS(MANUAL_PUMP_TANK_CHECK_MS);
  if (firstCheckTicks == 0) firstCheckTicks = 1;

  xSemaphoreTake(sManualPumpMutex, portMAX_DELAY);
  if (!isTankSafe()) {
    xSemaphoreGive(sManualPumpMutex);
    return false;
  }
  sManualPumpDeadlineUs =
      esp_timer_get_time() + static_cast<int64_t>(timeoutSeconds) * 1000000LL;
  if (xTimerChangePeriod(sPumpOffTimer, firstCheckTicks, 0) != pdPASS) {
    sManualPumpDeadlineUs = 0;
    sManualPumpActive = false;
    pumpOff();
    xSemaphoreGive(sManualPumpMutex);
    return false;
  }
  sManualPumpActive = true;
  pumpOn();
  xSemaphoreGive(sManualPumpMutex);
  return true;
}
