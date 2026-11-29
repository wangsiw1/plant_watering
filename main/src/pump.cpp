#include "Pump.h"
#include "AutoRecovery.h"
#include "HardwareConfig.h"
#include "Sensor.h"
#include "config.h"
#include "esp_timer.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace {
enum class Action { ManualStart, AutoStart, AutoStop, Stop, EnableAuto, DisableAuto };
struct Request {
  Action action;
  uint32_t argument;
  SemaphoreHandle_t done;
  bool accepted;
};

QueueHandle_t requests = nullptr;
SemaphoreHandle_t transmitStart = nullptr;
bool ownerReady = false;
portMUX_TYPE runtimeMux = portMUX_INITIALIZER_UNLOCKED;
RuntimeSnapshot runtime{READY, false, 0, 0, 1, PumpMode::Off};
int64_t manualDeadlineUs = 0;

// Called only by the pump owner. Publish the output and mode transition together.
bool apply(Action action, uint32_t arg) {
  RuntimeSnapshot before{};
  getRuntimeSnapshot(before);
  PumpMode next = PumpMode::Off;
  bool changeMode = false;
  switch (action) {
    case Action::ManualStart:
      if (before.autoEnabled || arg == 0 || !isTankSafe()) return false;
      next = PumpMode::Manual;
      break;
    case Action::AutoStart:
      if (!before.autoEnabled || arg != before.modeGeneration || !isTankSafe()) return false;
      next = PumpMode::Automatic;
      break;
    case Action::AutoStop:
      if (before.pump != PumpMode::Automatic || arg != before.modeGeneration) return false;
      break;
    case Action::EnableAuto:
    case Action::DisableAuto:
      if (before.autoEnabled == (action == Action::EnableAuto)) return true;
      changeMode = true;
      if (action == Action::DisableAuto) autoRecoverySetArmed(false);
      break;
    case Action::Stop:
      break;
  }
  manualDeadlineUs = next == PumpMode::Manual
      ? esp_timer_get_time() + static_cast<int64_t>(arg) * 1000000 : 0;
  if (before.pump != next) digitalWrite(PUMP_PIN, next == PumpMode::Off ? LOW : HIGH);
  portENTER_CRITICAL(&runtimeMux);
  runtime.pump = next;
  if (changeMode) {
    if (++runtime.modeGeneration == 0) ++runtime.modeGeneration;
    runtime.autoEnabled = action == Action::EnableAuto;
    runtime.state = READY;
    runtime.lastDataSyncUs = runtime.nextDataSyncUs = 0;
  }
  portEXIT_CRITICAL(&runtimeMux);
  if (changeMode && action == Action::EnableAuto) autoRecoverySetArmed(true);
  return true;
}

void TaskWatering(void*) {
  for (;;) {
    TickType_t wait = portMAX_DELAY;
    if (manualDeadlineUs) {
      int64_t remaining = manualDeadlineUs - esp_timer_get_time();
      if (remaining <= 0) {
        apply(Action::Stop, 0);
        continue;
      }
      wait = pdMS_TO_TICKS(static_cast<uint32_t>((remaining + 999) / 1000));
      if (!wait) wait = 1;
    }
    Request* request;
    if (xQueueReceive(requests, &request, wait) == pdTRUE) {
      request->accepted = apply(request->action, request->argument);
      xSemaphoreGive(request->done);
    }
  }
}

bool submit(Action action, uint32_t argument = 0) {
  if (!ownerReady) return false;
  StaticSemaphore_t done;
  Request request{action, argument, xSemaphoreCreateBinaryStatic(&done), false};
  Request* pending = &request;
  // Each producer waits for its own reply before submitting another request.
  if (xQueueSend(requests, &pending, portMAX_DELAY) != pdTRUE) return false;
  xSemaphoreTake(request.done, portMAX_DELAY);
  return request.accepted;
}
}

bool pumpBegin() {
  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(PUMP_PIN, LOW);
  requests = xQueueCreate(4, sizeof(Request*));
  transmitStart = xSemaphoreCreateMutex();
  ownerReady = requests && transmitStart &&
      xTaskCreate(TaskWatering, "pumpControl", 2048, nullptr, 4, nullptr) == pdPASS;
  return ownerReady;
}

void getRuntimeSnapshot(RuntimeSnapshot& out) {
  portENTER_CRITICAL(&runtimeMux);
  out = runtime;
  portEXIT_CRITICAL(&runtimeMux);
}

bool getAutoEnabled() {
  RuntimeSnapshot snapshot{};
  getRuntimeSnapshot(snapshot);
  return snapshot.autoEnabled;
}

bool setAutoEnabled(bool enabled) {
  if (!submit(enabled ? Action::EnableAuto : Action::DisableAuto)) return false;
  if (!enabled) {
    // A sender already inside start() may have put a packet on air. Fence that
    // start after the pump is off, without ever making the pump task wait on BLE.
    lockAutomaticTransmitStart();
    unlockAutomaticTransmitStart();
  }
  return true;
}

void setRuntimeState(State state, uint32_t generation) {
  portENTER_CRITICAL(&runtimeMux);
  if (!generation || runtime.modeGeneration == generation) runtime.state = state;
  portEXIT_CRITICAL(&runtimeMux);
}

void setDataSyncRuntime(int64_t last, int64_t next, uint32_t generation) {
  portENTER_CRITICAL(&runtimeMux);
  if (runtime.modeGeneration == generation) {
    runtime.lastDataSyncUs = last;
    runtime.nextDataSyncUs = next;
  }
  portEXIT_CRITICAL(&runtimeMux);
}

bool automaticModeCurrent(uint32_t generation) {
  RuntimeSnapshot snapshot{};
  getRuntimeSnapshot(snapshot);
  return snapshot.autoEnabled && snapshot.modeGeneration == generation;
}

bool automaticPumpRunning(uint32_t generation) {
  RuntimeSnapshot snapshot{};
  getRuntimeSnapshot(snapshot);
  return snapshot.autoEnabled && snapshot.modeGeneration == generation &&
         snapshot.pump == PumpMode::Automatic;
}

bool startManualPump(uint8_t seconds) { return submit(Action::ManualStart, seconds); }
void stopPump() { submit(Action::Stop); }
bool startAutomaticPump(uint32_t generation) { return submit(Action::AutoStart, generation); }
void stopAutomaticPump(uint32_t generation) { submit(Action::AutoStop, generation); }
void lockAutomaticTransmitStart() { xSemaphoreTake(transmitStart, portMAX_DELAY); }
void unlockAutomaticTransmitStart() { xSemaphoreGive(transmitStart); }
