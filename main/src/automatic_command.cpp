#include "AutomaticCommand.h"

#include "BluetoothProtocol.h"
#include "Pump.h"
#include "WateringManager.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace {
SemaphoreHandle_t startMutex = nullptr;

class StartLock {
 public:
  StartLock() { xSemaphoreTake(startMutex, portMAX_DELAY); }
  ~StartLock() { xSemaphoreGive(startMutex); }
  StartLock(const StartLock&) = delete;
  StartLock& operator=(const StartLock&) = delete;
};
}  // namespace

bool initializeAutomaticCommandGate() {
  if (!startMutex) startMutex = xSemaphoreCreateMutex();
  return startMutex != nullptr;
}

AutomaticCommand::AutomaticCommand(uint32_t generation, uint8_t commandType)
    : generation_(generation), requiresPump_(commandType == BT_TLV::TYPE_CMD_WATER) {}

bool AutomaticCommand::current() const {
  return requiresPump_ ? automaticPumpRunning(generation_) : automaticModeCurrent(generation_);
}

bool AutomaticCommand::tryStart(const std::function<bool()>& startRadio) const {
  if (!startMutex) return false;
  StartLock lock;
  // A closing window prevents a new start. A command already on air may finish.
  if (requiresPump_ && !wateringWindowOpenNow()) return false;
  return current() && startRadio();
}

void waitForAutomaticCommandStart() {
  // An in-flight start can finish while the pump is being stopped. Wait only
  // for that start call, never the advertising interval or an acknowledgement.
  StartLock lock;
}
