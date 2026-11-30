#pragma once

#include "BluetoothTransmitGuard.h"
#include <stdint.h>

class AutomaticCommand final : public BtTransmitGuard {
 public:
  AutomaticCommand(uint32_t generation, uint8_t commandType);
  bool current() const override;
  bool tryStart(const std::function<bool()>& startRadio) const override;

 private:
  uint32_t generation_;
  bool requiresPump_;
};

bool initializeAutomaticCommandGate();
// Called after disarming the pump, before acknowledging Auto Off to its caller.
void waitForAutomaticCommandStart();
