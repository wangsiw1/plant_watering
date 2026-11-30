#pragma once

#include "BluetoothMessageId.h"
#include <stddef.h>

namespace WorkerCommands {

bool begin();
void receive(const uint8_t sourceMac[6], const BtMessageId& id,
             const uint8_t* body, size_t length);

// Pairing and command admission share one lock so an active command keeps its peer.
bool restorePairing(uint8_t controllerMac[6]);
bool copyPairedController(uint8_t controllerMac[6]);
void expireIdlePairing();

}  // namespace WorkerCommands
