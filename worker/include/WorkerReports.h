#pragma once

#include "BluetoothMessageId.h"

namespace WorkerReports {

void advertiseStatus(const uint8_t targetMac[6]);
// Returns true once a status snapshot is available for this request and its retries.
bool replyToProbe(const uint8_t targetMac[6], const BtMessageId& requestId);
void sendWaterDone(const uint8_t targetMac[6], const BtMessageId& requestId, uint16_t potMask);

}  // namespace WorkerReports
