#pragma once

#include <stdint.h>

void workerOtaServiceBegin();
struct BtMessageId;
void workerOtaOpenWindow(const uint8_t allowedMainMac[6], const BtMessageId& requestId,
                         uint32_t windowMs);
bool workerOtaRadioInUse();
bool workerOtaIsActive();
void workerOtaServiceLoop();

