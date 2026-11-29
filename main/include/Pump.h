#pragma once

#include <stdint.h>

bool pumpBegin();
bool startManualPump(uint8_t timeoutSeconds);
void stopPump();
bool startAutomaticPump(uint32_t generation);
void stopAutomaticPump(uint32_t generation);
bool automaticPumpRunning(uint32_t generation);
bool automaticModeCurrent(uint32_t generation);

// Serializes the start of a radio advertisement with confirmation of Auto Off.
void lockAutomaticTransmitStart();
void unlockAutomaticTransmitStart();
