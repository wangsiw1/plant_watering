#pragma once
#include <Arduino.h>

void pumpBegin();
void pumpOn();
void pumpOff();
bool pumpIsOn();
bool ensureManualPumpResources();
bool manualPumpIsActive();
bool startManualPump(uint8_t timeoutSeconds);
void stopManualPump();
