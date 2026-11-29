#pragma once
#include <Arduino.h>
#include "Utility.h"

void battBegin();
enum class BatteryStatus { Continue, ShutdownRequired };
BatteryStatus readBattLevel();
void battRequestPowerOff();
uint8_t getBattLevel();
uint16_t getBattMv();
