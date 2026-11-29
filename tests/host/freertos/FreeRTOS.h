#pragma once
#include <stdint.h>

using UBaseType_t = unsigned;
using TickType_t = uint32_t;
using portMUX_TYPE = int;
constexpr int portMUX_INITIALIZER_UNLOCKED = 0;
constexpr int pdTRUE = 1;
constexpr int pdPASS = 1;
constexpr TickType_t portMAX_DELAY = UINT32_MAX;
inline void portENTER_CRITICAL(portMUX_TYPE*) {}
inline void portEXIT_CRITICAL(portMUX_TYPE*) {}
inline TickType_t pdMS_TO_TICKS(uint32_t ms) { return ms; }
#define RTC_DATA_ATTR
