#pragma once
#include "FreeRTOS.h"
struct HostTimer;
using TimerHandle_t = HostTimer*;
constexpr int pdFALSE = 0;
TimerHandle_t xTimerCreate(const char*, TickType_t, int, void*, void (*callback)(TimerHandle_t));
int xTimerChangePeriod(TimerHandle_t timer, TickType_t period, TickType_t wait);
int xTimerStop(TimerHandle_t timer, TickType_t wait);
