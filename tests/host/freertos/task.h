#pragma once
#include "FreeRTOS.h"
void vTaskDelay(TickType_t ticks);
int xTaskCreate(void (*task)(void*), const char*, unsigned, void*, unsigned, void*);
