#pragma once
#include "FreeRTOS.h"
void vTaskDelay(TickType_t ticks);
void vTaskDelete(void*);
int xTaskCreate(void (*task)(void*), const char*, unsigned, void*, unsigned, void*);
