#pragma once
#include "FreeRTOS.h"
#include <deque>
#include <mutex>
using SemaphoreHandle_t = std::mutex*;
inline SemaphoreHandle_t xSemaphoreCreateMutex() {
  static std::deque<std::mutex> mutexes;
  mutexes.emplace_back();
  return &mutexes.back();
}
inline void xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t) { mutex->lock(); }
inline void xSemaphoreGive(SemaphoreHandle_t mutex) { mutex->unlock(); }
