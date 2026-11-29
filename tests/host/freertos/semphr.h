#pragma once
#include "FreeRTOS.h"
#include <deque>
#include <mutex>

struct StaticSemaphore_t {
  std::mutex mutex;
  bool binary = false;
  bool given = false;
};
using SemaphoreHandle_t = StaticSemaphore_t*;

inline SemaphoreHandle_t xSemaphoreCreateMutex() {
  static std::deque<StaticSemaphore_t> mutexes;
  mutexes.emplace_back();
  return &mutexes.back();
}
inline SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t* storage) {
  storage->binary = true;
  return storage;
}
inline void xSemaphoreTake(SemaphoreHandle_t sem, TickType_t) {
#ifdef HOST_PUMP_TASK
  if (sem->binary) {
    void hostRunPumpTask();
    if (!sem->given) hostRunPumpTask();
    if (!sem->given) throw "Pump request did not complete";
    sem->given = false;
    return;
  }
#endif
  sem->mutex.lock();
}
inline void xSemaphoreGive(SemaphoreHandle_t sem) {
  if (sem->binary) sem->given = true;
  else sem->mutex.unlock();
}
