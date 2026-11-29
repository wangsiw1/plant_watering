#pragma once
#include "FreeRTOS.h"
#include <cstring>
#include <deque>
#include <vector>

// The controller and worker use bounded queues that copy each item by value.
struct HostQueue {
  size_t capacity;
  size_t itemSize;
  std::deque<std::vector<uint8_t>> items;
};
using QueueHandle_t = HostQueue*;

inline QueueHandle_t xQueueCreate(size_t capacity, size_t itemSize) {
  static std::deque<HostQueue> queues;
  queues.push_back({capacity, itemSize, {}});
  return &queues.back();
}

inline int xQueueSend(QueueHandle_t q, const void* item, TickType_t) {
  if (q->items.size() >= q->capacity) return 0;
  const auto* bytes = static_cast<const uint8_t*>(item);
  q->items.emplace_back(bytes, bytes + q->itemSize);
  return pdTRUE;
}

// A single-threaded host test runs a task until it would block indefinitely.
struct HostTaskBlocked {};
inline int xQueueReceive(QueueHandle_t q, void* item, TickType_t wait) {
#ifdef HOST_PUMP_TASK
  if (q->items.empty() && wait != 0) {
    extern TickType_t hostPumpWait;
    hostPumpWait = wait;
    throw HostTaskBlocked{};
  }
#endif
  if (q->items.empty() && wait == portMAX_DELAY) throw HostTaskBlocked{};
  if (q->items.empty()) return 0;
  std::memcpy(item, q->items.front().data(), q->itemSize);
  q->items.pop_front();
  return pdTRUE;
}
