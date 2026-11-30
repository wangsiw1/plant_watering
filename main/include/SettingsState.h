#pragma once

#include "WorkerRegistry.h"

// Settings and the registry share this lock so persistence can capture a
// consistent snapshot. Flash I/O takes place outside the lock.
class SettingsLock {
 public:
  SettingsLock();
  ~SettingsLock();
  SettingsLock(const SettingsLock&) = delete;
  SettingsLock& operator=(const SettingsLock&) = delete;

  void markChanged() const;
};

constexpr uint16_t DEFAULT_WORKER_THRESHOLD = 2000;
constexpr uint16_t DEFAULT_WORKER_DURATION = 5;

// Storage calls these while holding the shared settings lock.
int copyWorkerConfigs(const SettingsLock&, WorkerConfig out[MAX_WORKER_COUNT]);
void replaceWorkerConfigs(const SettingsLock&, const WorkerConfig* configs, int count);
void rebaseWorkerHistory(const SettingsLock&, uint64_t oldNowUtcSec,
                         uint64_t newNowUtcSec);
