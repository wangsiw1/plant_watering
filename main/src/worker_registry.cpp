#include "WorkerRegistry.h"

#include "AutoWateringPolicy.h"
#include "ClockMath.h"
#include "SettingsState.h"

#include <cstring>
#include "esp_timer.h"

namespace {
struct WorkerEntry {
  WorkerConfig config;
  WorkerNode node;
};

WorkerEntry gWorkers[MAX_WORKER_COUNT]{};
int gWorkerCount = 0;

int findWorker(const uint8_t mac[6]) {
  if (mac) {
    for (int i = 0; i < gWorkerCount; ++i) {
      if (memcmp(gWorkers[i].config.mac, mac, 6) == 0) return i;
    }
  }
  return -1;
}

void growPotConfig(WorkerConfig& worker, uint8_t potCount) {
  for (int pot = worker.potCount; pot < potCount; ++pot) {
    worker.thresholds[pot] = DEFAULT_WORKER_THRESHOLD;
    worker.durations[pot] = DEFAULT_WORKER_DURATION;
    worker.waterIntervals[pot] = DEFAULT_WATER_INTERVAL;
    worker.lastAutoWateringUtcSec[pot] = 0;
    worker.potName[pot][0] = '\0';
  }
  worker.potCount = potCount;
}
}  // namespace

int copyWorkerConfigs(const SettingsLock&, WorkerConfig out[MAX_WORKER_COUNT]) {
  for (int i = 0; i < gWorkerCount; ++i) out[i] = gWorkers[i].config;
  return gWorkerCount;
}

void replaceWorkerConfigs(const SettingsLock&, const WorkerConfig* configs, int count) {
  for (int i = 0; i < count; ++i) {
    gWorkers[i].config = configs[i];
    gWorkers[i].node = {};
  }
  for (int i = count; i < gWorkerCount; ++i) gWorkers[i] = {};
  gWorkerCount = count;
}

int getWorkerConfigCount() {
  SettingsLock lock;
  return gWorkerCount;
}

int getWorkerVersions(WorkerVersion (&out)[MAX_WORKER_COUNT]) {
  SettingsLock lock;
  for (int i = 0; i < gWorkerCount; ++i) {
    memcpy(out[i].mac, gWorkers[i].config.mac, sizeof(out[i].mac));
    out[i].firmwareVersion = gWorkers[i].node.status.firmwareVersion;
  }
  return gWorkerCount;
}

bool getWorkerSnapshot(const uint8_t mac[6], WorkerConfig& config, WorkerNode& node) {
  SettingsLock lock;
  int index = findWorker(mac);
  if (index < 0) return false;
  config = gWorkers[index].config;
  node = gWorkers[index].node;
  return true;
}

bool getWorkerConfigAt(int index, WorkerConfig& out) {
  SettingsLock lock;
  if (index < 0 || index >= gWorkerCount) return false;
  out = gWorkers[index].config;
  return true;
}

bool findWorkerConfigByMac(const uint8_t mac[6], WorkerConfig& out) {
  SettingsLock lock;
  int index = findWorker(mac);
  if (index < 0) return false;
  out = gWorkers[index].config;
  return true;
}

bool isWorkerConfigured(const uint8_t mac[6]) {
  SettingsLock lock;
  return findWorker(mac) >= 0;
}

bool addWorkerByHex(const char* macHex, uint16_t threshold, uint16_t duration,
                    const char* name) {
  uint8_t mac[6];
  if (!macFromHexString(macHex, mac) || threshold > 4095 ||
      duration == 0 || duration > 60) {
    return false;
  }
  SettingsLock lock;
  int index = findWorker(mac);
  if (index < 0) {
    if (gWorkerCount >= MAX_WORKER_COUNT) return false;
    WorkerEntry& entry = gWorkers[gWorkerCount++];
    entry = {};
    memcpy(entry.config.mac, mac, sizeof(mac));
    growPotConfig(entry.config, 1);
    entry.config.thresholds[0] = threshold;
    entry.config.durations[0] = duration;
    copyUtf8Truncated(name, entry.config.workerName, sizeof(entry.config.workerName));
  } else if (name) {
    WorkerConfig& worker = gWorkers[index].config;
    copyUtf8Truncated(name, worker.workerName, sizeof(worker.workerName));
  }
  lock.markChanged();
  return true;
}

bool removeWorkerByHex(const char* macHex) {
  uint8_t mac[6];
  if (!macFromHexString(macHex, mac)) return false;
  SettingsLock lock;
  int index = findWorker(mac);
  if (index < 0) return false;
  for (int i = index; i < gWorkerCount - 1; ++i) gWorkers[i] = gWorkers[i + 1];
  gWorkers[--gWorkerCount] = {};
  lock.markChanged();
  return true;
}

bool updateWorkerByHex(const char* macHex, uint16_t threshold, uint16_t duration,
                       uint32_t waterInterval, const char* name, int potIndex) {
  uint8_t mac[6];
  if (!macFromHexString(macHex, mac) || threshold > 4095 ||
      duration == 0 || duration > 60 || !validWaterInterval(waterInterval)) {
    return false;
  }
  SettingsLock lock;
  int index = findWorker(mac);
  if (index < 0 || potIndex >= MAX_POTS_PER_DEVICE) return false;

  WorkerConfig& worker = gWorkers[index].config;
  if (potIndex >= 0) {
    if (potIndex >= worker.potCount) growPotConfig(worker, potIndex + 1);
    worker.thresholds[potIndex] = threshold;
    worker.durations[potIndex] = duration;
    worker.waterIntervals[potIndex] = waterInterval;
    if (name) copyUtf8Truncated(name, worker.potName[potIndex],
                                sizeof(worker.potName[potIndex]));
  } else if (name) {
    copyUtf8Truncated(name, worker.workerName, sizeof(worker.workerName));
  }
  lock.markChanged();
  return true;
}

WorkerStatusResult recordWorkerStatus(const uint8_t mac[6], const WorkerStatus& status,
                                      int64_t receivedAtUs) {
  SettingsLock lock;
  int index = findWorker(mac);
  if (index < 0) return WorkerStatusResult::Unregistered;

  WorkerEntry& entry = gWorkers[index];
  WorkerNode& node = entry.node;
  const BtMessageId& previous = node.status.messageId;
  if (status.potCount == 0 || status.potCount > MAX_POTS_PER_DEVICE ||
      (previous.sessionId == status.messageId.sessionId &&
       previous.sequence >= status.messageId.sequence)) {
    return WorkerStatusResult::Ignored;
  }

  node.status = status;
  node.lastSyncUs = receivedAtUs;
  if (++node.statusGeneration == 0) ++node.statusGeneration;
  if (entry.config.potCount < status.potCount) {
    growPotConfig(entry.config, status.potCount);
    lock.markChanged();
  }
  return WorkerStatusResult::Accepted;
}

bool getWorkerNode(const uint8_t mac[6], WorkerNode& out) {
  SettingsLock lock;
  int index = findWorker(mac);
  if (index < 0) return false;
  out = gWorkers[index].node;
  return true;
}

void recordWorkerWatered(const uint8_t mac[6], uint16_t potMask) {
  SettingsLock lock;
  int index = findWorker(mac);
  if (index < 0) return;
  int64_t nowUs = esp_timer_get_time();
  for (int pot = 0; pot < MAX_POTS_PER_DEVICE; ++pot) {
    if (potMask & (1u << pot)) gWorkers[index].node.lastWaterUs[pot] = nowUs;
  }
}

void recordCompletedAutoWateringBatch(
    const CompletedAutoWatering* completions, size_t completionCount,
    uint32_t completedUtcSec) {
  if (!completions || completionCount == 0 || completedUtcSec == 0) return;
  SettingsLock lock;
  bool changed = false;
  for (size_t i = 0; i < completionCount; ++i) {
    int index = findWorker(completions[i].mac);
    if (index < 0) continue;
    WorkerConfig& worker = gWorkers[index].config;
    changed |= applyCompletedAutoWatering(
        worker.lastAutoWateringUtcSec, worker.potCount,
        completions[i].potMask, completedUtcSec);
  }
  if (changed) lock.markChanged();
}

void rebaseWorkerHistory(const SettingsLock&, uint64_t oldNowUtcSec,
                         uint64_t newNowUtcSec) {
  if (newNowUtcSec == 0 || newNowUtcSec > UINT32_MAX) return;
  for (int i = 0; i < gWorkerCount; ++i) {
    WorkerConfig& worker = gWorkers[i].config;
    for (int pot = 0; pot < worker.potCount; ++pot) {
      uint32_t& lastWatering = worker.lastAutoWateringUtcSec[pot];
      lastWatering = static_cast<uint32_t>(
          clockRebaseTimestampPreservingAge(oldNowUtcSec, newNowUtcSec, lastWatering));
    }
  }
}
