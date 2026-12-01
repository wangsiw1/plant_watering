#pragma once

#include "BluetoothMessageId.h"
#include "Utility.h"

struct WorkerConfig {
  uint8_t mac[6];
  char workerName[UTF8_NAME_STORAGE_BYTES];
  uint8_t potCount;
  uint16_t thresholds[MAX_POTS_PER_DEVICE];
  uint16_t durations[MAX_POTS_PER_DEVICE];
  uint32_t waterIntervals[MAX_POTS_PER_DEVICE];
  uint32_t lastAutoWateringUtcSec[MAX_POTS_PER_DEVICE];
  char potName[MAX_POTS_PER_DEVICE][UTF8_NAME_STORAGE_BYTES];
};

struct CompletedAutoWatering {
  uint8_t mac[6];
  uint16_t potMask;
};

struct WorkerStatus {
  uint16_t soils[MAX_POTS_PER_DEVICE]{};
  uint8_t potCount = 0;
  uint16_t batteryMv = 0;
  uint32_t firmwareVersion = 0;
  int16_t rssi = 0;
  BtMessageId messageId{};
  BtMessageId requestId{};
};

struct WorkerNode {
  WorkerStatus status;
  int64_t lastSyncUs;
  int64_t lastWaterUs[MAX_POTS_PER_DEVICE];
  uint32_t statusGeneration;
};

struct WorkerVersion {
  uint8_t mac[6];
  uint32_t firmwareVersion;
};

int getWorkerVersions(WorkerVersion (&out)[MAX_WORKER_COUNT]);
bool getWorkerSnapshot(const uint8_t mac[6], WorkerConfig& config, WorkerNode& node);

enum class WorkerStatusResult : uint8_t { Unregistered, Ignored, Accepted };

WorkerStatusResult recordWorkerStatus(const uint8_t mac[6], const WorkerStatus& status,
                                      int64_t receivedAtUs);
bool getWorkerNode(const uint8_t mac[6], WorkerNode& out);
void recordWorkerWatered(const uint8_t mac[6], uint16_t potMask);

int getWorkerConfigCount();
bool getWorkerConfigAt(int index, WorkerConfig& out);
bool findWorkerConfigByMac(const uint8_t mac[6], WorkerConfig& out);
bool isWorkerConfigured(const uint8_t mac[6]);

bool addWorkerByHex(const char* macHex, uint16_t threshold, uint16_t duration,
                    const char* name = nullptr);
bool removeWorkerByHex(const char* macHex);
bool updateWorkerByHex(const char* macHex, uint16_t threshold, uint16_t duration,
                       uint32_t waterInterval, const char* name = nullptr,
                       int potIndex = -1);
void recordCompletedAutoWateringBatch(
    const CompletedAutoWatering* completions, size_t completionCount,
    uint32_t completedUtcSec);
