#pragma once

#include <stdint.h>

#include "Utility.h"

void wateringManagerInit();
void TaskWorkerSchedule(void*);
bool wateringWindowOpenNow();
bool automaticCommandMayStart(uint32_t generation, uint8_t commandType);
void waterFreshWorkers(int64_t cycleStartUs, uint32_t nowUtc, uint32_t generation);
bool wateringWorkerSupportsCompletion(const uint8_t mac[6]);
bool wateringQueueManual(const uint8_t mac[6], uint16_t potMask,
                         const uint16_t* durations, size_t durationCount);
bool wateringProcessOneManual(uint32_t generation);
bool wateringExecuteWorker(const uint8_t mac[6], uint16_t potMask,
                           const uint16_t* durations, size_t durationCount,
                           uint32_t autoGeneration);
struct BtMessageId;
bool wateringNotifyCompleted(const uint8_t mac[6], uint16_t potMask,
                             const BtMessageId& requestId);
