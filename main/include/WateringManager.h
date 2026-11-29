#pragma once

#include <stdint.h>

#include "Utility.h"

void wateringManagerInit();
void waterFreshWorkers(int64_t cycleStartUs, uint32_t nowUtc);
bool wateringWorkerSupportsCompletion(const uint8_t mac[6]);
bool wateringQueueManual(const uint8_t mac[6], uint16_t potMask,
                         const uint16_t* durations, size_t durationCount);
bool wateringProcessOneManual();
bool wateringExecuteWorker(const uint8_t mac[6], uint16_t potMask,
                           const uint16_t* durations, size_t durationCount,
                           bool abortOnLowTank);
struct BtMessageId;
bool wateringNotifyCompleted(const uint8_t mac[6], uint16_t potMask,
                             const BtMessageId& requestId);
