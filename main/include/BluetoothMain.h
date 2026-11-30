#pragma once

#include "BluetoothTransport.h"

struct WorkerNode;

void btMainBegin();
BtSendResult btMainSendCommand(const uint8_t targetMac[6],
                               const uint8_t* payload, size_t len,
                               int retries, uint32_t timeoutMs,
                               BtBeforeTransmitCb beforeTransmit = nullptr,
                               void* context = nullptr, uint32_t autoGeneration = 0);

bool btMainWaitForStatus(const uint8_t mac[6], uint32_t previousGeneration,
                         const BtMessageId& requestId, uint32_t timeoutMs,
                         WorkerNode& out);
bool btMainTakeSleepRequest(uint8_t mac[6], uint32_t generation);
