#pragma once

#include "WorkerOtaManager.h"

namespace WorkerFirmwareStore { class Reader; }

namespace WorkerOtaTransfer {
using StateCallback = void (*)(WorkerOtaJobState state, const char* message);
using ProgressCallback = void (*)(uint32_t bytesSent);

// Blocks until the worker accepts the image or the transfer fails. Returns
// nullptr on success, otherwise a status message with static lifetime.
const char* deploy(const uint8_t mac[6], WorkerFirmwareStore::Reader& package,
                   StateCallback onState, ProgressCallback onProgress);
}
