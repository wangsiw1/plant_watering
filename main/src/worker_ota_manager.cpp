#include "WorkerOtaManager.h"

#include "Utility.h"
#include "WorkerFirmwareStore.h"
#include "WorkerOtaTransfer.h"
#include "WorkerRegistry.h"
#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace {
portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;
WorkerOtaStatusSnapshot gStatus{};

void copyMessage(char (&out)[80], const char* message) {
  strncpy(out, message, sizeof(out) - 1);
  out[sizeof(out) - 1] = '\0';
}

void setPackageInfo(WorkerOtaStatusSnapshot& status, const FirmwarePackage::Header& header) {
  status.expectedImageBytes = header.imageSize;
  status.packageVersion = header.firmwareVersion;
  status.packageHardware = header.hardwareTarget;
}

// Keep the previous package details visible until the new operation passes its checks.
bool reserveJob() {
  portENTER_CRITICAL(&gMux);
  bool available = !gStatus.active;
  if (available) gStatus.active = true;
  portEXIT_CRITICAL(&gMux);
  return available;
}

void startJob(WorkerOtaJobState state, const char* message, const uint8_t* mac = nullptr) {
  WorkerOtaStatusSnapshot next{};
  next.state = state;
  next.active = true;
  copyMessage(next.message, message);
  if (mac) memcpy(next.targetMac, mac, sizeof(next.targetMac));
  portENTER_CRITICAL(&gMux);
  gStatus = next;
  portEXIT_CRITICAL(&gMux);
}

void setState(WorkerOtaJobState state, const char* message) {
  portENTER_CRITICAL(&gMux);
  gStatus.state = state;
  copyMessage(gStatus.message, message);
  portEXIT_CRITICAL(&gMux);
}

void setProgress(uint32_t bytesSent) {
  portENTER_CRITICAL(&gMux);
  gStatus.imageBytesSent = bytesSent;
  portEXIT_CRITICAL(&gMux);
}

void finishJob(WorkerOtaJobState state, const char* message) {
  portENTER_CRITICAL(&gMux);
  gStatus.active = false;
  gStatus.state = state;
  copyMessage(gStatus.message, message);
  portEXIT_CRITICAL(&gMux);
}

bool failJob(const char* error) {
  finishJob(WorkerOtaJobState::FAILED, error);
  LOG("Worker OTA failed: %s", error);
  return false;
}

bool receivingPackage() {
  portENTER_CRITICAL(&gMux);
  bool receiving = gStatus.active && gStatus.state == WorkerOtaJobState::RECEIVING_PACKAGE;
  portEXIT_CRITICAL(&gMux);
  return receiving;
}

const char* deployStoredPackage() {
  WorkerFirmwareStore::Reader package;
  if (!package.open()) return "No worker firmware uploaded";
  uint8_t mac[6];
  portENTER_CRITICAL(&gMux);
  memcpy(mac, gStatus.targetMac, sizeof(mac));
  setPackageInfo(gStatus, package.header());
  portEXIT_CRITICAL(&gMux);
  return WorkerOtaTransfer::deploy(mac, package, setState, setProgress);
}

void workerOtaTask(void*) {
  // Release the reader before making the store available to the next upload.
  const char* error = deployStoredPackage();
  if (error) failJob(error);
  else finishJob(WorkerOtaJobState::DONE, "Updated, waiting for reconnect");
  vTaskDelete(nullptr);
}
}  // namespace

void workerOtaManagerInit() {
  WorkerOtaStatusSnapshot status{};
  FirmwarePackage::Header header{};
  switch (WorkerFirmwareStore::mount(header)) {
    case WorkerFirmwareStore::MountResult::Stored:
      status.state = WorkerOtaJobState::STORED;
      setPackageInfo(status, header);
      copyMessage(status.message, "Worker firmware stored");
      break;
    case WorkerFirmwareStore::MountResult::Unavailable:
      status.state = WorkerOtaJobState::FAILED;
      copyMessage(status.message, "Worker firmware storage unavailable");
      LOG("Worker firmware storage unavailable");
      break;
    case WorkerFirmwareStore::MountResult::InvalidPackage:
      status.state = WorkerOtaJobState::IDLE;
      copyMessage(status.message, "Stored worker firmware was invalid");
      break;
    case WorkerFirmwareStore::MountResult::Empty:
      status.state = WorkerOtaJobState::IDLE;
      break;
  }
  portENTER_CRITICAL(&gMux);
  gStatus = status;
  portEXIT_CRITICAL(&gMux);
}

bool workerOtaPackageUploadStart() {
  if (!reserveJob()) return false;
  if (const char* error = WorkerFirmwareStore::beginUpload()) return failJob(error);
  startJob(WorkerOtaJobState::RECEIVING_PACKAGE, "Receiving worker firmware");
  return true;
}

bool workerOtaPackageUploadConsume(const uint8_t* data, size_t len) {
  if (!receivingPackage()) return false;
  WorkerFirmwareStore::UploadProgress progress{};
  const char* error = WorkerFirmwareStore::append(data, len, progress);
  portENTER_CRITICAL(&gMux);
  gStatus.packageBytesReceived = progress.receivedBytes;
  setPackageInfo(gStatus, progress.header);
  portEXIT_CRITICAL(&gMux);
  if (error) return failJob(error);
  return true;
}

bool workerOtaPackageUploadFinish() {
  if (!receivingPackage()) return false;
  if (const char* error = WorkerFirmwareStore::finishUpload()) return failJob(error);
  finishJob(WorkerOtaJobState::STORED, "Worker firmware stored");
  return true;
}

void workerOtaPackageUploadAbort(const char* reason) {
  if (!receivingPackage()) return;
  WorkerFirmwareStore::abortUpload();
  failJob(reason ? reason : "worker_upload_aborted");
}

bool workerOtaStartForWorker(const uint8_t mac[6]) {
  if (!mac || !reserveJob()) return false;
  if (const char* error = WorkerFirmwareStore::checkStoredPackage()) return failJob(error);
  if (!isWorkerConfigured(mac)) return failJob("Worker not configured");
  startJob(WorkerOtaJobState::CONNECTING, "Queued", mac);
  if (xTaskCreate(workerOtaTask, "workerOta", 6144, nullptr, 2, nullptr) != pdPASS) {
    return failJob("Worker OTA task create failed");
  }
  return true;
}

bool workerOtaIsActive() {
  portENTER_CRITICAL(&gMux);
  bool active = gStatus.active;
  portEXIT_CRITICAL(&gMux);
  return active;
}

void workerOtaGetStatus(WorkerOtaStatusSnapshot& out) {
  portENTER_CRITICAL(&gMux);
  out = gStatus;
  portEXIT_CRITICAL(&gMux);
}

const char* workerOtaStateName(WorkerOtaJobState state) {
  switch (state) {
    case WorkerOtaJobState::IDLE: return "idle";
    case WorkerOtaJobState::RECEIVING_PACKAGE: return "receiving_package";
    case WorkerOtaJobState::STORED: return "stored";
    case WorkerOtaJobState::CONNECTING: return "connecting";
    case WorkerOtaJobState::CHECKING: return "checking";
    case WorkerOtaJobState::TRANSFERRING: return "transferring";
    case WorkerOtaJobState::VERIFYING: return "verifying";
    case WorkerOtaJobState::REBOOTING: return "rebooting";
    case WorkerOtaJobState::DONE: return "done";
    case WorkerOtaJobState::FAILED: return "failed";
    default: return "unknown";
  }
}

void workerOtaManagerLoop() {
}
