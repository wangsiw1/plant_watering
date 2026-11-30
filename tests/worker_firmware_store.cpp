#include <unity.h>
#include <LittleFS.h>
#include <NimBLEDevice.h>
#include <array>
#include <vector>

#include "BluetoothMain.h"
#include "FirmwarePackage.h"
#include "WorkerOtaManager.h"
#include "WorkerRegistry.h"

HostLittleFS LittleFS;

namespace {
using Bytes = std::vector<uint8_t>;
constexpr size_t imageSize = 275;  // Crosses the first 256-byte transfer offset.
const std::array<uint8_t, FirmwarePackage::HEADER_SIZE> header = {
    'P','W','O','T','A','0','0','1', 1,0,64,0, 2,1,202,0, 8,0,0,0, 0x13,1,0,0,
    0x3e,0x45,0xa2,0xa6,0x5b,0x4b,0x58,0x84,0x9e,0xc2,0xd8,0x3d,0x42,0xc5,0x0c,0x06,
    0x0c,0x1e,0xa8,0x71,0xcb,0xbf,0xcb,0x59,0x84,0x3e,0x00,0x98,0xc7,0xde,0x57,0x15};
const uint8_t mac[6] = {1, 2, 3, 4, 5, 6};
NimBLEScan scanner;
NimBLEClient client;
NimBLERemoteService service;
NimBLERemoteCharacteristic control, info, data;
void (*queuedTask)(void*);
uint8_t remoteState;
bool rejectWrites;
Bytes prepare;
std::vector<Bytes> packets;

WorkerOtaStatusSnapshot status() {
  WorkerOtaStatusSnapshot result{};
  workerOtaGetStatus(result);
  return result;
}

void reset() {
  LittleFS = {};
  queuedTask = nullptr;
  remoteState = 0;
  rejectWrites = false;
  prepare.clear();
  packets.clear();
  scanner.scanning = true;
  workerOtaManagerInit();
}

Bytes package() {
  Bytes bytes(header.begin(), header.end());
  for (size_t i = 0; i < imageSize; ++i) bytes.push_back(static_cast<uint8_t>(i));
  return bytes;
}

void upload() {
  Bytes bytes = package();
  TEST_ASSERT_TRUE(workerOtaPackageUploadStart());
  TEST_ASSERT_TRUE(workerOtaPackageUploadConsume(bytes.data(), 17));
  TEST_ASSERT_EQUAL_UINT32(17, status().packageBytesReceived);
  TEST_ASSERT_EQUAL_UINT32(0, status().expectedImageBytes);
  TEST_ASSERT_TRUE(workerOtaPackageUploadConsume(bytes.data() + 17, 52));
  TEST_ASSERT_EQUAL_UINT32(imageSize, status().expectedImageBytes);
  TEST_ASSERT_TRUE(workerOtaPackageUploadConsume(bytes.data() + 69, bytes.size() - 69));
  TEST_ASSERT_TRUE(workerOtaPackageUploadFinish());
  TEST_ASSERT_FALSE(workerOtaIsActive());
  TEST_ASSERT_TRUE(status().state == WorkerOtaJobState::STORED);
}

void deploy() {
  TEST_ASSERT_TRUE(workerOtaStartForWorker(mac));
  TEST_ASSERT_TRUE(queuedTask != nullptr);
  queuedTask(nullptr);
}

void storedPackageSurvivesRestartAndStreamsTheOriginalBytesFromOneOpenFile() {
  reset();
  upload();
  workerOtaManagerInit();
  TEST_ASSERT_TRUE(status().state == WorkerOtaJobState::STORED);
  TEST_ASSERT_EQUAL_UINT32(8, status().packageVersion);
  TEST_ASSERT_EQUAL_UINT16(202, status().packageHardware);
  unsigned opensBeforeDeploy = LittleFS.readOpens;
  deploy();
  TEST_ASSERT_EQUAL_UINT(opensBeforeDeploy + 1, LittleFS.readOpens);
  TEST_ASSERT_EQUAL_UINT(header.size() + 1, prepare.size());
  TEST_ASSERT_EQUAL_UINT8(1, prepare[0]);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(header.data(), prepare.data() + 1, header.size());
  TEST_ASSERT_EQUAL_UINT(18, packets.size());
  size_t offset = 0;
  for (const Bytes& packet : packets) {
    const uint8_t expectedOffset[] = {static_cast<uint8_t>(offset), static_cast<uint8_t>(offset >> 8), 0, 0};
    size_t len = std::min(size_t(16), imageSize - offset);
    TEST_ASSERT_EQUAL_UINT(4 + len, packet.size());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expectedOffset, packet.data(), 4);
    for (size_t i = 0; i < len; ++i) TEST_ASSERT_EQUAL_UINT8(offset + i, packet[4 + i]);
    offset += len;
  }
  TEST_ASSERT_EQUAL_UINT32(imageSize, status().imageBytesSent);
  TEST_ASSERT_EQUAL_INT(1, LittleFS.files.at("/worker_fw.ota").use_count());
  TEST_ASSERT_TRUE(status().state == WorkerOtaJobState::DONE);
  TEST_ASSERT_FALSE(workerOtaIsActive());
  TEST_ASSERT_TRUE(scanner.isScanning());
}

void truncatedAndCorruptUploadsLeaveNoDeployablePackage() {
  reset();
  Bytes bytes = package();
  TEST_ASSERT_TRUE(workerOtaPackageUploadStart());
  TEST_ASSERT_TRUE(workerOtaPackageUploadConsume(bytes.data(), bytes.size() - 1));
  TEST_ASSERT_FALSE(workerOtaPackageUploadFinish());
  TEST_ASSERT_EQUAL_STRING("worker_package_size_mismatch", status().message);
  TEST_ASSERT_TRUE(LittleFS.files.empty());
  bytes.back() ^= 1;
  TEST_ASSERT_TRUE(workerOtaPackageUploadStart());
  TEST_ASSERT_TRUE(workerOtaPackageUploadConsume(bytes.data(), bytes.size()));
  TEST_ASSERT_FALSE(workerOtaPackageUploadFinish());
  TEST_ASSERT_EQUAL_STRING("worker_package_sha256_mismatch", status().message);
  TEST_ASSERT_TRUE(LittleFS.files.empty());
  upload();
}

void mountRecognizesExistingPackagesAndRemovesAnInvalidStoredHeader() {
  reset();
  LittleFS.files["/worker_fw.ota"] = std::make_shared<Bytes>(package());
  workerOtaManagerInit();
  TEST_ASSERT_TRUE(status().state == WorkerOtaJobState::STORED);
  TEST_ASSERT_EQUAL_UINT32(imageSize, status().expectedImageBytes);
  const uint8_t unconfigured[6]{};
  TEST_ASSERT_FALSE(workerOtaStartForWorker(unconfigured));
  TEST_ASSERT_EQUAL_STRING("Worker not configured", status().message);
  TEST_ASSERT_EQUAL_UINT32(8, status().packageVersion);
  (*LittleFS.files.at("/worker_fw.ota"))[12] = FirmwarePackage::ROLE_MAIN;
  workerOtaManagerInit();
  TEST_ASSERT_TRUE(status().state == WorkerOtaJobState::IDLE);
  TEST_ASSERT_FALSE(LittleFS.exists("/worker_fw.ota"));
  TEST_ASSERT_FALSE(workerOtaStartForWorker(mac));
  TEST_ASSERT_EQUAL_STRING("No worker firmware uploaded", status().message);
}

void capacityRejectionAndAbortAllowAnImmediateRetry() {
  reset();
  LittleFS.capacity = package().size() - 1;
  TEST_ASSERT_TRUE(workerOtaPackageUploadStart());
  TEST_ASSERT_FALSE(workerOtaPackageUploadConsume(header.data(), header.size()));
  TEST_ASSERT_EQUAL_STRING("worker_package_too_large_for_storage", status().message);
  TEST_ASSERT_TRUE(LittleFS.files.empty());
  LittleFS.capacity++;
  upload();
  TEST_ASSERT_TRUE(workerOtaPackageUploadStart());
  TEST_ASSERT_TRUE(workerOtaPackageUploadConsume(header.data(), header.size()));
  workerOtaPackageUploadAbort("upload_aborted");
  TEST_ASSERT_FALSE(workerOtaIsActive());
  TEST_ASSERT_TRUE(LittleFS.files.empty());
  upload();
}

void failedTransferReleasesTheReaderAndRestartsScanning() {
  reset();
  upload();
  rejectWrites = true;
  TEST_ASSERT_TRUE(workerOtaStartForWorker(mac));
  TEST_ASSERT_FALSE(workerOtaPackageUploadStart());
  workerOtaPackageUploadAbort("late abort");
  TEST_ASSERT_TRUE(workerOtaIsActive());
  queuedTask(nullptr);
  TEST_ASSERT_FALSE(workerOtaIsActive());
  TEST_ASSERT_EQUAL_STRING("BLE transfer failed", status().message);
  TEST_ASSERT_TRUE(scanner.isScanning());
  TEST_ASSERT_FALSE(client.connected);
  rejectWrites = false;
  deploy();
  TEST_ASSERT_TRUE(status().state == WorkerOtaJobState::DONE);
}
}  // namespace

int xTaskCreate(void (*task)(void*), const char*, unsigned, void*, unsigned, void*) {
  queuedTask = task;
  return pdPASS;
}
void vTaskDelete(void*) { queuedTask = nullptr; }
void vTaskDelay(TickType_t) {}
bool isWorkerConfigured(const uint8_t* target) { return memcmp(target, mac, sizeof(mac)) == 0; }
BtSendResult btMainSendCommand(const uint8_t*, const uint8_t* payload, size_t len, int, uint32_t,
                               BtBeforeTransmitCb, void*, uint32_t) {
  TEST_ASSERT_EQUAL_UINT(1, len);
  TEST_ASSERT_EQUAL_UINT8(BT_TLV::TYPE_CMD_OTA_PREPARE, payload[0]);
  return {BtSendStatus::ACKED, {}, true, 0, {}};
}
bool BtTransport::startScan() { return scanner.scanning = true; }
NimBLEScan* NimBLEDevice::getScan() { return &scanner; }
NimBLEClient* NimBLEDevice::createClient() { return &client; }
void NimBLEDevice::deleteClient(NimBLEClient* c) { TEST_ASSERT_FALSE(c->isConnected()); }
NimBLERemoteService* NimBLEClient::getService(const char* uuid) {
  return strcmp(uuid, "f3641400-00b0-4240-ba50-05ca45bf8abc") == 0 ? &service : nullptr;
}
NimBLERemoteCharacteristic* NimBLERemoteService::getCharacteristic(const char* uuid) {
  if (strcmp(uuid, "f3641401-00b0-4240-ba50-05ca45bf8abc") == 0) return &info;
  if (strcmp(uuid, "f3641402-00b0-4240-ba50-05ca45bf8abc") == 0) return &control;
  if (strcmp(uuid, "f3641403-00b0-4240-ba50-05ca45bf8abc") == 0) return &data;
  return nullptr;
}
std::string NimBLERemoteCharacteristic::readValue() {
  TEST_ASSERT_EQUAL_PTR(&info, this);
  std::string bytes(28, '\0');
  bytes.replace(0, 8, "PWOTAI01");
  bytes[8] = FirmwarePackage::ROLE_WORKER;
  bytes[9] = remoteState;
  bytes[12] = static_cast<char>(202);
  bytes[16] = 7;
  bytes[22] = 1;  // 64 KiB slot, encoded little-endian.
  return bytes;
}
bool NimBLERemoteCharacteristic::writeValue(const uint8_t* bytes, size_t len, bool response) {
  TEST_ASSERT_TRUE(response);
  if (this == &data) {
    if (rejectWrites) return false;
    packets.emplace_back(bytes, bytes + len);
  } else if (this == &control && len == 1 && bytes[0] == 2) {
    remoteState = 4;  // READY_TO_REBOOT
  } else if (this == &control && len == header.size() + 1 && bytes[0] == 1) {
    prepare.assign(bytes, bytes + len);
    remoteState = 1;  // PREPARED
  } else {
    return false;
  }
  return true;
}

void setup() {
  UNITY_BEGIN();
  RUN_TEST(storedPackageSurvivesRestartAndStreamsTheOriginalBytesFromOneOpenFile);
  RUN_TEST(truncatedAndCorruptUploadsLeaveNoDeployablePackage);
  RUN_TEST(mountRecognizesExistingPackagesAndRemovesAnInvalidStoredHeader);
  RUN_TEST(capacityRejectionAndAbortAllowAnImmediateRetry);
  RUN_TEST(failedTransferReleasesTheReaderAndRestartsScanning);
  UNITY_END();
}
