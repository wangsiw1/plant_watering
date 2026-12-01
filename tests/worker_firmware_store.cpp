#include <unity.h>
#include <LittleFS.h>
#include <NimBLEDevice.h>
#include <mbedtls/md.h>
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
Bytes infoValue;
size_t disconnectAfterPackets;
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
  infoValue.assign(28, 0);
  memcpy(infoValue.data(), "PWOTAI01", 8);
  infoValue[8] = FirmwarePackage::ROLE_WORKER;
  infoValue[12] = 202;
  infoValue[16] = 7;
  infoValue[22] = 1;  // 64 KiB slot, encoded little-endian.
  disconnectAfterPackets = SIZE_MAX;
  client.mtu = 23;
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

void malformedInfoStopsDeploymentBeforePrepare() {
  reset();
  upload();
  const Bytes validInfo = infoValue;
  for (const size_t size : {0, 27, 29, 28}) {
    infoValue = validInfo;
    infoValue.resize(size);
    if (size == 28) infoValue[7] = 0;
    deploy();
    TEST_ASSERT_EQUAL_STRING("Worker info read failed", status().message);
    TEST_ASSERT_TRUE(prepare.empty());
    TEST_ASSERT_TRUE(packets.empty());
    TEST_ASSERT_TRUE(scanner.isScanning());
    TEST_ASSERT_FALSE(client.connected);
  }
}

void consecutiveMegabyteDeploymentsPreserveEveryBinaryChunk() {
  reset();
  constexpr size_t imageBytes = 1024 * 1024;
  Bytes bytes(header.begin(), header.end());
  bytes[20] = 0;
  bytes[21] = 0;
  bytes[22] = 16;  // image size 0x00100000, little-endian
  bytes.resize(header.size() + imageBytes);
  uint8_t* image = bytes.data() + header.size();
  for (size_t i = 0; i < imageBytes; ++i) image[i] = static_cast<uint8_t>(i);
  TEST_ASSERT_EQUAL_INT(0, mbedtls_md(mbedtls_md_info_from_type(MBEDTLS_MD_SHA256),
                                      image, imageBytes, bytes.data() + 24));
  LittleFS.capacity = bytes.size();
  TEST_ASSERT_TRUE(workerOtaPackageUploadStart());
  TEST_ASSERT_TRUE(workerOtaPackageUploadConsume(bytes.data(), bytes.size()));
  TEST_ASSERT_TRUE(workerOtaPackageUploadFinish());
  infoValue[22] = 16;
  client.mtu = 247;

  for (int run = 0; run < 2; ++run) {
    packets.clear();
    deploy();
    TEST_ASSERT_TRUE(status().state == WorkerOtaJobState::DONE);
    TEST_ASSERT_EQUAL_UINT(4370, packets.size());
    size_t offset = 0;
    for (const Bytes& packet : packets) {
      const size_t len = std::min(size_t(240), imageBytes - offset);
      TEST_ASSERT_EQUAL_UINT(len + 4, packet.size());
      const uint8_t expectedOffset[] = {uint8_t(offset), uint8_t(offset >> 8),
                                        uint8_t(offset >> 16), 0};
      TEST_ASSERT_EQUAL_HEX8_ARRAY(expectedOffset, packet.data(), 4);
      TEST_ASSERT_EQUAL_HEX8_ARRAY(image + offset, packet.data() + 4, len);
      offset += len;
    }
    TEST_ASSERT_EQUAL_UINT(imageBytes, offset);
  }
}

void disconnectedTransferReleasesTheReaderAndRetriesFromOffsetZero() {
  reset();
  upload();
  disconnectAfterPackets = 2;
  TEST_ASSERT_TRUE(workerOtaStartForWorker(mac));
  TEST_ASSERT_FALSE(workerOtaPackageUploadStart());
  workerOtaPackageUploadAbort("late abort");
  TEST_ASSERT_TRUE(workerOtaIsActive());
  queuedTask(nullptr);
  TEST_ASSERT_FALSE(workerOtaIsActive());
  TEST_ASSERT_EQUAL_STRING("BLE transfer failed", status().message);
  TEST_ASSERT_EQUAL_UINT32(32, status().imageBytesSent);
  TEST_ASSERT_EQUAL_UINT(2, packets.size());
  TEST_ASSERT_TRUE(scanner.isScanning());
  TEST_ASSERT_FALSE(client.connected);
  const Bytes firstPacket = packets.front();
  packets.clear();
  disconnectAfterPackets = SIZE_MAX;
  deploy();
  TEST_ASSERT_TRUE(status().state == WorkerOtaJobState::DONE);
  TEST_ASSERT_EQUAL_UINT(18, packets.size());
  TEST_ASSERT_TRUE(packets.front() == firstPacket);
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
std::vector<uint8_t> NimBLERemoteCharacteristic::readValue() {
  TEST_ASSERT_EQUAL_PTR(&info, this);
  if (infoValue.size() > 9) infoValue[9] = remoteState;
  return infoValue;
}
bool NimBLERemoteCharacteristic::writeValue(const uint8_t* bytes, size_t len, bool response) {
  TEST_ASSERT_TRUE(response);
  if (this == &data) {
    if (packets.size() == disconnectAfterPackets) {
      client.disconnect();
      return false;
    }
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
  RUN_TEST(malformedInfoStopsDeploymentBeforePrepare);
  RUN_TEST(consecutiveMegabyteDeploymentsPreserveEveryBinaryChunk);
  RUN_TEST(disconnectedTransferReleasesTheReaderAndRetriesFromOffsetZero);
  UNITY_END();
}
