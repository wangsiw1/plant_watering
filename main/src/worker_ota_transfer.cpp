#include "WorkerOtaTransfer.h"

#include "BluetoothMain.h"
#include "Utility.h"
#include "WorkerFirmwareStore.h"
#include <NimBLEDevice.h>
#include <cstring>

namespace WorkerOtaTransfer {
namespace {
constexpr char OTA_SERVICE_UUID[] = "f3641400-00b0-4240-ba50-05ca45bf8abc";
constexpr char OTA_INFO_UUID[] = "f3641401-00b0-4240-ba50-05ca45bf8abc";
constexpr char OTA_CONTROL_UUID[] = "f3641402-00b0-4240-ba50-05ca45bf8abc";
constexpr char OTA_DATA_UUID[] = "f3641403-00b0-4240-ba50-05ca45bf8abc";
constexpr size_t MAX_TRANSFER_VALUE_SIZE = 244;
constexpr size_t DATA_OFFSET_SIZE = 4;
constexpr size_t ATT_WRITE_OVERHEAD = 3;

enum class RemoteWorkerState : uint8_t {
  IDLE = 0,
  PREPARED = 1,
  WRITING = 2,
  VERIFYING = 3,
  READY_TO_REBOOT = 4,
  FAILED = 5
};

struct RemoteWorkerInfo {
  uint8_t role;
  RemoteWorkerState state;
  uint8_t error;
  uint16_t hardwareTarget;
  uint32_t currentVersion;
  uint32_t otaSlotSize;
};

uint16_t readU16(const uint8_t* data) {
  return static_cast<uint16_t>(data[0]) |
         (static_cast<uint16_t>(data[1]) << 8);
}

uint32_t readU32(const uint8_t* data) {
  return static_cast<uint32_t>(data[0]) |
         (static_cast<uint32_t>(data[1]) << 8) |
         (static_cast<uint32_t>(data[2]) << 16) |
         (static_cast<uint32_t>(data[3]) << 24);
}

void writeU32(uint8_t* data, uint32_t value) {
  data[0] = static_cast<uint8_t>(value);
  data[1] = static_cast<uint8_t>(value >> 8);
  data[2] = static_cast<uint8_t>(value >> 16);
  data[3] = static_cast<uint8_t>(value >> 24);
}

const char* remoteErrorName(uint8_t error) {
  switch (error) {
    case 0: return "";
    case 1: return "Worker rejected command";
    case 2: return "Worker rejected firmware header";
    case 3: return "Wrong hardware target";
    case 4: return "Firmware is already up to date";
    case 5: return "Worker OTA partition unavailable";
    case 6: return "Firmware too large";
    case 7: return "Worker rejected ESP image";
    case 8: return "Transfer offset mismatch";
    case 9: return "Worker flash write failed";
    case 10: return "Worker SHA-256 mismatch";
    case 11: return "Worker image validation failed";
    case 12: return "Worker boot partition select failed";
    case 13: return "Worker OTA aborted";
    case 14: return "version_below_minimum";
    default: return "Worker OTA failed";
  }
}

bool parseWorkerInfo(const std::string& value, RemoteWorkerInfo& out) {
  if (value.size() != 28 || memcmp(value.data(), "PWOTAI01", 8) != 0) {
    return false;
  }
  const uint8_t* data = reinterpret_cast<const uint8_t*>(value.data());
  out.role = data[8];
  out.state = static_cast<RemoteWorkerState>(data[9]);
  out.error = data[10];
  out.hardwareTarget = readU16(data + 12);
  out.currentVersion = readU32(data + 16);
  out.otaSlotSize = readU32(data + 20);
  return true;
}

bool sendOtaPrepareCommand(const uint8_t mac[6]) {
  BT_TLV::BtBodyBuilder body;
  BT_TLV::btBodyBegin(body, BT_TLV::TYPE_CMD_OTA_PREPARE);
  BtSendResult result = btMainSendCommand(mac, body.data, body.len, 3, 1200);
  return result.status == BtSendStatus::ACKED;
}

NimBLEClient* connectWorker(const uint8_t mac[6]) {
  NimBLEDevice::getScan()->stop();
  NimBLEDevice::setMTU(247);
  NimBLEClient* client = NimBLEDevice::createClient();
  if (!client) return nullptr;
  client->setConnectionParams(12, 24, 0, 180);
  client->setConnectTimeout(8000);
  NimBLEAddress address(mac, BLE_ADDR_PUBLIC);
  if (!client->connect(address)) {
    NimBLEDevice::deleteClient(client);
    return nullptr;
  }
  return client;
}

void restartMainScan() {
  NimBLEScan* scan = NimBLEDevice::getScan();
  if (!scan->isScanning()) BtTransport::startScan();
}

bool readRemoteInfo(NimBLERemoteCharacteristic& characteristic, RemoteWorkerInfo& info) {
  return parseWorkerInfo(characteristic.readValue(), info);
}

const char* checkWorker(const RemoteWorkerInfo& info, const FirmwarePackage::Header& header) {
  if (info.role != FirmwarePackage::ROLE_WORKER) return "Worker role mismatch";
  if (info.hardwareTarget != header.hardwareTarget) return "Wrong hardware target";
  if (info.currentVersion == header.firmwareVersion) return "already_up_to_date";
  if (!info.otaSlotSize) return "Worker OTA partition unavailable";
  if (header.imageSize > info.otaSlotSize) return "Firmware too large";
  return nullptr;
}

const char* sendImage(WorkerFirmwareStore::Reader& package, NimBLERemoteCharacteristic& data,
                      size_t mtu, ProgressCallback onProgress) {
  if (mtu <= ATT_WRITE_OVERHEAD + DATA_OFFSET_SIZE) return "BLE MTU too small";
  const size_t chunkSize = min(MAX_TRANSFER_VALUE_SIZE, mtu - ATT_WRITE_OVERHEAD) - DATA_OFFSET_SIZE;
  uint8_t chunk[MAX_TRANSFER_VALUE_SIZE];
  uint32_t offset = 0;
  size_t chunkCount = 0;
  while (offset < package.header().imageSize) {
    size_t len = min(chunkSize, static_cast<size_t>(package.header().imageSize - offset));
    if (!package.readImage(chunk + DATA_OFFSET_SIZE, len)) return "Stored worker firmware read failed";
    writeU32(chunk, offset);
    if (!data.writeValue(chunk, len + DATA_OFFSET_SIZE, true)) return "BLE transfer failed";
    offset += len;
    onProgress(offset);
    if ((++chunkCount % 8) == 0) vTaskDelay(pdMS_TO_TICKS(1));
  }
  return nullptr;
}

const char* transferConnected(NimBLEClient& client, WorkerFirmwareStore::Reader& package,
                              StateCallback onState, ProgressCallback onProgress) {
  NimBLERemoteService* service = client.getService(OTA_SERVICE_UUID);
  if (!service) return "Worker OTA service unavailable";
  auto* infoChar = service->getCharacteristic(OTA_INFO_UUID);
  auto* control = service->getCharacteristic(OTA_CONTROL_UUID);
  auto* data = service->getCharacteristic(OTA_DATA_UUID);
  if (!infoChar || !control || !data) return "Worker OTA service unavailable";

  onState(WorkerOtaJobState::CHECKING, "Checking worker");
  RemoteWorkerInfo info{};
  if (!readRemoteInfo(*infoChar, info)) return "Worker info read failed";
  if (const char* error = checkWorker(info, package.header())) return error;

  uint8_t prepare[1 + FirmwarePackage::HEADER_SIZE] = {1};
  memcpy(prepare + 1, package.headerBytes(), FirmwarePackage::HEADER_SIZE);
  if (!control->writeValue(prepare, sizeof(prepare), true)) return "Worker prepare failed";
  if (!readRemoteInfo(*infoChar, info)) return "Worker prepare status failed";
  if (info.state == RemoteWorkerState::FAILED) return remoteErrorName(info.error);
  if (info.state != RemoteWorkerState::PREPARED) return "Worker did not prepare update";

  onState(WorkerOtaJobState::TRANSFERRING, "Updating");
  if (const char* error = sendImage(package, *data, client.getMTU(), onProgress)) return error;

  onState(WorkerOtaJobState::VERIFYING, "Worker verifying");
  uint8_t commit = 2;
  if (!control->writeValue(&commit, 1, true)) return "Worker commit failed";
  vTaskDelay(pdMS_TO_TICKS(300));
  if (!readRemoteInfo(*infoChar, info)) return "Worker verify status failed";
  if (info.state == RemoteWorkerState::FAILED) return remoteErrorName(info.error);
  if (info.state != RemoteWorkerState::READY_TO_REBOOT) return "Worker did not accept firmware";
  return nullptr;
}
}  // namespace

const char* deploy(const uint8_t mac[6], WorkerFirmwareStore::Reader& package,
                   StateCallback onState, ProgressCallback onProgress) {
  onState(WorkerOtaJobState::CONNECTING, "Opening worker OTA window");
  if (!sendOtaPrepareCommand(mac)) return "Worker not reachable";

  onState(WorkerOtaJobState::CONNECTING, "Connecting over BLE");
  NimBLEClient* client = connectWorker(mac);
  const char* error = "BLE connection failed";
  if (client) {
    error = transferConnected(*client, package, onState, onProgress);
    if (client->isConnected()) client->disconnect();
    NimBLEDevice::deleteClient(client);
  }
  restartMainScan();
  char macText[13];
  macToHexLower(mac, macText);
  LOG("Worker OTA deploy result worker=%s ok=%u", macText, error ? 0u : 1u);
  return error;
}
}  // namespace WorkerOtaTransfer
