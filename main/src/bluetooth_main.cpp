#include "BluetoothMain.h"
#include "BluetoothCrypto.h"
#include "WateringManager.h"
#include "config.h"

#include <NimBLEDevice.h>
#include <cstring>
#include <esp_mac.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

using namespace BT_TLV;

namespace {
uint8_t gThisMac[6];
WorkerNode gNodes[MAX_WORKER_COUNT] = {};
int gNodeCount = 0;
SemaphoreHandle_t gNodeMutex = nullptr;
struct SleepRequest {
  uint8_t mac[6];
  uint32_t generation;
};
QueueHandle_t gSleepRequestQueue = nullptr;

const char* btTypeName(uint8_t type) {
  switch (type) {
    case TYPE_ACK: return "ACK";
    case TYPE_CMD_PROBE: return "CMD_PROBE";
    case TYPE_CMD_SLEEP: return "CMD_SLEEP";
    case TYPE_CMD_WATER: return "CMD_WATER";
    case TYPE_CMD_OTA_PREPARE: return "CMD_OTA_PREPARE";
    case TYPE_STATUS: return "STATUS";
    case TYPE_CONFIG: return "CONFIG";
    case TYPE_EVENT_WATER_DONE: return "EVENT_WATER_DONE";
    default: return "UNKNOWN";
  }
}

void lockNodes() {
  xSemaphoreTake(gNodeMutex, portMAX_DELAY);
}

void unlockNodes() {
  xSemaphoreGive(gNodeMutex);
}

bool sameMessageId(const BtMessageId& a, const BtMessageId& b) {
  return a.sessionId == b.sessionId && a.sequence == b.sequence;
}

int findNodeLocked(const uint8_t mac[6]) {
  for (int i = 0; i < gNodeCount; ++i) {
    if (memcmp(gNodes[i].mac, mac, 6) == 0) return i;
  }
  return -1;
}

bool updateStatus(const uint8_t mac[6], const BtMessageId& statusId,
                  const BtMessageId& requestId, const uint16_t* soils,
                  uint8_t potCount, uint16_t batteryMv,
                  uint32_t firmwareVersion, int rssi) {
  lockNodes();
  int index = findNodeLocked(mac);
  if (index < 0) {
    unlockNodes();
    return false;
  }
  WorkerNode& node = gNodes[index];
  if (node.lastStatusId.sessionId == statusId.sessionId &&
      node.lastStatusId.sequence >= statusId.sequence) {
    unlockNodes();
    return false;
  }
  node.lastStatusId = statusId;
  node.statusRequestId = requestId;
  node.batteryMv = batteryMv;
  node.firmwareVersion = firmwareVersion;
  node.potCount = min(potCount, static_cast<uint8_t>(MAX_POTS_PER_DEVICE));
  memset(node.soils, 0, sizeof(node.soils));
  memcpy(node.soils, soils, node.potCount * sizeof(uint16_t));
  node.lastSyncUs = esp_timer_get_time();
  node.lastRssi = static_cast<int16_t>(rssi);
  ++node.statusGeneration;
  if (node.statusGeneration == 0) ++node.statusGeneration;
  unlockNodes();
  char source[13];
  macToHexLower(mac, source);
  LOG("BT RX status update source=%s pots=%u batt_mv=%u fw_version=%lu rssi=%d",
      source, static_cast<unsigned>(potCount),
      static_cast<unsigned>(batteryMv),
      static_cast<unsigned long>(firmwareVersion), rssi);
  // Detailed value log for future debugging:
  // for (uint8_t i = 0; i < potCount; ++i) LOG("BT RX status soil[%u]=%u", i, soils[i]);
  ensureWorkerConfigsForMac(mac, potCount);
  return true;
}

void queueSleepRequestIfNeeded(const uint8_t mac[6]) {
  if (!gSleepRequestQueue) return;
  RuntimeSnapshot runtime{};
  getRuntimeSnapshot(runtime);
  if (!runtime.autoEnabled || runtime.state != SLEEPING) return;

  SleepRequest request{};
  memcpy(request.mac, mac, sizeof(request.mac));
  request.generation = runtime.modeGeneration;
  bool queued = xQueueSendToBack(gSleepRequestQueue, &request, 0) == pdTRUE;
  char source[13];
  macToHexLower(mac, source);
  LOG("BT RX sleep request source=%s queued=%u", source, queued ? 1u : 0u);
}

bool parseStatusBody(const uint8_t* body, size_t bodyLen,
                     uint16_t soils[MAX_POTS_PER_DEVICE],
                     uint8_t& potCount, uint16_t& batteryMv,
                     uint32_t& firmwareVersion, BtMessageId& requestId) {
  if (!body || bodyLen < 1 || body[0] != TYPE_STATUS) return false;
  const uint8_t* tlvs = body + 1;
  size_t tlvsLen = bodyLen - 1;
  const uint8_t* soilBytes = nullptr;
  uint8_t soilBytesLen = 0;
  bool hasFirmwareVersion = false;
  if (!btTlvReadRequiredU16(tlvs, tlvsLen, FIELD_BATT, batteryMv) ||
      !btTlvReadRequiredU8(tlvs, tlvsLen, FIELD_POT_COUNT, potCount) ||
      !btTlvReadRequiredBytes(tlvs, tlvsLen, FIELD_SOIL_LIST,
                              soilBytes, soilBytesLen) ||
      !btTlvReadOptionalU32(tlvs, tlvsLen, FIELD_FW_VERSION,
                            firmwareVersion, hasFirmwareVersion) ||
      !btTlvReadOptionalMessageId(tlvs, tlvsLen, FIELD_REQUEST_ID, requestId) ||
      potCount == 0 || potCount > MAX_POTS_PER_DEVICE ||
      soilBytesLen != static_cast<uint8_t>(potCount * 2u)) {
    return false;
  }
  for (size_t i = 0; i < potCount; ++i) {
    soils[i] = (static_cast<uint16_t>(soilBytes[i * 2]) << 8) |
               soilBytes[i * 2 + 1];
  }
  return true;
}

void parseAdvert(const uint8_t* data, size_t len, const NimBLEAdvertisedDevice* adv) {
  if (len < 6 || (memcmp(data, gThisMac, 6) != 0 &&
                  memcmp(data, BROADCAST_MAC, 6) != 0)) return;
  uint8_t targetMac[6];
  BtMessageId messageId{};
  const uint8_t* body = nullptr;
  size_t bodyLen = 0;
  uint8_t sourceMac[6];
  extract_src_mac(adv, sourceMac);
  char source[13];
  macToHexLower(sourceMac, source);
  if (!parse_bt_packet_header(data, len, targetMac, messageId, body, bodyLen)) {
    LOG("BT RX drop reason=decode_failed source=%s rssi=%d len=%u",
        source, adv->getRSSI(), static_cast<unsigned>(len));
    return;
  }
  uint8_t type = body[0];
  if (!isWorkerConfigured(sourceMac)) return;

  if (body[0] == TYPE_ACK && bodyLen == 1) {
    btCommonMarkAck(sourceMac, messageId);
    return;
  }

  if (type == TYPE_EVENT_OTA_READY && adv->isConnectable()) {
    BtMessageId requestId{};
    if (btTlvReadOptionalMessageId(body + 1, bodyLen - 1, FIELD_REQUEST_ID, requestId) &&
        requestId.sessionId) {
      btCommonMarkAck(sourceMac, requestId, TYPE_CMD_OTA_PREPARE);
    }
    return;
  }

  if (type == TYPE_STATUS) {
    uint16_t soils[MAX_POTS_PER_DEVICE] = {};
    uint8_t potCount = 0;
    uint16_t batteryMv = 0;
    uint32_t firmwareVersion = 0;
    BtMessageId requestId{};
    if (!parseStatusBody(body, bodyLen, soils, potCount, batteryMv,
                         firmwareVersion, requestId)) {
      LOG("BT RX drop reason=invalid_status source=%s id=%08lx%08lx:%lu",
          source, static_cast<unsigned long>(messageId.sessionId >> 32),
          static_cast<unsigned long>(messageId.sessionId & 0xFFFFFFFFULL),
          static_cast<unsigned long>(messageId.sequence));
      return;
    }
    bool updated = updateStatus(sourceMac, messageId, requestId, soils, potCount,
                                batteryMv, firmwareVersion, adv->getRSSI());
    btCommonQueueAck(sourceMac, messageId);
    if (requestId.sessionId) btCommonMarkAck(sourceMac, requestId, TYPE_CMD_PROBE);
    if (updated) queueSleepRequestIfNeeded(sourceMac);
    return;
  }

  if (type == TYPE_EVENT_WATER_DONE) {
    uint16_t potMask = 0;
    BtMessageId requestId{};
    if (!btTlvReadRequiredU16(body + 1, bodyLen - 1, FIELD_POT_MASK, potMask) ||
        !btTlvReadOptionalMessageId(body + 1, bodyLen - 1, FIELD_REQUEST_ID, requestId)) {
      LOG("BT RX drop reason=bad_water_done_tlv source=%s id=%08lx%08lx:%lu",
          source, static_cast<unsigned long>(messageId.sessionId >> 32),
          static_cast<unsigned long>(messageId.sessionId & 0xFFFFFFFFULL),
          static_cast<unsigned long>(messageId.sequence));
      return;
    }
    btCommonQueueAck(sourceMac, messageId);
    if (requestId.sessionId && wateringNotifyCompleted(sourceMac, potMask, requestId)) {
      btCommonMarkAck(sourceMac, requestId, TYPE_CMD_WATER);
    }
    return;
  }

  LOG("BT RX drop reason=unknown_type source=%s type=%s(0x%02x) id=%08lx%08lx:%lu",
      source, btTypeName(type), type,
      static_cast<unsigned long>(messageId.sessionId >> 32),
      static_cast<unsigned long>(messageId.sessionId & 0xFFFFFFFFULL),
      static_cast<unsigned long>(messageId.sequence));
}
}

void btMainBegin() {
  if (!gNodeMutex) gNodeMutex = xSemaphoreCreateMutex();
  if (!gSleepRequestQueue) {
    gSleepRequestQueue = xQueueCreate(MAX_WORKER_COUNT, sizeof(SleepRequest));
  }
  int workerCount = getWorkerConfigCount();
  for (int i = 0; i < workerCount; ++i) {
    WorkerConfig worker{};
    if (getWorkerConfigAt(i, worker)) btMainEnsureNodeExists(worker.mac);
  }

  esp_read_mac(gThisMac, ESP_MAC_BT);
  char self[13];
  macToHexLower(gThisMac, self);
  LOG("BT main init start mac=%s workers=%d", self, workerCount);
  NimBLEDevice::init("plant-main");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  if (!btCryptoInit()) {
    LOG("BT main init failed reason=crypto");
    return;
  }
  if (!btCommonInitSender()) {
    LOG("BT main init failed reason=sender");
    return;
  }

  btCommonSetAdvertHandler(parseAdvert);
  btCommonInstallScanCallbacks();
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setInterval(50);
  scan->setWindow(50);
  scan->setMaxResults(0);
  if (btCommonScanStart()) LOG("BT main scan started interval=50 window=50");
}

BtSendResult btMainSendCommand(const uint8_t targetMac[6],
                               const uint8_t* payload, size_t len,
                               int retries, uint32_t timeoutMs,
                               BtBeforeTransmitCb beforeTransmit,
                               void* context, uint32_t autoGeneration) {
  return btCommonSendCommand(targetMac, payload, len, retries, timeoutMs,
                             beforeTransmit, context, autoGeneration);
}

int btMainNodeCount() {
  if (!gNodeMutex) return 0;
  lockNodes();
  int count = gNodeCount;
  unlockNodes();
  return count;
}

bool btMainGetNodeAt(int index, WorkerNode& out) {
  if (!gNodeMutex) return false;
  lockNodes();
  bool valid = index >= 0 && index < gNodeCount;
  if (valid) out = gNodes[index];
  unlockNodes();
  return valid;
}

bool btMainGetNodeByMac(const uint8_t mac[6], WorkerNode& out) {
  if (!gNodeMutex || !mac) return false;
  lockNodes();
  int index = findNodeLocked(mac);
  if (index >= 0) out = gNodes[index];
  unlockNodes();
  return index >= 0;
}

bool btMainWaitForStatus(const uint8_t mac[6], uint32_t previousGeneration,
                         const BtMessageId& requestId, uint32_t timeoutMs,
                         WorkerNode& out) {
  int64_t deadline =
      esp_timer_get_time() + static_cast<int64_t>(timeoutMs) * 1000;
  for (;;) {
    if (btMainGetNodeByMac(mac, out) &&
        out.statusGeneration != previousGeneration &&
        (!out.statusRequestId.sessionId || sameMessageId(out.statusRequestId, requestId))) {
      return true;
    }
    if (esp_timer_get_time() >= deadline) return false;
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

void btMainMarkNodeWatered(const uint8_t mac[6], uint16_t potMask) {
  if (!gNodeMutex) return;
  int64_t nowUs = esp_timer_get_time();
  lockNodes();
  int index = findNodeLocked(mac);
  if (index >= 0) {
    for (int pot = 0; pot < MAX_POTS_PER_DEVICE; ++pot) {
      if (potMask & (1u << pot)) gNodes[index].lastWaterUs[pot] = nowUs;
    }
  }
  unlockNodes();
}

bool btMainTakeSleepRequest(uint8_t mac[6], uint32_t generation) {
  if (!gSleepRequestQueue || !mac) return false;
  SleepRequest request{};
  while (xQueueReceive(gSleepRequestQueue, &request, 0) == pdTRUE) {
    if (request.generation == generation) {
      memcpy(mac, request.mac, sizeof(request.mac));
      return true;
    }
  }
  return false;
}

void btMainEnsureNodeExists(const uint8_t mac[6]) {
  if (!mac) return;
  if (!gNodeMutex) gNodeMutex = xSemaphoreCreateMutex();
  lockNodes();
  if (findNodeLocked(mac) < 0 && gNodeCount < MAX_WORKER_COUNT) {
    WorkerNode& node = gNodes[gNodeCount++];
    memset(&node, 0, sizeof(node));
    memcpy(node.mac, mac, 6);
    node.lastRssi = 0x7FFF;
  }
  unlockNodes();
}

void btMainRemoveNodeByMac(const uint8_t mac[6]) {
  if (!gNodeMutex || !mac) return;
  lockNodes();
  int index = findNodeLocked(mac);
  if (index >= 0) {
    for (int i = index; i < gNodeCount - 1; ++i) gNodes[i] = gNodes[i + 1];
    --gNodeCount;
  }
  unlockNodes();
}
