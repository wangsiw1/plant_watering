#include "BluetoothMain.h"
#include "AutomaticCommand.h"
#include "BluetoothCrypto.h"
#include "WateringManager.h"
#include "Pump.h"
#include "WorkerRegistry.h"

#include <NimBLEDevice.h>
#include <cstring>
#include <esp_mac.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

using namespace BT_TLV;

namespace {
uint8_t gThisMac[6];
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

bool sameMessageId(const BtMessageId& a, const BtMessageId& b) {
  return a.sessionId == b.sessionId && a.sequence == b.sequence;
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

bool parseStatusBody(const uint8_t* body, size_t bodyLen, WorkerStatus& status) {
  if (!body || bodyLen < 1 || body[0] != TYPE_STATUS) return false;
  const uint8_t* tlvs = body + 1;
  size_t tlvsLen = bodyLen - 1;
  const uint8_t* soilBytes = nullptr;
  uint8_t soilBytesLen = 0;
  bool hasFirmwareVersion = false;
  if (!btTlvReadRequiredU16(tlvs, tlvsLen, FIELD_BATT, status.batteryMv) ||
      !btTlvReadRequiredU8(tlvs, tlvsLen, FIELD_POT_COUNT, status.potCount) ||
      !btTlvReadRequiredBytes(tlvs, tlvsLen, FIELD_SOIL_LIST,
                              soilBytes, soilBytesLen) ||
      !btTlvReadOptionalU32(tlvs, tlvsLen, FIELD_FW_VERSION,
                            status.firmwareVersion, hasFirmwareVersion) ||
      !btTlvReadOptionalMessageId(tlvs, tlvsLen, FIELD_REQUEST_ID, status.requestId) ||
      status.potCount == 0 || status.potCount > MAX_POTS_PER_DEVICE ||
      soilBytesLen != static_cast<uint8_t>(status.potCount * 2u)) {
    return false;
  }
  for (size_t i = 0; i < status.potCount; ++i) {
    status.soils[i] = (static_cast<uint16_t>(soilBytes[i * 2]) << 8) |
                      soilBytes[i * 2 + 1];
  }
  return true;
}

void parseAdvert(const uint8_t* data, size_t len, const NimBLEAdvertisedDevice* adv) {
  if (len < 6 || (memcmp(data, gThisMac, 6) != 0 &&
                  memcmp(data, BROADCAST_MAC, 6) != 0)) return;
  uint8_t targetMac[6];
  BtMessageId messageId{};
  uint8_t body[BT_TLV::MAX_BODY_SIZE];
  size_t bodyLen = 0;
  uint8_t sourceMac[6];
  BtTransport::getSourceMac(adv, sourceMac);
  char source[13];
  macToHexLower(sourceMac, source);
  if (!BT_TLV::decodePacket(data, len, targetMac, messageId, body, bodyLen)) {
    LOG("BT RX drop reason=decode_failed source=%s rssi=%d len=%u",
        source, adv->getRSSI(), static_cast<unsigned>(len));
    return;
  }
  uint8_t type = body[0];
  if (!isWorkerConfigured(sourceMac)) return;

  if (body[0] == TYPE_ACK && bodyLen == 1) {
    BtTransport::markAck(sourceMac, messageId);
    return;
  }

  if (type == TYPE_EVENT_OTA_READY && adv->isConnectable()) {
    BtMessageId requestId{};
    if (btTlvReadOptionalMessageId(body + 1, bodyLen - 1, FIELD_REQUEST_ID, requestId) &&
        requestId.sessionId) {
      BtTransport::markAck(sourceMac, requestId, TYPE_CMD_OTA_PREPARE);
    }
    return;
  }

  if (type == TYPE_STATUS) {
    WorkerStatus status{};
    status.messageId = messageId;
    status.rssi = adv->getRSSI();
    if (!parseStatusBody(body, bodyLen, status)) {
      LOG("BT RX drop reason=invalid_status source=%s id=%08lx%08lx:%lu",
          source, static_cast<unsigned long>(messageId.sessionId >> 32),
          static_cast<unsigned long>(messageId.sessionId & 0xFFFFFFFFULL),
          static_cast<unsigned long>(messageId.sequence));
      return;
    }
    WorkerStatusResult result = recordWorkerStatus(sourceMac, status, esp_timer_get_time());
    if (result == WorkerStatusResult::Unregistered) return;
    BtTransport::queueAck(sourceMac, messageId);
    if (status.requestId.sessionId) {
      BtTransport::markAck(sourceMac, status.requestId, TYPE_CMD_PROBE);
    }
    if (result == WorkerStatusResult::Accepted) {
      LOG("BT RX status update source=%s pots=%u batt_mv=%u fw_version=%lu rssi=%d",
          source, static_cast<unsigned>(status.potCount),
          static_cast<unsigned>(status.batteryMv),
          static_cast<unsigned long>(status.firmwareVersion), status.rssi);
      queueSleepRequestIfNeeded(sourceMac);
    }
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
    BtTransport::queueAck(sourceMac, messageId);
    if (requestId.sessionId && wateringNotifyCompleted(sourceMac, potMask, requestId)) {
      BtTransport::markAck(sourceMac, requestId, TYPE_CMD_WATER);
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
  if (!gSleepRequestQueue) {
    gSleepRequestQueue = xQueueCreate(MAX_WORKER_COUNT, sizeof(SleepRequest));
  }
  esp_read_mac(gThisMac, ESP_MAC_BT);
  char self[13];
  macToHexLower(gThisMac, self);
  LOG("BT main init start mac=%s workers=%d", self, getWorkerConfigCount());
  NimBLEDevice::init("plant-main");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  if (!btCryptoInit()) {
    LOG("BT main init failed reason=crypto");
    return;
  }
  if (!BtTransport::initSender()) {
    LOG("BT main init failed reason=sender");
    return;
  }

  BtTransport::setAdvertHandler(parseAdvert);
  BtTransport::installScanCallbacks();
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setInterval(50);
  scan->setWindow(50);
  scan->setMaxResults(0);
  if (BtTransport::startScan()) LOG("BT main scan started interval=50 window=50");
}

BtSendResult btMainSendCommand(const uint8_t targetMac[6],
                               const uint8_t* payload, size_t len,
                               int retries, uint32_t timeoutMs,
                               BtBeforeTransmitCb beforeTransmit,
                               void* context, uint32_t autoGeneration) {
  if (!autoGeneration || !payload || !len) {
    return BtTransport::sendCommand(targetMac, payload, len, retries, timeoutMs,
                                    beforeTransmit, context);
  }
  AutomaticCommand guard(autoGeneration, payload[0]);
  return BtTransport::sendCommand(targetMac, payload, len, retries, timeoutMs,
                                  beforeTransmit, context, &guard);
}

bool btMainWaitForStatus(const uint8_t mac[6], uint32_t previousGeneration,
                         const BtMessageId& requestId, uint32_t timeoutMs,
                         WorkerNode& out) {
  int64_t deadline =
      esp_timer_get_time() + static_cast<int64_t>(timeoutMs) * 1000;
  for (;;) {
    if (getWorkerNode(mac, out) &&
        out.statusGeneration != 0 &&
        out.statusGeneration != previousGeneration &&
        (!out.status.requestId.sessionId || sameMessageId(out.status.requestId, requestId))) {
      return true;
    }
    if (esp_timer_get_time() >= deadline) return false;
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

bool btMainTakeSleepRequest(uint8_t mac[6], uint32_t generation) {
  if (!gSleepRequestQueue || !mac) return false;
  SleepRequest request{};
  while (xQueueReceive(gSleepRequestQueue, &request, 0) == pdTRUE) {
    if (request.generation == generation && isWorkerConfigured(request.mac)) {
      memcpy(mac, request.mac, sizeof(request.mac));
      return true;
    }
  }
  return false;
}
