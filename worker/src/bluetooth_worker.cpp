#include "BluetoothWorker.h"
#include "BluetoothTransport.h"
#include "BluetoothCrypto.h"
#include "Sensor.h"
#include "Utility.h"
#include "Valve.h"
#include "HardwareConfig.h"
#include "WorkerOtaService.h"

#include <NimBLEDevice.h>
#include <cstring>
#include <esp_mac.h>
#include <esp_sleep.h>
#include <inttypes.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#ifndef FW_VERSION
#error "FW_VERSION must be supplied by PlatformIO build_flags"
#endif

using namespace BT_TLV;

namespace {
constexpr size_t RECENT_COMMAND_COUNT = 16;
constexpr int64_t PAIRING_TIMEOUT_US = 300000000LL;
constexpr uint32_t MAX_SLEEP_SECONDS = 2419200;
constexpr uint16_t MAX_WATER_SECONDS = 60;

struct WorkerCommand {
  uint8_t sourceMac[6];
  BtMessageId messageId;
  uint8_t body[BT_TLV::MAX_BODY_SIZE];
  uint8_t bodyLen;
  bool replay;
  uint16_t completedWaterMask;
};

struct RecentCommand {
  uint8_t sourceMac[6];
  uint8_t type;
  BtMessageId id;
  uint16_t waterMask;
};

uint8_t gThisMac[6];
RTC_DATA_ATTR uint8_t gMainMac[6] = {};
RTC_DATA_ATTR RecentCommand gRecentCommands[RECENT_COMMAND_COUNT] = {};
RTC_DATA_ATTR size_t gNextRecentCommand = 0;
bool gCommandActive = false;
bool gWaterRunning = false;
BtMessageId gActiveCommandId = {};
BtMessageId gCachedProbeId = {};
BtBodyBuilder gCachedProbeStatus = {};
int64_t gLastCommunicationUs = 0;
QueueHandle_t gCommandQueue = nullptr;
portMUX_TYPE gWorkerStateMux = portMUX_INITIALIZER_UNLOCKED;

const char* btSendStatusName(BtSendStatus status) {
  switch (status) {
    case BtSendStatus::INVALID: return "INVALID";
    case BtSendStatus::QUEUE_FULL: return "QUEUE_FULL";
    case BtSendStatus::TRANSMIT_FAILED: return "TRANSMIT_FAILED";
    case BtSendStatus::SENT: return "SENT";
    case BtSendStatus::ACKED: return "ACKED";
    default: return "UNKNOWN";
  }
}

bool messageIdEqual(const BtMessageId& a, const BtMessageId& b) {
  return a.sessionId == b.sessionId && a.sequence == b.sequence;
}

bool copyMainMac(uint8_t out[6]) {
  portENTER_CRITICAL(&gWorkerStateMux);
  memcpy(out, gMainMac, 6);
  portEXIT_CRITICAL(&gWorkerStateMux);
  for (int i = 0; i < 6; ++i) {
    if (out[i] != 0) return true;
  }
  return false;
}

bool buildStatus(BtBodyBuilder& body, const BtMessageId* requestId = nullptr);

void markCommunication() {
  portENTER_CRITICAL(&gWorkerStateMux);
  gLastCommunicationUs = esp_timer_get_time();
  portEXIT_CRITICAL(&gWorkerStateMux);
}

bool parseWaterCommand(const uint8_t* body, size_t bodyLen,
                       uint16_t& potMask, uint16_t durations[WORKER_POT_COUNT],
                       size_t& durationCount) {
  if (!body || bodyLen < 1 || body[0] != TYPE_CMD_WATER) return false;
  const uint8_t* tlvs = body + 1;
  size_t tlvsLen = bodyLen - 1;
  if (!btTlvReadRequiredU16(tlvs, tlvsLen, FIELD_POT_MASK, potMask)) return false;
  const uint16_t allowedMask =
      WORKER_POT_COUNT >= 16 ? 0xFFFFu :
      static_cast<uint16_t>((1u << WORKER_POT_COUNT) - 1u);
  if (potMask == 0 || (potMask & ~allowedMask) != 0) return false;
  if (!btTlvReadRequiredU16Array(tlvs, tlvsLen, FIELD_DURATION_LIST,
                                 durations, WORKER_POT_COUNT, durationCount)) {
    return false;
  }
  if (durationCount != static_cast<size_t>(__builtin_popcount(potMask))) return false;
  for (size_t i = 0; i < durationCount; ++i) {
    if (durations[i] == 0 || durations[i] > MAX_WATER_SECONDS) return false;
  }
  return true;
}

bool validateCommand(const uint8_t* body, size_t bodyLen) {
  if (!body || bodyLen == 0) return false;
  if (body[0] == TYPE_CMD_PROBE) return bodyLen == 1;
  if (body[0] == TYPE_CMD_SLEEP) {
    uint32_t seconds = 0;
    return btTlvReadRequiredU32(body + 1, bodyLen - 1,
                                FIELD_SLEEP_SEC, seconds) &&
           seconds > 0 && seconds <= MAX_SLEEP_SECONDS;
  }
  if (body[0] == TYPE_CMD_WATER) {
    uint16_t mask = 0;
    uint16_t durations[WORKER_POT_COUNT] = {};
    size_t count = 0;
    return parseWaterCommand(body, bodyLen, mask, durations, count);
  }
  if (body[0] == TYPE_CMD_OTA_PREPARE) return bodyLen == 1;
  return false;
}

const RecentCommand* findRecentCommand(const uint8_t mac[6], const BtMessageId& id) {
  for (const RecentCommand& recent : gRecentCommands) {
    if (messageIdEqual(recent.id, id) && memcmp(recent.sourceMac, mac, 6) == 0) {
      return &recent;
    }
  }
  return nullptr;
}

void rememberCommand(const WorkerCommand& command, uint16_t waterMask = 0) {
  portENTER_CRITICAL(&gWorkerStateMux);
  RecentCommand& recent = gRecentCommands[gNextRecentCommand];
  memcpy(recent.sourceMac, command.sourceMac, 6);
  recent.type = command.body[0];
  recent.id = command.messageId;
  recent.waterMask = waterMask;
  gNextRecentCommand = (gNextRecentCommand + 1) % RECENT_COMMAND_COUNT;
  portEXIT_CRITICAL(&gWorkerStateMux);
}

void sendWaterDone(const WorkerCommand& command, uint16_t potMask) {
  BtBodyBuilder done;
  btBodyBegin(done, TYPE_EVENT_WATER_DONE);
  if (!btTlvAppendU16(done, FIELD_POT_MASK, potMask) ||
      !btTlvAppendMessageId(done, FIELD_REQUEST_ID, command.messageId)) return;
  BtSendResult result = BtTransport::sendCommand(command.sourceMac, done.data, done.len, 2, 700);
  LOG("BT worker water done mask=0x%04x status=%s",
      static_cast<unsigned>(potMask), btSendStatusName(result.status));
}

void executeWaterCommand(const WorkerCommand& command) {
  uint16_t potMask = 0;
  uint16_t durations[WORKER_POT_COUNT] = {};
  size_t durationCount = 0;
  if (!parseWaterCommand(command.body, command.bodyLen,
                         potMask, durations, durationCount)) {
    LOG("BT worker water parse failed id=%08lx%08lx:%lu",
        static_cast<unsigned long>(command.messageId.sessionId >> 32),
        static_cast<unsigned long>(command.messageId.sessionId & 0xFFFFFFFFULL),
        static_cast<unsigned long>(command.messageId.sequence));
    return;
  }

  char source[13];
  macToHexLower(command.sourceMac, source);
  LOG("BT worker water start source=%s mask=0x%04x duration_count=%u id=%08lx%08lx:%lu",
      source, static_cast<unsigned>(potMask), static_cast<unsigned>(durationCount),
      static_cast<unsigned long>(command.messageId.sessionId >> 32),
      static_cast<unsigned long>(command.messageId.sessionId & 0xFFFFFFFFULL),
      static_cast<unsigned long>(command.messageId.sequence));
  // Detailed value log for future debugging:
  // for (size_t i = 0; i < durationCount; ++i) LOG("BT worker water duration[%u]=%u", i, durations[i]);
  portENTER_CRITICAL(&gWorkerStateMux);
  gWaterRunning = true;
  portEXIT_CRITICAL(&gWorkerStateMux);
  size_t durationIndex = 0;
  for (int pot = 0; pot < WORKER_POT_COUNT; ++pot) {
    if ((potMask & (1u << pot)) == 0) continue;
    uint16_t seconds = durations[durationIndex++];
    LOG("BT worker valve on request pot=%d seconds=%u", pot,
        static_cast<unsigned>(seconds));
    if (!valveSetMask(static_cast<uint16_t>(1u << pot))) return;
    vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(seconds) * 1000u));
    valveSetMask(0);
    LOG("BT worker valve off pot=%d", pot);
    vTaskDelay(pdMS_TO_TICKS(50));
  }

  rememberCommand(command, potMask);
  sendWaterDone(command, potMask);
}

void runCommand(const WorkerCommand& command) {
  if (valveIsShuttingDown()) return;
  const uint8_t type = command.body[0];
  if (type == TYPE_CMD_PROBE) {
    if (!messageIdEqual(command.messageId, gCachedProbeId)) {
      if (!buildStatus(gCachedProbeStatus, &command.messageId)) return;
      gCachedProbeId = command.messageId;
    }
    if (!command.replay) rememberCommand(command);
    BtTransport::sendCommand(command.sourceMac, gCachedProbeStatus.data,
                        gCachedProbeStatus.len, 2, 700);
    return;
  }
  if (command.replay) {
    sendWaterDone(command, command.completedWaterMask);
    return;
  }

  BtSendResult ack = BtTransport::sendAckAndWait(command.sourceMac, command.messageId);
  if (!ack.transmissionStarted || valveIsShuttingDown()) return;
  if (type == TYPE_CMD_WATER) {
    executeWaterCommand(command);
    return;
  }
  if (type == TYPE_CMD_OTA_PREPARE) {
    workerOtaOpenWindow(command.sourceMac, command.messageId, 120000);
    return;
  }

  uint32_t seconds = 0;
  if (!btTlvReadRequiredU32(command.body + 1, command.bodyLen - 1, FIELD_SLEEP_SEC, seconds)) return;
  if (!valveSetMask(0)) return;
  rememberCommand(command);
  esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(seconds) * 1000000ULL);
  esp_deep_sleep_start();
}

void workerControlTask(void*) {
  WorkerCommand command{};
  for (;;) {
    if (xQueueReceive(gCommandQueue, &command, portMAX_DELAY) != pdTRUE) continue;
    runCommand(command);
    portENTER_CRITICAL(&gWorkerStateMux);
    gCommandActive = false;
    gWaterRunning = false;
    gLastCommunicationUs = esp_timer_get_time();
    portEXIT_CRITICAL(&gWorkerStateMux);
  }
}

void parseAdvert(const uint8_t* data, size_t len, const NimBLEAdvertisedDevice* adv) {
  if (valveIsShuttingDown() || len < 6 || memcmp(data, gThisMac, 6) != 0) return;
  uint8_t targetMac[6];
  BtMessageId messageId{};
  uint8_t body[BT_TLV::MAX_BODY_SIZE];
  size_t bodyLen = 0;
  if (!BT_TLV::decodePacket(data, len, targetMac, messageId, body, bodyLen) ||
      !messageId.sessionId || !messageId.sequence) return;

  uint8_t sourceMac[6];
  BtTransport::getSourceMac(adv, sourceMac);
  uint8_t pairedMac[6];
  bool paired = copyMainMac(pairedMac);
  if (paired && memcmp(sourceMac, pairedMac, 6) != 0) return;
  if (body[0] == TYPE_ACK && bodyLen == 1) {
    BtTransport::markAck(sourceMac, messageId);
    return;
  }
  if (!validateCommand(body, bodyLen)) return;

  WorkerCommand command{};
  bool queue = false;
  bool reack = false;
  portENTER_CRITICAL(&gWorkerStateMux);
  const uint8_t emptyMac[6] = {};
  if (memcmp(gMainMac, emptyMac, 6) == 0 || memcmp(gMainMac, sourceMac, 6) == 0) {
    const RecentCommand* recent = findRecentCommand(sourceMac, messageId);
    bool hasReply = recent && (recent->type == TYPE_CMD_PROBE || recent->waterMask);
    if (gCommandActive) {
      reack = gWaterRunning && messageIdEqual(gActiveCommandId, messageId);
    } else if (recent && !hasReply) {
      reack = true;
    } else {
      gCommandActive = true;
      gActiveCommandId = messageId;
      command.replay = recent != nullptr;
      command.completedWaterMask = recent ? recent->waterMask : 0;
      memcpy(gMainMac, sourceMac, 6);
      queue = true;
    }
    if (queue || reack) gLastCommunicationUs = esp_timer_get_time();
  }
  portEXIT_CRITICAL(&gWorkerStateMux);

  if (reack) BtTransport::queueAck(sourceMac, messageId);
  if (!queue) return;

  memcpy(command.sourceMac, sourceMac, 6);
  command.messageId = messageId;
  memcpy(command.body, body, bodyLen);
  command.bodyLen = static_cast<uint8_t>(bodyLen);
  if (xQueueSend(gCommandQueue, &command, 0) != pdTRUE) {
    portENTER_CRITICAL(&gWorkerStateMux);
    gCommandActive = false;
    portEXIT_CRITICAL(&gWorkerStateMux);
    LOG("BT RX command queue full");
  }
}
}

bool mainMacIsSet() {
  uint8_t mac[6];
  return copyMainMac(mac);
}

void btWorkerExpirePairing() {
  bool expired = false;
  portENTER_CRITICAL(&gWorkerStateMux);
  if (!gCommandActive && gLastCommunicationUs != 0 &&
      esp_timer_get_time() - gLastCommunicationUs >= PAIRING_TIMEOUT_US) {
    memset(gMainMac, 0, sizeof(gMainMac));
    gLastCommunicationUs = 0;
    expired = true;
  }
  portEXIT_CRITICAL(&gWorkerStateMux);
  if (expired) LOG("BT worker main pairing expired");
}

namespace {
bool buildStatus(BtBodyBuilder& body, const BtMessageId* requestId) {
  WorkerSensorSnapshot snapshot{};
  if (!getWorkerSensorSnapshot(snapshot)) {
    return false;
  }

  btBodyBegin(body, TYPE_STATUS);
  if (!btTlvAppendU16(body, FIELD_BATT, snapshot.batteryMv) ||
      !btTlvAppendU8(body, FIELD_POT_COUNT, WORKER_POT_COUNT) ||
      !btTlvAppendU32(body, FIELD_FW_VERSION, FW_VERSION)) {
    return false;
  }
  uint8_t soilBytes[WORKER_POT_COUNT * 2];
  for (size_t i = 0; i < WORKER_POT_COUNT; ++i) {
    soilBytes[i * 2] = static_cast<uint8_t>(snapshot.soils[i] >> 8);
    soilBytes[i * 2 + 1] = static_cast<uint8_t>(snapshot.soils[i]);
  }
  return btTlvAppend(body, FIELD_SOIL_LIST, soilBytes, sizeof(soilBytes)) &&
         (!requestId || btTlvAppendMessageId(body, FIELD_REQUEST_ID, *requestId));
}
}

void btWorkerAdvertiseStatus() {
  BtBodyBuilder body;
  if (!buildStatus(body)) return;
  uint8_t target[6];
  if (!copyMainMac(target)) memcpy(target, BROADCAST_MAC, 6);
  char targetText[13];
  macToHexLower(target, targetText);
  LOG("BT worker status send target=%s pots=%u fw_version=%lu",
      targetText, static_cast<unsigned>(WORKER_POT_COUNT),
      static_cast<unsigned long>(FW_VERSION));
  // Detailed value log for future debugging:
  // for (size_t i = 0; i < WORKER_POT_COUNT; ++i) LOG("BT worker status soil[%u]=%u", i, snapshot.soils[i]);
  BtSendResult result = BtTransport::sendCommand(target, body.data, body.len, 2, 700);
  LOG("BT worker status result target=%s status=%s id=%08lx%08lx:%lu",
      targetText, btSendStatusName(result.status),
      static_cast<unsigned long>(result.messageId.sessionId >> 32),
      static_cast<unsigned long>(result.messageId.sessionId & 0xFFFFFFFFULL),
      static_cast<unsigned long>(result.messageId.sequence));
}

void btWorkerBegin() {
  esp_read_mac(gThisMac, ESP_MAC_BT);
  char self[13];
  macToHexLower(gThisMac, self);
  uint8_t pairedMac[6];
  bool paired = copyMainMac(pairedMac);
  char pairedText[13];
  macToHexLower(paired ? pairedMac : BROADCAST_MAC, pairedText);
  LOG("BT worker init start mac=%s paired=%u paired_main=%s",
      self, paired ? 1u : 0u, pairedText);
  if (paired) markCommunication();
  NimBLEDevice::init("plant-worker");
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);

  if (!btCryptoInit()) {
    LOG("BT worker init failed reason=crypto");
    return;
  }
  if (!BtTransport::initSender()) {
    LOG("BT worker init failed reason=sender");
    return;
  }
  workerOtaServiceBegin();
  gCommandQueue = xQueueCreate(1, sizeof(WorkerCommand));
  if (!gCommandQueue) {
    LOG("BT worker init failed reason=command_queue");
    return;
  }
  if (xTaskCreate(workerControlTask, "workerControl", 4096, nullptr, 3, nullptr) != pdPASS) {
    LOG("BT worker init failed reason=control_task");
    return;
  }

  BtTransport::setAdvertHandler(parseAdvert);
  BtTransport::installScanCallbacks();
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setInterval(150);
  scan->setWindow(50);
  scan->setMaxResults(0);
  if (BtTransport::startScan()) LOG("BT worker scan started interval=150 window=50");
}
