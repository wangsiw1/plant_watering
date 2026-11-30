#include "WorkerCommands.h"

#include "BluetoothTransport.h"
#include "HardwareConfig.h"
#include "Utility.h"
#include "Valve.h"
#include "WorkerOtaService.h"
#include "WorkerReports.h"

#include <cstring>
#include <esp_sleep.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

namespace WorkerCommands {
namespace {
using namespace BT_TLV;

constexpr int64_t PAIRING_TIMEOUT_US = 300000000LL;
constexpr uint32_t MAX_SLEEP_SECONDS = 2419200;
constexpr uint16_t MAX_WATER_SECONDS = 60;
constexpr size_t RECENT_COMMAND_COUNT = 16;
constexpr uint8_t NO_CONTROLLER[6] = {};

struct Command {
  uint8_t sourceMac[6];
  BtMessageId id;
  uint8_t type;
  uint32_t sleepSeconds;
  uint16_t potMask;
  uint16_t durations[WORKER_POT_COUNT];
  bool replay;
};

struct RecentCommand {
  uint8_t sourceMac[6];
  uint8_t type;
  BtMessageId id;
  uint16_t waterMask;
};

enum class Phase { Idle, Processing, Watering };
enum class Admission { Ignore, RepeatAck, Queue };

RTC_DATA_ATTR uint8_t gControllerMac[6] = {};
RTC_DATA_ATTR RecentCommand gRecentCommands[RECENT_COMMAND_COUNT] = {};
RTC_DATA_ATTR size_t gNextRecentCommand = 0;
portMUX_TYPE gStateMux = portMUX_INITIALIZER_UNLOCKED;
Phase gPhase = Phase::Idle;
BtMessageId gActiveId{};
int64_t gLastCommunicationUs = 0;
QueueHandle_t gCommandQueue = nullptr;

bool sameId(const BtMessageId& a, const BtMessageId& b) {
  return a.sessionId == b.sessionId && a.sequence == b.sequence;
}

bool decodeCommand(const uint8_t* body, size_t length, Command& command) {
  if (!body || !length || length > MAX_BODY_SIZE) return false;
  command.type = body[0];
  const uint8_t* fields = body + 1;
  size_t fieldBytes = length - 1;
  switch (command.type) {
    case TYPE_CMD_PROBE:
    case TYPE_CMD_OTA_PREPARE:
      return fieldBytes == 0;
    case TYPE_CMD_SLEEP:
      return btTlvReadRequiredU32(fields, fieldBytes, FIELD_SLEEP_SEC, command.sleepSeconds) &&
             command.sleepSeconds > 0 && command.sleepSeconds <= MAX_SLEEP_SECONDS;
    case TYPE_CMD_WATER: {
      constexpr uint16_t allowedMask = static_cast<uint16_t>((1u << WORKER_POT_COUNT) - 1u);
      size_t count = 0;
      if (!btTlvReadRequiredU16(fields, fieldBytes, FIELD_POT_MASK, command.potMask) ||
          !command.potMask || (command.potMask & ~allowedMask) ||
          !btTlvReadRequiredU16Array(fields, fieldBytes, FIELD_DURATION_LIST,
                                     command.durations, WORKER_POT_COUNT, count) ||
          count != static_cast<size_t>(__builtin_popcount(command.potMask))) return false;
      for (size_t i = 0; i < count; ++i) {
        if (!command.durations[i] || command.durations[i] > MAX_WATER_SECONDS) return false;
      }
      return true;
    }
    default:
      return false;
  }
}

// Called with gStateMux held. Pairing, retry lookup and reserving the task are one decision.
Admission admitLocked(Command& command) {
  if (memcmp(gControllerMac, NO_CONTROLLER, 6) != 0 &&
      memcmp(gControllerMac, command.sourceMac, 6) != 0) return Admission::Ignore;

  if (gPhase != Phase::Idle) {
    if (gPhase == Phase::Watering && sameId(command.id, gActiveId)) return Admission::RepeatAck;
    return Admission::Ignore;
  }
  for (const RecentCommand& recent : gRecentCommands) {
    if (!sameId(recent.id, command.id) || memcmp(recent.sourceMac, command.sourceMac, 6) != 0) {
      continue;
    }
    if (recent.type != TYPE_CMD_PROBE && !recent.waterMask) return Admission::RepeatAck;
    command.replay = true;
    command.potMask = recent.waterMask;
    break;
  }
  memcpy(gControllerMac, command.sourceMac, 6);
  gActiveId = command.id;
  gPhase = Phase::Processing;
  return Admission::Queue;
}

void rememberCommand(const Command& command) {
  portENTER_CRITICAL(&gStateMux);
  RecentCommand& recent = gRecentCommands[gNextRecentCommand];
  memcpy(recent.sourceMac, command.sourceMac, 6);
  recent.type = command.type;
  recent.id = command.id;
  recent.waterMask = command.potMask;
  gNextRecentCommand = (gNextRecentCommand + 1) % RECENT_COMMAND_COUNT;
  portEXIT_CRITICAL(&gStateMux);
}

void executeWater(const Command& command) {
  char source[13];
  macToHexLower(command.sourceMac, source);
  LOG("BT worker water start source=%s mask=0x%04x duration_count=%u id=%08lx%08lx:%lu",
      source, static_cast<unsigned>(command.potMask),
      static_cast<unsigned>(__builtin_popcount(command.potMask)),
      static_cast<unsigned long>(command.id.sessionId >> 32),
      static_cast<unsigned long>(command.id.sessionId & 0xFFFFFFFFULL),
      static_cast<unsigned long>(command.id.sequence));
  portENTER_CRITICAL(&gStateMux);
  gPhase = Phase::Watering;
  portEXIT_CRITICAL(&gStateMux);
  size_t durationIndex = 0;
  for (int pot = 0; pot < WORKER_POT_COUNT; ++pot) {
    if ((command.potMask & (1u << pot)) == 0) continue;
    uint16_t seconds = command.durations[durationIndex++];
    LOG("BT worker valve on request pot=%d seconds=%u", pot, static_cast<unsigned>(seconds));
    if (!valveSetMask(static_cast<uint16_t>(1u << pot))) return;
    vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(seconds) * 1000u));
    valveSetMask(0);
    LOG("BT worker valve off pot=%d", pot);
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  rememberCommand(command);
  WorkerReports::sendWaterDone(command.sourceMac, command.id, command.potMask);
}

void execute(const Command& command) {
  if (valveIsShuttingDown()) return;
  if (command.type == TYPE_CMD_PROBE) {
    if (WorkerReports::replyToProbe(command.sourceMac, command.id) && !command.replay) {
      rememberCommand(command);
    }
    return;
  }
  if (command.replay) {
    WorkerReports::sendWaterDone(command.sourceMac, command.id, command.potMask);
    return;
  }

  BtSendResult ack = BtTransport::sendAckAndWait(command.sourceMac, command.id);
  if (!ack.transmissionStarted || valveIsShuttingDown()) return;
  switch (command.type) {
    case TYPE_CMD_WATER:
      executeWater(command);
      return;
    case TYPE_CMD_OTA_PREPARE:
      workerOtaOpenWindow(command.sourceMac, command.id, 120000);
      return;
    case TYPE_CMD_SLEEP:
      if (!valveSetMask(0)) return;
      rememberCommand(command);
      esp_sleep_enable_timer_wakeup(static_cast<uint64_t>(command.sleepSeconds) * 1000000ULL);
      esp_deep_sleep_start();
      return;
  }
}

void controlTask(void*) {
  Command command{};
  for (;;) {
    if (xQueueReceive(gCommandQueue, &command, portMAX_DELAY) != pdTRUE) continue;
    execute(command);
    portENTER_CRITICAL(&gStateMux);
    gPhase = Phase::Idle;
    gLastCommunicationUs = esp_timer_get_time();
    portEXIT_CRITICAL(&gStateMux);
  }
}
}  // namespace

bool begin() {
  static bool started = false;
  if (started) return true;
  if (!gCommandQueue) gCommandQueue = xQueueCreate(1, sizeof(Command));
  if (!gCommandQueue) {
    LOG("BT worker init failed reason=command_queue");
    return false;
  }
  started = xTaskCreate(controlTask, "workerControl", 4096, nullptr, 3, nullptr) == pdPASS;
  if (!started) LOG("BT worker init failed reason=control_task");
  return started;
}

void receive(const uint8_t sourceMac[6], const BtMessageId& id,
             const uint8_t* body, size_t length) {
  Command command{};
  if (!decodeCommand(body, length, command)) return;
  memcpy(command.sourceMac, sourceMac, 6);
  command.id = id;
  portENTER_CRITICAL(&gStateMux);
  Admission action = admitLocked(command);
  if (action != Admission::Ignore) gLastCommunicationUs = esp_timer_get_time();
  portEXIT_CRITICAL(&gStateMux);

  if (action == Admission::RepeatAck) {
    BtTransport::queueAck(sourceMac, id);
  } else if (action == Admission::Queue && xQueueSend(gCommandQueue, &command, 0) != pdTRUE) {
    portENTER_CRITICAL(&gStateMux);
    gPhase = Phase::Idle;
    portEXIT_CRITICAL(&gStateMux);
    LOG("BT RX command queue full");
  }
}

bool copyPairedController(uint8_t controllerMac[6]) {
  portENTER_CRITICAL(&gStateMux);
  memcpy(controllerMac, gControllerMac, 6);
  portEXIT_CRITICAL(&gStateMux);
  return memcmp(controllerMac, NO_CONTROLLER, 6) != 0;
}

bool restorePairing(uint8_t controllerMac[6]) {
  portENTER_CRITICAL(&gStateMux);
  memcpy(controllerMac, gControllerMac, 6);
  bool paired = memcmp(controllerMac, NO_CONTROLLER, 6) != 0;
  if (paired) gLastCommunicationUs = esp_timer_get_time();
  portEXIT_CRITICAL(&gStateMux);
  return paired;
}

void expireIdlePairing() {
  portENTER_CRITICAL(&gStateMux);
  bool expired = gPhase == Phase::Idle && gLastCommunicationUs != 0 &&
                 esp_timer_get_time() - gLastCommunicationUs >= PAIRING_TIMEOUT_US;
  if (expired) {
    memset(gControllerMac, 0, sizeof(gControllerMac));
    gLastCommunicationUs = 0;
  }
  portEXIT_CRITICAL(&gStateMux);
  if (expired) LOG("BT worker main pairing expired");
}
}  // namespace WorkerCommands
