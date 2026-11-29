#include "WateringManager.h"
#include "AutoWateringPolicy.h"
#include "ClockManager.h"
#include "Pump.h"
#include "BluetoothMain.h"
#include "BluetoothCommon.h"
#include "Sensor.h"
#include "Utility.h"
#include "Settings.h"
#include "WorkerRegistry.h"

#include <cstring>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

namespace {
constexpr UBaseType_t MANUAL_QUEUE_LEN = 4;
constexpr uint32_t WATER_ACK_TIMEOUT_MS = 700;
constexpr uint32_t MIN_CORRELATED_WATER_FIRMWARE = 6;
constexpr uint32_t WATER_COMPLETION_MARGIN_SECONDS = 5;

struct WaterRequest {
  uint8_t mac[6];
  uint16_t potMask;
  uint16_t durations[MAX_POTS_PER_DEVICE];
  uint8_t durationCount;
};

QueueHandle_t gManualQueue = nullptr;
portMUX_TYPE gCompletionMux = portMUX_INITIALIZER_UNLOCKED;
uint8_t gActiveMac[6] = {};
uint16_t gActiveMask = 0;
bool gCompleted = false;
uint32_t gActiveGeneration = 0;
BtMessageId gActiveRequestId = {};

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

void beginCompletionWait(const uint8_t mac[6], uint16_t mask, uint32_t generation) {
  portENTER_CRITICAL(&gCompletionMux);
  memcpy(gActiveMac, mac, 6);
  gActiveMask = mask;
  gActiveGeneration = generation;
  gCompleted = false;
  gActiveRequestId = {};
  portEXIT_CRITICAL(&gCompletionMux);
  char target[13];
  macToHexLower(mac, target);
  LOG("Watering completion wait begin worker=%s mask=0x%04x",
      target, static_cast<unsigned>(mask));
}

void recordWaterRequestId(const BtMessageId& id, void*) {
  portENTER_CRITICAL(&gCompletionMux);
  gActiveRequestId = id;
  portEXIT_CRITICAL(&gCompletionMux);
}

bool completionReceived() {
  portENTER_CRITICAL(&gCompletionMux);
  bool completed = gCompleted;
  portEXIT_CRITICAL(&gCompletionMux);
  return completed;
}

void endCompletionWait() {
  portENTER_CRITICAL(&gCompletionMux);
  memset(gActiveMac, 0, sizeof(gActiveMac));
  gActiveMask = 0;
  gActiveRequestId = {};
  gCompleted = false;
  portEXIT_CRITICAL(&gCompletionMux);
  LOG("Watering completion wait end");
}
}

void wateringManagerInit() {
  if (!gManualQueue) {
    gManualQueue = xQueueCreate(MANUAL_QUEUE_LEN, sizeof(WaterRequest));
  }
}

bool wateringWorkerSupportsCompletion(const uint8_t mac[6]) {
  WorkerNode node{};
  return getWorkerNode(mac, node) &&
         node.status.firmwareVersion >= MIN_CORRELATED_WATER_FIRMWARE;
}

bool wateringQueueManual(const uint8_t mac[6], uint16_t potMask,
                         const uint16_t* durations, size_t durationCount) {
  if (!gManualQueue || !mac || !durations || potMask == 0 ||
      durationCount == 0 || durationCount > MAX_POTS_PER_DEVICE ||
      durationCount != static_cast<size_t>(__builtin_popcount(potMask))) {
    LOG("Watering manual queue rejected reason=invalid_input queue=%p mac=%p mask=0x%04x duration_count=%u",
        gManualQueue, mac, static_cast<unsigned>(potMask),
        static_cast<unsigned>(durationCount));
    return false;
  }
  WaterRequest request{};
  memcpy(request.mac, mac, 6);
  request.potMask = potMask;
  request.durationCount = durationCount;
  for (size_t i = 0; i < durationCount; ++i) {
    if (durations[i] == 0 || durations[i] > 60) {
      char target[13];
      macToHexLower(mac, target);
      LOG("Watering manual queue rejected reason=bad_duration worker=%s index=%u value=%u",
          target, static_cast<unsigned>(i), static_cast<unsigned>(durations[i]));
      return false;
    }
    request.durations[i] = durations[i];
  }
  bool queued = xQueueSend(gManualQueue, &request, 0) == pdTRUE;
  char target[13];
  macToHexLower(mac, target);
  LOG("Watering manual queue worker=%s mask=0x%04x duration_count=%u queued=%u",
      target, static_cast<unsigned>(potMask),
      static_cast<unsigned>(durationCount), queued ? 1u : 0u);
  return queued;
}

bool wateringProcessOneManual(uint32_t generation) {
  if (!gManualQueue) return false;
  WaterRequest request{};
  if (xQueueReceive(gManualQueue, &request, 0) != pdTRUE) return false;
  char target[13];
  macToHexLower(request.mac, target);
  LOG("Watering manual dequeue worker=%s mask=0x%04x duration_count=%u",
      target, static_cast<unsigned>(request.potMask),
      static_cast<unsigned>(request.durationCount));
  setRuntimeState(WATERING, generation);
  bool completed = wateringExecuteWorker(request.mac, request.potMask,
                                         request.durations,
                                         request.durationCount, 0);
  LOG("Watering manual complete worker=%s mask=0x%04x completed=%u",
      target, static_cast<unsigned>(request.potMask), completed ? 1u : 0u);
  setRuntimeState(READY, generation);
  return true;
}

bool wateringExecuteWorker(const uint8_t mac[6], uint16_t potMask,
                           const uint16_t* durations, size_t durationCount,
                           uint32_t autoGeneration) {
  if (!mac || !durations || potMask == 0 || durationCount == 0 ||
      durationCount > MAX_POTS_PER_DEVICE ||
      durationCount != static_cast<size_t>(__builtin_popcount(potMask))) {
    LOG("Watering execute rejected reason=invalid_input mac=%p mask=0x%04x duration_count=%u abort_on_low_tank=%u",
        mac, static_cast<unsigned>(potMask), static_cast<unsigned>(durationCount),
        autoGeneration ? 1u : 0u);
    return false;
  }

  char target[13];
  macToHexLower(mac, target);
  if (!wateringWorkerSupportsCompletion(mac)) {
    LOG("Watering rejected worker=%s reason=worker_firmware_requires_update", target);
    return false;
  }
  unsigned long totalSeconds = 0;
  uint8_t durationBytes[MAX_POTS_PER_DEVICE * 2];
  for (size_t i = 0; i < durationCount; ++i) {
    if (durations[i] == 0 || durations[i] > 60) {
      LOG("Watering execute rejected reason=bad_duration worker=%s index=%u value=%u",
          target, static_cast<unsigned>(i), static_cast<unsigned>(durations[i]));
      return false;
    }
    totalSeconds += durations[i];
    durationBytes[i * 2] = static_cast<uint8_t>(durations[i] >> 8);
    durationBytes[i * 2 + 1] = static_cast<uint8_t>(durations[i]);
  }
  LOG("Watering execute start worker=%s mask=0x%04x duration_count=%u total_seconds=%lu abort_on_low_tank=%u",
      target, static_cast<unsigned>(potMask), static_cast<unsigned>(durationCount),
      totalSeconds, autoGeneration ? 1u : 0u);
  // Detailed value log for future debugging:
  // for (size_t i = 0; i < durationCount; ++i) LOG("Watering duration[%u]=%u", i, durations[i]);

  BT_TLV::BtBodyBuilder body;
  BT_TLV::btBodyBegin(body, BT_TLV::TYPE_CMD_WATER);
  if (!BT_TLV::btTlvAppendU16(body, BT_TLV::FIELD_POT_MASK, potMask) ||
      !BT_TLV::btTlvAppend(body, BT_TLV::FIELD_DURATION_LIST,
                           durationBytes, durationCount * 2)) {
    LOG("Watering execute rejected reason=build_failed worker=%s mask=0x%04x",
        target, static_cast<unsigned>(potMask));
    return false;
  }

  if (autoGeneration && !automaticPumpRunning(autoGeneration)) {
    LOG("Watering execute rejected reason=pump_stopped worker=%s tank_mv=%u",
        target, static_cast<unsigned>(getTankLevel()));
    return false;
  }
  beginCompletionWait(mac, potMask, autoGeneration);
  BtSendResult sent = btMainSendCommand(
      mac, body.data, body.len, 2, WATER_ACK_TIMEOUT_MS, recordWaterRequestId, nullptr, autoGeneration);
  char ack[13];
  macToHexLower(sent.ackMac, ack);
  LOG("Watering command result worker=%s mask=0x%04x status=%s started=%u ack=%s id=%08lx%08lx:%lu",
      target, static_cast<unsigned>(potMask), btSendStatusName(sent.status),
      sent.transmissionStarted ? 1u : 0u, ack,
      static_cast<unsigned long>(sent.messageId.sessionId >> 32),
      static_cast<unsigned long>(sent.messageId.sessionId & 0xFFFFFFFFULL),
      static_cast<unsigned long>(sent.messageId.sequence));
  if (!sent.transmissionStarted) {
    endCompletionWait();
    return false;
  }

  int64_t deadlineUs =
      sent.lastStartedUs +
      static_cast<int64_t>(totalSeconds + WATER_COMPLETION_MARGIN_SECONDS) *
          1000000LL;
  while (!completionReceived() && esp_timer_get_time() < deadlineUs) {
    if (autoGeneration && !automaticPumpRunning(autoGeneration)) {
      LOG("Watering wait abort reason=pump_stopped worker=%s tank_mv=%u",
          target, static_cast<unsigned>(getTankLevel()));
      break;
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
  bool completed = completionReceived();
  if (!completed) {
    LOG("Watering wait ended worker=%s mask=0x%04x completed=0 deadline_reached=%u",
        target, static_cast<unsigned>(potMask),
        esp_timer_get_time() >= deadlineUs ? 1u : 0u);
  }
  endCompletionWait();

  if (completed) {
    LOG("Watering completed worker=%s mask=0x%04x",
        target, static_cast<unsigned>(potMask));
    recordWorkerWatered(mac, potMask);
  }
  LOG("Watering execute result worker=%s mask=0x%04x completed=%u",
      target, static_cast<unsigned>(potMask), completed ? 1u : 0u);
  return completed;
}

bool wateringNotifyCompleted(const uint8_t mac[6], uint16_t potMask,
                             const BtMessageId& requestId) {
  if (!mac || !requestId.sessionId) return false;
  char target[13];
  macToHexLower(mac, target);
  bool matched = false;
  portENTER_CRITICAL(&gCompletionMux);
  if (memcmp(gActiveMac, mac, 6) == 0 && gActiveMask == potMask &&
      gActiveRequestId.sessionId == requestId.sessionId &&
      gActiveRequestId.sequence == requestId.sequence &&
      (!gActiveGeneration || automaticPumpRunning(gActiveGeneration))) {
    gCompleted = true;
    matched = true;
  }
  portEXIT_CRITICAL(&gCompletionMux);
  if (matched) LOG("Watering completion received worker=%s mask=0x%04x",
                   target, static_cast<unsigned>(potMask));
  return matched;
}

bool wateringWindowOpenNow() {
  Settings settings{};
  getSettingsSnapshot(settings);
  return clockIsValid() && autoWateringWindowOpen(
      settings.activeStart, settings.activeEnd, clockGetCurrentTimeOfDaySec());
}

bool automaticCommandMayStart(uint32_t generation, uint8_t commandType) {
  if (commandType == BT_TLV::TYPE_CMD_WATER) {
    return wateringWindowOpenNow() && automaticPumpRunning(generation);
  }
  return automaticModeCurrent(generation);
}

void waterFreshWorkers(int64_t cycleStartUs, uint32_t nowUtc, uint32_t generation) {
  int count = getWorkerConfigCount();
  LOG("WaterTask watering fresh workers start count=%d", count);
  WaterRequest requests[MAX_WORKER_COUNT] = {};
  int requestCount = 0;
  for (int i = 0; i < count; ++i) {
    WorkerConfig worker{};
    WorkerNode node{};
    if (!getWorkerConfigAt(i, worker) ||
        !getWorkerNode(worker.mac, node) ||
        node.lastSyncUs < cycleStartUs ||
        !wateringWorkerSupportsCompletion(worker.mac)) {
      if (getWorkerConfigAt(i, worker)) {
        char workerMac[13];
        macToHexLower(worker.mac, workerMac);
        LOG("WaterTask watering skip worker=%s reason=unavailable_status_or_worker_firmware", workerMac);
      }
      continue;
    }

    char workerMac[13];
    macToHexLower(worker.mac, workerMac);
    int potCount = min(static_cast<int>(worker.potCount),
                       static_cast<int>(node.status.potCount));
    WaterRequest request{};
    memcpy(request.mac, worker.mac, sizeof(request.mac));
    for (int pot = 0; pot < potCount; ++pot) {
      uint16_t correctedSoil =
          getCorrectedSoilMoisture(node.status.batteryMv, node.status.soils[pot]);
      if (autoWateringPotEligible(
              nowUtc, worker.lastAutoWateringUtcSec[pot],
              worker.waterIntervals[pot], node.status.soils[pot], correctedSoil,
              worker.thresholds[pot])) {
        request.potMask |= static_cast<uint16_t>(1u << pot);
        request.durations[request.durationCount++] = worker.durations[pot];
      }
    }
    LOG("WaterTask watering decision worker=%s pot_count=%d mask=0x%04x duration_count=%u",
        workerMac, potCount, static_cast<unsigned>(request.potMask),
        static_cast<unsigned>(request.durationCount));
    if (request.potMask != 0 && requestCount < MAX_WORKER_COUNT) {
      requests[requestCount++] = request;
    }
  }

  if (requestCount == 0) {
    LOG("WaterTask watering fresh workers end reason=no_candidates");
    return;
  }
  if (!wateringWindowOpenNow() || !startAutomaticPump(generation)) return;
  Settings settings{};
  getSettingsSnapshot(settings);
  int64_t primeDeadlineUs = esp_timer_get_time() +
      static_cast<int64_t>(settings.pumpDelaySeconds) * 1000000LL;
  while (esp_timer_get_time() < primeDeadlineUs && automaticPumpRunning(generation)) {
    vTaskDelay(pdMS_TO_TICKS(100));
  }

  CompletedAutoWatering completions[MAX_WORKER_COUNT] = {};
  size_t completionCount = 0;
  for (int i = 0; i < requestCount; ++i) {
    if (!automaticPumpRunning(generation) || !wateringWindowOpenNow()) break;
    WaterRequest& request = requests[i];
    if (wateringExecuteWorker(request.mac, request.potMask, request.durations,
                              request.durationCount, generation)) {
      auto& completed = completions[completionCount++];
      memcpy(completed.mac, request.mac, sizeof(completed.mac));
      completed.potMask = request.potMask;
    }
  }
  stopAutomaticPump(generation);
  if (completionCount != 0) {
    uint64_t completedUtc = clockGetCurrentEpochSec();
    if (completedUtc != 0 && completedUtc <= UINT32_MAX) {
      recordCompletedAutoWateringBatch(
          completions, completionCount, static_cast<uint32_t>(completedUtc));
    }
  }
  LOG("WaterTask watering fresh workers end confirmed_workers=%u",
      static_cast<unsigned>(completionCount));
}
