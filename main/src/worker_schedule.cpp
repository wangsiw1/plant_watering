#include "WateringManager.h"
#include "BluetoothMain.h"
#include "ClockManager.h"
#include "OtaManager.h"
#include "Pump.h"
#include "WorkerOtaManager.h"
#include "Settings.h"
#include "WorkerRegistry.h"
#include "esp_timer.h"

namespace {
constexpr int64_t MANUAL_SYNC_INTERVAL_US = 30000000LL;
constexpr uint32_t STATUS_WAIT_MS = 3000;
constexpr uint32_t AUTO_WAKE_PADDING_MS = 10000;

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

bool synchronizeWorker(const uint8_t mac[6], int64_t cycleStartUs, int retries, uint32_t generation) {
  if (workerOtaIsActive()) return false;
  char workerMac[13];
  macToHexLower(mac, workerMac);
  WorkerNode before{};
  uint32_t statusGeneration = 0;
  if (getWorkerNode(mac, before)) statusGeneration = before.statusGeneration;
  LOG("WaterTask sync probe start worker=%s previous_generation=%lu",
      workerMac, static_cast<unsigned long>(statusGeneration));

  BT_TLV::BtBodyBuilder probe;
  BT_TLV::btBodyBegin(probe, BT_TLV::TYPE_CMD_PROBE);
  BtSendResult sent =
      btMainSendCommand(mac, probe.data, probe.len, retries, 700, nullptr, nullptr, generation);
  char ack[13];
  macToHexLower(sent.ackMac, ack);
  LOG("WaterTask sync probe result worker=%s status=%s started=%u ack=%s id=%08lx%08lx:%lu",
      workerMac, btSendStatusName(sent.status), sent.transmissionStarted ? 1u : 0u,
      ack, static_cast<unsigned long>(sent.messageId.sessionId >> 32),
      static_cast<unsigned long>(sent.messageId.sessionId & 0xFFFFFFFFULL),
      static_cast<unsigned long>(sent.messageId.sequence));
  if (!sent.transmissionStarted) return false;

  WorkerNode refreshed{};
  bool gotStatus = btMainWaitForStatus(mac, statusGeneration, sent.messageId,
                                       sent.status == BtSendStatus::ACKED ? STATUS_WAIT_MS : 0,
                                       refreshed);
  bool fresh = gotStatus && refreshed.lastSyncUs >= cycleStartUs;
  LOG("WaterTask sync status worker=%s got_status=%u fresh=%u new_generation=%lu",
      workerMac, gotStatus ? 1u : 0u, fresh ? 1u : 0u,
      static_cast<unsigned long>(gotStatus ? refreshed.statusGeneration : statusGeneration));
  return fresh;
}

int synchronizeConfiguredWorkers(int64_t cycleStartUs, uint32_t generation = 0) {
  int refreshed = 0;
  int count = getWorkerConfigCount();
  uint8_t pending[MAX_WORKER_COUNT][6];
  int pendingCount = 0;
  LOG("WaterTask sync cycle start workers=%d", count);
  for (int i = 0; i < count; ++i) {
    WorkerConfig worker{};
    if (workerOtaIsActive() || (generation && !automaticModeCurrent(generation))) break;
    if (!getWorkerConfigAt(i, worker)) continue;
    if (synchronizeWorker(worker.mac, cycleStartUs, 0, generation)) {
      ++refreshed;
    } else {
      memcpy(pending[pendingCount++], worker.mac, 6);
    }
  }
  for (int i = 0; i < pendingCount && !workerOtaIsActive(); ++i) {
    if (generation && !automaticModeCurrent(generation)) break;
    if (synchronizeWorker(pending[i], cycleStartUs, 1, generation)) ++refreshed;
  }
  LOG("WaterTask sync cycle end refreshed=%d/%d", refreshed, count);
  return refreshed;
}

void sendWorkerToSleepAt(const uint8_t mac[6], int64_t wakeAtUs, uint32_t generation) {
  int64_t remainingUs = wakeAtUs - esp_timer_get_time();
  uint32_t seconds = remainingUs > 0
                         ? static_cast<uint32_t>((remainingUs + 999999) / 1000000)
                         : 60;
  seconds = max(seconds, static_cast<uint32_t>(60));
  BT_TLV::BtBodyBuilder sleep;
  BT_TLV::btBodyBegin(sleep, BT_TLV::TYPE_CMD_SLEEP);
  if (!BT_TLV::btTlvAppendU32(sleep, BT_TLV::FIELD_SLEEP_SEC, seconds)) return;
  char workerMac[13];
  macToHexLower(mac, workerMac);
  LOG("WaterTask sleep send worker=%s seconds=%lu wake_at_us=%lld",
      workerMac, static_cast<unsigned long>(seconds),
      static_cast<long long>(wakeAtUs));
  BtSendResult result = btMainSendCommand(mac, sleep.data, sleep.len, 2, 700, nullptr, nullptr, generation);
  LOG("WaterTask sleep result worker=%s status=%s started=%u id=%08lx%08lx:%lu",
      workerMac, btSendStatusName(result.status),
      result.transmissionStarted ? 1u : 0u,
      static_cast<unsigned long>(result.messageId.sessionId >> 32),
      static_cast<unsigned long>(result.messageId.sessionId & 0xFFFFFFFFULL),
      static_cast<unsigned long>(result.messageId.sequence));
}

void sendWorkersToSleepAt(int64_t wakeAtUs, uint32_t generation) {
  int count = getWorkerConfigCount();
  LOG("WaterTask sleep cycle start workers=%d wake_at_us=%lld",
      count, static_cast<long long>(wakeAtUs));
  for (int i = 0; i < count; ++i) {
    WorkerConfig worker{};
    if (!automaticModeCurrent(generation)) break;
    if (getWorkerConfigAt(i, worker)) sendWorkerToSleepAt(worker.mac, wakeAtUs, generation);
  }
  LOG("WaterTask sleep cycle end");
}

void handleWorkerSleepRequests(int64_t wakeAtUs, uint32_t generation) {
  uint8_t mac[6];
  while (btMainTakeSleepRequest(mac, generation)) {
    // A late sleep request can otherwise push a worker past the next poll.
    if (wakeAtUs - esp_timer_get_time() < 60000000LL) continue;
    char workerMac[13];
    macToHexLower(mac, workerMac);
    LOG("WaterTask sleep request handle worker=%s", workerMac);
    sendWorkerToSleepAt(mac, wakeAtUs, generation);
  }
}
}

void TaskWorkerSchedule(void*) {
  int64_t lastSyncUs = 0;
  int64_t lastAutoWaitLogUs = 0;
  uint32_t previousGeneration = 0;
  bool loggedManualMode = false;

  for (;;) {
    if (otaIsActive() || workerOtaIsActive()) {
      setRuntimeState(UPDATING);
      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }
    RuntimeSnapshot runtime{};
    getRuntimeSnapshot(runtime);
    uint32_t generation = runtime.modeGeneration;
    bool modeChanged = generation != previousGeneration;
    previousGeneration = generation;
    bool automatic = runtime.autoEnabled;
    if (!automatic) {
      if (!loggedManualMode || modeChanged) {
        LOG("WaterTask mode=manual");
        loggedManualMode = true;
      }
      if (modeChanged) lastSyncUs = 0;
      setRuntimeState(READY, generation);
      setDataSyncRuntime(0, 0, generation);
      if (wateringProcessOneManual(generation)) continue;
      int64_t nowUs = esp_timer_get_time();
      if (lastSyncUs == 0 || nowUs - lastSyncUs >= MANUAL_SYNC_INTERVAL_US) {
        if (otaIsActive() || workerOtaIsActive()) continue;
        LOG("WaterTask manual sync due now_us=%lld last_sync_us=%lld",
            static_cast<long long>(nowUs), static_cast<long long>(lastSyncUs));
        setRuntimeState(SYNCING, generation);
        synchronizeConfiguredWorkers(nowUs);
        lastSyncUs = esp_timer_get_time();
        setRuntimeState(READY, generation);
        LOG("WaterTask manual sync complete last_sync_us=%lld",
            static_cast<long long>(lastSyncUs));
      }
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    if (modeChanged) {
      LOG("WaterTask mode=auto");
      lastSyncUs = 0;
      setDataSyncRuntime(0, 0, generation);
      loggedManualMode = false;
    }

    Settings settings{};
    getSettingsSnapshot(settings);
    int64_t nowUs = esp_timer_get_time();
    int64_t syncIntervalUs =
        static_cast<int64_t>(settings.dataSyncInterval) * 1000000LL;
    if (lastSyncUs != 0 && nowUs - lastSyncUs < syncIntervalUs) {
      if (lastAutoWaitLogUs == 0 || nowUs - lastAutoWaitLogUs >= MANUAL_SYNC_INTERVAL_US) {
        LOG("WaterTask auto sleep-window remaining_us=%lld",
            static_cast<long long>(syncIntervalUs - (nowUs - lastSyncUs)));
        lastAutoWaitLogUs = nowUs;
      }
      handleWorkerSleepRequests(lastSyncUs + syncIntervalUs, generation);
      setDataSyncRuntime(lastSyncUs, lastSyncUs + syncIntervalUs, generation);
      vTaskDelay(pdMS_TO_TICKS(250));
      continue;
    }
    lastAutoWaitLogUs = 0;

    if (otaIsActive() || workerOtaIsActive()) continue;
    setRuntimeState(SYNCING, generation);
    LOG("WaterTask auto sync wake padding_ms=%lu",
        static_cast<unsigned long>(AUTO_WAKE_PADDING_MS));
    vTaskDelay(pdMS_TO_TICKS(AUTO_WAKE_PADDING_MS));
    if (otaIsActive() || workerOtaIsActive()) continue;
    if (!automaticModeCurrent(generation)) continue;
    int64_t cycleStartUs = esp_timer_get_time();
    synchronizeConfiguredWorkers(cycleStartUs, generation);
    if (!automaticModeCurrent(generation)) continue;
    lastSyncUs = esp_timer_get_time();
    int64_t completedSyncUs = lastSyncUs;

    uint64_t nowUtc = clockGetCurrentEpochSec();
    bool windowOpen = wateringWindowOpenNow();
    LOG("WaterTask auto watering gate utc=%lu window_open=%u",
        static_cast<unsigned long>(nowUtc), windowOpen ? 1u : 0u);
    if (windowOpen && nowUtc != 0 && nowUtc <= UINT32_MAX) {
      if (otaIsActive() || workerOtaIsActive()) continue;
      setRuntimeState(WATERING, generation);
      waterFreshWorkers(cycleStartUs, static_cast<uint32_t>(nowUtc), generation);
    } else {
      LOG("WaterTask auto watering skipped");
    }

    if (!automaticModeCurrent(generation)) continue;
    setRuntimeState(SLEEPING, generation);
    lastSyncUs = esp_timer_get_time();
    int64_t wakeAtUs =
        lastSyncUs + static_cast<int64_t>(settings.dataSyncInterval) * 1000000LL;
    setDataSyncRuntime(completedSyncUs, wakeAtUs, generation);
    sendWorkersToSleepAt(wakeAtUs, generation);
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}
