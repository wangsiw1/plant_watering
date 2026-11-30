#include <unity.h>
#include <array>
#include <functional>
#include <map>
#include <vector>

#include "AutoWateringPolicy.h"
#include "AutomaticCommand.h"
#include "BluetoothMain.h"
#include "ClockManager.h"
#include "Preferences.h"
#include "Pump.h"
#include "Sensor.h"
#include "WateringManager.h"
#include "ClockCheckpoint.h"
#include "ControllerReset.h"
#include "Settings.h"
#include "SettingsStorage.h"
#include "WifiCredentials.h"
#include "WorkerRegistry.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "freertos/task.h"

namespace {
constexpr uint32_t epoch = 1700000000;
constexpr int64_t cycleStart = 1000000;
constexpr uint32_t oldWatering = epoch - 7200;
using Mac = std::array<uint8_t, 6>;
const Mac first{1, 0, 0, 0, 0, 1};
const Mac second{1, 0, 0, 0, 0, 2};

struct Transmission {
  Mac mac;
  BtMessageId id;
  std::vector<uint8_t> body;
  int retries;
  uint32_t timeoutMs;
  int64_t startUs;
};

std::vector<Transmission> sent;
std::vector<std::string> trace;
std::multimap<int64_t, std::function<void()>> events;
std::function<BtSendResult(const Transmission&)> reply;
int64_t nowUs;
bool tankLow;
uint32_t generation;
bool stopAtManualProbe;
bool traceReset;
struct EndOfSchedule {};
void publishLowTank() {
  tankLow = true;
  readTankLevel();
}


Mac macOf(const uint8_t* bytes) {
  Mac mac;
  std::copy_n(bytes, mac.size(), mac.begin());
  return mac;
}

void afterMs(unsigned ms, std::function<void()> event) {
  events.emplace(nowUs + ms * 1000LL, event);
}

BtSendResult sendResult(const Transmission& tx, BtSendStatus status) {
  return {status, tx.id, status != BtSendStatus::TRANSMIT_FAILED, nowUs, {}};
}

void completeAfter(const Transmission& tx, uint16_t mask, unsigned ms) {
  afterMs(ms, [tx, mask] {
    TEST_ASSERT_TRUE(wateringNotifyCompleted(tx.mac.data(), mask, tx.id));
  });
}

void configure(const Mac& mac, unsigned pots) {
  char hex[13];
  macToHexLower(mac.data(), hex);
  TEST_ASSERT_TRUE(addWorkerByHex(hex, 2000, 2));
  WorkerStatus status{};
  status.potCount = pots;
  status.batteryMv = 3700;
  status.firmwareVersion = 6;
  status.messageId = {42, 1};
  std::fill_n(status.soils, pots, 2500);
  if (mac == first) status.soils[1] = 2000;  // Only pots 0 and 2 qualify.
  TEST_ASSERT_TRUE(recordWorkerStatus(mac.data(), status, cycleStart) ==
                   WorkerStatusResult::Accepted);
}

void beginBatch() {
  sent.clear();
  trace.clear();
  events.clear();
  nowUs = cycleStart;
  tankLow = false;
  readTankLevel();
  stopAtManualProbe = false;
  TEST_ASSERT_TRUE(setAutoEnabled(false));
  TEST_ASSERT_TRUE(setAutoEnabled(true));
  RuntimeSnapshot snapshot{};
  getRuntimeSnapshot(snapshot);
  generation = snapshot.modeGeneration;
  reply = [](const Transmission& tx) { return sendResult(tx, BtSendStatus::SENT); };
  Preferences prefs;
  prefs.begin("plant", false);
  prefs.clear();
  prefs.end();
  loadSettings();
  configure(first, 3);
  configure(second, 1);
  TEST_ASSERT_TRUE(updateWorkerByHex("010000000001", 2000, 3, 3600, nullptr, 2));
  CompletedAutoWatering previous[] = {{{1, 0, 0, 0, 0, 1}, 7}, {{1, 0, 0, 0, 0, 2}, 1}};
  recordCompletedAutoWateringBatch(previous, 2, oldWatering);
  saveSettingsNow();
}

void assertReloadedHistory(uint32_t firstCompletion, uint32_t secondCompletion) {
  // Exercise the production debounce, serializer and loader across a RAM reload.
  nowUs += 5000000;
  maybeSaveSettings();
  loadSettings();
  WorkerConfig worker{};
  TEST_ASSERT_TRUE(findWorkerConfigByMac(first.data(), worker));
  TEST_ASSERT_EQUAL_UINT32(firstCompletion, worker.lastAutoWateringUtcSec[0]);
  TEST_ASSERT_EQUAL_UINT32(oldWatering, worker.lastAutoWateringUtcSec[1]);
  TEST_ASSERT_EQUAL_UINT32(firstCompletion, worker.lastAutoWateringUtcSec[2]);
  TEST_ASSERT_TRUE(findWorkerConfigByMac(second.data(), worker));
  TEST_ASSERT_EQUAL_UINT32(secondCompletion, worker.lastAutoWateringUtcSec[0]);
}

void assertTrace(std::initializer_list<const char*> expected) {
  TEST_ASSERT_EQUAL_UINT(expected.size(), trace.size());
  size_t i = 0;
  for (auto text : expected) TEST_ASSERT_EQUAL_STRING(text, trace[i++].c_str());
}

void lostAckStillCompletesBothWorkers() {
  beginBatch();
  reply = [](const Transmission& tx) {
    completeAfter(tx, tx.mac == first ? 5 : 1, tx.mac == first ? 5100 : 2100);
    return sendResult(tx, tx.mac == first ? BtSendStatus::SENT : BtSendStatus::ACKED);
  };
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  assertTrace({"pump on", "send 1", "send 2", "pump off"});
  TEST_ASSERT_EQUAL_INT64(cycleStart + 1000000, sent[0].startUs);
  TEST_ASSERT_EQUAL_INT(2, sent[0].retries);
  TEST_ASSERT_EQUAL_UINT32(700, sent[0].timeoutMs);
  const uint8_t expected[] = {0x32, 5, 2, 0, 5, 6, 4, 0, 2, 0, 3};
  TEST_ASSERT_EQUAL_UINT(sizeof(expected), sent[0].body.size());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, sent[0].body.data(), sizeof(expected));
  assertReloadedHistory(epoch + 9, epoch + 9);
}

void lowTankBeforeStartLeavesPumpOff() {
  beginBatch();
  publishLowTank();
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  assertTrace({});
  assertReloadedHistory(oldWatering, oldWatering);
}

void lowTankDuringPrimingSkipsAllWorkers() {
  beginBatch();
  afterMs(300, publishLowTank);
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  assertTrace({"pump on", "pump off"});
  TEST_ASSERT_EQUAL_INT64(cycleStart + 300000, nowUs);
  assertReloadedHistory(oldWatering, oldWatering);
}

void lowTankDuringWaitAbandonsUnconfirmedCommand() {
  beginBatch();
  afterMs(1400, publishLowTank);
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  assertTrace({"pump on", "send 1", "pump off"});
  TEST_ASSERT_FALSE(wateringNotifyCompleted(first.data(), 5, sent[0].id));
  assertReloadedHistory(oldWatering, oldWatering);
}

void lowTankBetweenWorkersRetainsOnlyFirstCompletion() {
  beginBatch();
  reply = [](const Transmission& tx) {
    completeAfter(tx, 5, 5100);
    afterMs(5100, publishLowTank);
    return sendResult(tx, BtSendStatus::SENT);
  };
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  // The sensor stops the pump before the scheduler consumes the earlier completion.
  assertTrace({"pump on", "send 1", "pump off"});
  assertReloadedHistory(epoch + 7, oldWatering);
}

void unrelatedCompletionsExpireAtLastTransmitPlusDurationsAndMargin() {
  beginBatch();
  reply = [](const Transmission& tx) {
    if (tx.mac == second) return sendResult(tx, BtSendStatus::TRANSMIT_FAILED);
    // A retry starts 1.4 s after the first send, then waits 700 ms for its ACK.
    vTaskDelay(1400);
    auto result = sendResult(tx, BtSendStatus::SENT);
    vTaskDelay(700);
    afterMs(100, [tx] {
      TEST_ASSERT_FALSE(wateringNotifyCompleted(second.data(), 5, tx.id));
      TEST_ASSERT_FALSE(wateringNotifyCompleted(first.data(), 1, tx.id));
      TEST_ASSERT_FALSE(wateringNotifyCompleted(first.data(), 5, {tx.id.sessionId + 1, tx.id.sequence}));
      TEST_ASSERT_FALSE(wateringNotifyCompleted(first.data(), 5, {tx.id.sessionId, tx.id.sequence + 1}));
    });
    return result;
  };
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  assertTrace({"pump on", "send 1", "send 2", "pump off"});
  TEST_ASSERT_EQUAL_INT64(sent[0].startUs + 1400000 + (2 + 3 + 5) * 1000000, sent[1].startUs);
  TEST_ASSERT_EQUAL_INT64(sent[1].startUs, nowUs);  // No wait for an unstarted send.
  assertReloadedHistory(oldWatering, oldWatering);
}

void staleAndLegacyWorkersNeverStartPump() {
  beginBatch();
  WorkerNode node{};
  TEST_ASSERT_TRUE(getWorkerNode(first.data(), node));
  ++node.status.messageId.sequence;
  TEST_ASSERT_TRUE(recordWorkerStatus(first.data(), node.status, cycleStart - 1) ==
                   WorkerStatusResult::Accepted);
  TEST_ASSERT_TRUE(getWorkerNode(second.data(), node));
  ++node.status.messageId.sequence;
  node.status.firmwareVersion = 5;
  TEST_ASSERT_TRUE(recordWorkerStatus(second.data(), node.status, cycleStart) ==
                   WorkerStatusResult::Accepted);
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  assertTrace({});
  assertReloadedHistory(oldWatering, oldWatering);
}

void manualQueueWatersWithoutPumpOrAutomaticCooldown() {
  beginBatch();
  TEST_ASSERT_TRUE(setAutoEnabled(false));
  RuntimeSnapshot manual{};
  getRuntimeSnapshot(manual);
  wateringManagerInit();
  uint16_t seconds[] = {1};
  TEST_ASSERT_FALSE(wateringQueueManual(first.data(), 5, seconds, 1));
  TEST_ASSERT_TRUE(wateringQueueManual(first.data(), 1, seconds, 1));
  reply = [](const Transmission& tx) {
    completeAfter(tx, 1, 1100);
    return sendResult(tx, BtSendStatus::ACKED);
  };
  TEST_ASSERT_TRUE(wateringProcessOneManual(manual.modeGeneration));
  TEST_ASSERT_FALSE(wateringProcessOneManual(manual.modeGeneration));
  assertTrace({"send 1"});
  WorkerNode node{};
  TEST_ASSERT_TRUE(getWorkerNode(first.data(), node));
  TEST_ASSERT_TRUE(node.lastWaterUs[0] > 0);
  assertReloadedHistory(oldWatering, oldWatering);
}

void cancelDuringWakeSendsNoAutomaticCommands() {
  beginBatch();
  stopAtManualProbe = true;
  afterMs(400, [] { setAutoEnabled(false); });
  try { TaskWorkerSchedule(nullptr); } catch (EndOfSchedule&) {}
  assertTrace({});
}

void cancelDuringFirstProbeSkipsWaterAndSleep() {
  beginBatch();
  stopAtManualProbe = true;
  reply = [](const Transmission& tx) {
    TEST_ASSERT_EQUAL_UINT8(BT_TLV::TYPE_CMD_PROBE, tx.body[0]);
    setAutoEnabled(false);
    return sendResult(tx, BtSendStatus::ACKED);
  };
  try { TaskWorkerSchedule(nullptr); } catch (EndOfSchedule&) {}
  assertTrace({"send 1"});
  WorkerNode node{};
  TEST_ASSERT_TRUE(getWorkerNode(first.data(), node));
  TEST_ASSERT_EQUAL_INT64(0, node.lastWaterUs[0]);
}

void cancelDuringPrimingSurvivesRapidRearm() {
  beginBatch();
  afterMs(200, [] {
    setAutoEnabled(false);
    setAutoEnabled(true);
  });
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  assertTrace({"pump on", "pump off"});
  TEST_ASSERT_FALSE(AutomaticCommand(generation, BT_TLV::TYPE_CMD_WATER).current());
  TEST_ASSERT_FALSE(AutomaticCommand(generation, BT_TLV::TYPE_CMD_SLEEP).current());
}

void cancelWhileRadioBlockedStopsPumpAndRejectsLateCompletion() {
  beginBatch();
  reply = [](const Transmission& tx) {
    setAutoEnabled(false);
    TEST_ASSERT_EQUAL_STRING("pump off", trace.back().c_str());
    setAutoEnabled(true);
    TEST_ASSERT_FALSE(AutomaticCommand(generation, BT_TLV::TYPE_CMD_WATER).current());
    vTaskDelay(3000);
    TEST_ASSERT_FALSE(wateringNotifyCompleted(tx.mac.data(), 5, tx.id));
    return sendResult(tx, BtSendStatus::SENT);
  };
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  assertTrace({"pump on", "send 1", "pump off"});
  assertReloadedHistory(oldWatering, oldWatering);
}

void cancelDuringCompletionWaitKeepsEarlierWorkerConfirmation() {
  beginBatch();
  reply = [](const Transmission& tx) {
    if (tx.mac == first) completeAfter(tx, 5, 5100);
    else afterMs(300, [] { setAutoEnabled(false); });
    return sendResult(tx, BtSendStatus::SENT);
  };
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  assertTrace({"pump on", "send 1", "send 2", "pump off"});
  TEST_ASSERT_FALSE(wateringNotifyCompleted(second.data(), 1, sent.back().id));
  assertReloadedHistory(epoch + 7, oldWatering);
}

void windowClosesDuringFirstWorkerAndItFinishes() {
  beginBatch();
  SettingsEdit edit{};
  edit.activeEnd.set(3);
  TEST_ASSERT_TRUE(applySettingsEdit(edit));
  reply = [](const Transmission& tx) {
    completeAfter(tx, 5, 5100);
    return sendResult(tx, BtSendStatus::SENT);
  };
  waterFreshWorkers(cycleStart, epoch + 1, generation);
  assertTrace({"pump on", "send 1", "pump off"});
  assertReloadedHistory(epoch + 7, oldWatering);
}

void cancelDuringSleepSkipsRemainingWorkers() {
  beginBatch();
  stopAtManualProbe = true;
  publishLowTank();
  reply = [](const Transmission& tx) {
    if (tx.body[0] == BT_TLV::TYPE_CMD_SLEEP) setAutoEnabled(false);
    return sendResult(tx, BtSendStatus::ACKED);
  };
  try { TaskWorkerSchedule(nullptr); } catch (EndOfSchedule&) {}
  TEST_ASSERT_EQUAL_UINT(3, sent.size());
  TEST_ASSERT_EQUAL_UINT8(BT_TLV::TYPE_CMD_SLEEP, sent.back().body[0]);
  TEST_ASSERT_EQUAL_UINT8(1, sent.back().mac.back());
}

void dailyWindowIncludesBoundariesAcrossMidnight() {
  TEST_ASSERT_TRUE(autoWateringWindowOpen(100, 200, 100));
  TEST_ASSERT_TRUE(autoWateringWindowOpen(100, 200, 200));
  TEST_ASSERT_FALSE(autoWateringWindowOpen(100, 200, 201));
  TEST_ASSERT_TRUE(autoWateringWindowOpen(80000, 100, 80000));
  TEST_ASSERT_TRUE(autoWateringWindowOpen(80000, 100, 0));
  TEST_ASSERT_TRUE(autoWateringWindowOpen(80000, 100, 100));
  TEST_ASSERT_FALSE(autoWateringWindowOpen(80000, 100, 101));
}

void settingsEditsRestartDebounceAndClockRebaseSurvivesReload() {
  beginBatch();
  SettingsEdit edit{};
  edit.pumpDelaySeconds.set(12);
  TEST_ASSERT_TRUE(applySettingsEdit(edit));
  nowUs += 4000000;
  edit.pumpDelaySeconds.set(15);
  TEST_ASSERT_TRUE(applySettingsEdit(edit));
  recordClockCorrection(epoch, epoch + 600, false);
  nowUs += 4999999;
  maybeSaveSettings();
  Preferences prefs;
  prefs.begin("plant", true);
  TEST_ASSERT_EQUAL_UINT8(1, prefs.getUChar("pdelay", 255));
  ++nowUs;
  maybeSaveSettings();
  TEST_ASSERT_EQUAL_UINT8(15, prefs.getUChar("pdelay", 255));
  prefs.end();
  loadSettings();
  WorkerConfig worker{};
  TEST_ASSERT_TRUE(findWorkerConfigByMac(first.data(), worker));
  TEST_ASSERT_EQUAL_UINT32(oldWatering + 600, worker.lastAutoWateringUtcSec[0]);
}

void settingsEditPreservesNewerCheckpointAndOtherPreferences() {
  beginBatch();
  setSavedUtc(epoch, true);
  SettingsEdit nameEdit{};
  nameEdit.name = "Greenhouse";
  SettingsEdit timeoutEdit{};
  timeoutEdit.manualPumpTimeoutSeconds.set(25);
  timeoutEdit.pumpDelaySeconds.set(0);
  TEST_ASSERT_TRUE(applySettingsEdit(timeoutEdit));
  setSavedUtc(epoch + 300, true);
  TEST_ASSERT_TRUE(applySettingsEdit(nameEdit));
  saveSettingsNow();
  loadSettings();

  Settings settings{};
  getSettingsSnapshot(settings);
  TEST_ASSERT_EQUAL_STRING("Greenhouse", settings.name);
  TEST_ASSERT_EQUAL_UINT8(25, settings.manualPumpTimeoutSeconds);
  TEST_ASSERT_EQUAL_UINT8(0, settings.pumpDelaySeconds);
  TEST_ASSERT_EQUAL_UINT64(epoch + 300, getSavedUtc());
}

void removedWorkerDiscardsReadingsAndIgnoresLateStatus() {
  beginBatch();
  WorkerNode node{};
  TEST_ASSERT_TRUE(getWorkerNode(first.data(), node));
  WorkerStatus late = node.status;
  ++late.messageId.sequence;
  TEST_ASSERT_TRUE(removeWorkerByHex("010000000001"));
  TEST_ASSERT_TRUE(recordWorkerStatus(first.data(), late, cycleStart + 1) ==
                   WorkerStatusResult::Unregistered);
  TEST_ASSERT_FALSE(getWorkerNode(first.data(), node));
  TEST_ASSERT_TRUE(getWorkerNode(second.data(), node));
  TEST_ASSERT_EQUAL_UINT8(1, node.status.potCount);

  TEST_ASSERT_TRUE(addWorkerByHex("010000000001", 2000, 2));
  TEST_ASSERT_TRUE(getWorkerNode(first.data(), node));
  TEST_ASSERT_EQUAL_UINT32(0, node.statusGeneration);
  TEST_ASSERT_EQUAL_INT64(0, node.lastSyncUs);
  TEST_ASSERT_TRUE(recordWorkerStatus(first.data(), late, cycleStart + 2) ==
                   WorkerStatusResult::Accepted);
  TEST_ASSERT_TRUE(recordWorkerStatus(first.data(), late, cycleStart + 3) ==
                   WorkerStatusResult::Ignored);
  TEST_ASSERT_TRUE(getWorkerNode(first.data(), node));
  TEST_ASSERT_EQUAL_INT64(cycleStart + 2, node.lastSyncUs);
  WorkerConfig worker{};
  TEST_ASSERT_TRUE(findWorkerConfigByMac(first.data(), worker));
  TEST_ASSERT_EQUAL_UINT8(3, worker.potCount);
}

void controllerResetStopsPumpThenClearsWorkersAndCredentials() {
  beginBatch();
  saveWifiCred("garden", "password");
  TEST_ASSERT_TRUE(hasWifiCredentials());
  TEST_ASSERT_TRUE(startAutomaticPump(generation));
  traceReset = true;
  bool reset = clearAllSettings();
  traceReset = false;
  TEST_ASSERT_TRUE(reset);
  assertTrace({"pump on", "disarm before clear", "pump off", "disarm after clear",
               "clock reset after clear"});
  TEST_ASSERT_FALSE(getAutoEnabled());
  TEST_ASSERT_FALSE(hasWifiCredentials());
  String ssid;
  String password;
  TEST_ASSERT_FALSE(loadWifiCredentials(ssid, password));
  WorkerNode node{};
  TEST_ASSERT_FALSE(getWorkerNode(first.data(), node));
  loadSettings();
  TEST_ASSERT_EQUAL_INT(0, getWorkerConfigCount());
  TEST_ASSERT_EQUAL_UINT64(epoch, getSavedUtc());
}

void legacyCheckpointAndShortWorkerRecordsLoadWithDefaults() {
  Preferences prefs;
  prefs.begin("plant", false);
  prefs.clear();
  const uint64_t localEpoch = epoch + 3600;
  prefs.putInt("tz", 60);
  prefs.putBytes("epoch64", &localEpoch, sizeof(localEpoch));
  prefs.putUInt("wcount", 3);
  prefs.putBytes("wmac0", first.data(), first.size());
  prefs.putBytes("wmac1", second.data(), 5);
  prefs.putBytes("wmac2", first.data(), first.size());
  const uint32_t shortInterval = 123;
  prefs.putBytes("wintarr0", &shortInterval, sizeof(shortInterval));
  prefs.end();
  loadSettings();
  TEST_ASSERT_EQUAL_UINT64(epoch, getSavedUtc());
  TEST_ASSERT_EQUAL_INT(1, getWorkerConfigCount());
  WorkerConfig worker{};
  TEST_ASSERT_TRUE(findWorkerConfigByMac(first.data(), worker));
  TEST_ASSERT_EQUAL_UINT32(DEFAULT_WATER_INTERVAL, worker.waterIntervals[0]);
  TEST_ASSERT_EQUAL_UINT32(0, worker.lastAutoWateringUtcSec[0]);
}
}  // namespace

int64_t esp_timer_get_time() { return nowUs; }
uint64_t clockGetCurrentEpochSec() { return epoch + nowUs / 1000000; }
void vTaskDelay(TickType_t ms) {
  const int64_t end = nowUs + ms * 1000LL;
  while (!events.empty() && events.begin()->first <= end) {
    auto next = events.begin();
    nowUs = next->first;
    auto run = next->second;
    events.erase(next);
    run();
  }
  nowUs = end;
}
bool clockIsValid() { return true; }
uint32_t clockGetCurrentTimeOfDaySec() { return nowUs / 1000000; }
bool otaIsActive() { return false; }
bool workerOtaIsActive() { return false; }
bool btMainTakeSleepRequest(uint8_t[6], uint32_t) { return false; }
bool btMainWaitForStatus(const uint8_t mac[6], uint32_t, const BtMessageId&, uint32_t,
                         WorkerNode& out) {
  WorkerNode node{};
  if (!getWorkerNode(mac, node)) return false;
  ++node.status.messageId.sequence;
  recordWorkerStatus(mac, node.status, nowUs);
  return getWorkerNode(mac, out);
}
void analogSetPinAttenuation(int, int) {}
int analogReadMilliVolts(int) { return tankLow ? 2000 : 3100; }
void pinMode(int, int) {}
void digitalWrite(int, int value) { trace.push_back(value == HIGH ? "pump on" : "pump off"); }
BtSendResult btMainSendCommand(const uint8_t mac[6], const uint8_t* body,
                               size_t len, int retries, uint32_t timeoutMs,
                               BtBeforeTransmitCb before, void* context, uint32_t autoGeneration) {
  if (!autoGeneration && stopAtManualProbe && body[0] == BT_TLV::TYPE_CMD_PROBE)
    throw EndOfSchedule{};
  BtMessageId id{123, static_cast<uint32_t>(sent.size() + 1)};
  auto start = [&] {
    trace.push_back("send " + std::to_string(mac[5]));
    sent.push_back({macOf(mac), id, {body, body + len}, retries, timeoutMs, nowUs});
    return true;
  };
  bool started = autoGeneration ? AutomaticCommand(autoGeneration, body[0]).tryStart(start)
                                : start();
  if (!started) {
    return {BtSendStatus::TRANSMIT_FAILED, {}, false, 0, {}};
  }
  if (before) before(id, context);
  return reply(sent.back());
}
void esp_read_mac(uint8_t mac[6], esp_mac_type_t) { std::fill_n(mac, 6, 0); }
void autoRecoverySetArmed(bool armed) {
  if (!armed && traceReset) {
    Preferences prefs;
    prefs.begin("plant", true);
    trace.push_back(prefs.getUInt("wcount", 0) ? "disarm before clear" : "disarm after clear");
    prefs.end();
  }
}
void clockResetToDefault() {
  Preferences prefs;
  prefs.begin("plant", true);
  trace.push_back(prefs.getUInt("wcount", 0) ? "clock reset before clear" : "clock reset after clear");
  prefs.end();
  setSavedUtc(epoch, true);
}

void setup() {
  UNITY_BEGIN();
  pumpBegin();
  RUN_TEST(lostAckStillCompletesBothWorkers);
  RUN_TEST(lowTankBeforeStartLeavesPumpOff);
  RUN_TEST(lowTankDuringPrimingSkipsAllWorkers);
  RUN_TEST(lowTankDuringWaitAbandonsUnconfirmedCommand);
  RUN_TEST(lowTankBetweenWorkersRetainsOnlyFirstCompletion);
  RUN_TEST(unrelatedCompletionsExpireAtLastTransmitPlusDurationsAndMargin);
  RUN_TEST(staleAndLegacyWorkersNeverStartPump);
  RUN_TEST(manualQueueWatersWithoutPumpOrAutomaticCooldown);
  RUN_TEST(cancelDuringWakeSendsNoAutomaticCommands);
  RUN_TEST(cancelDuringFirstProbeSkipsWaterAndSleep);
  RUN_TEST(cancelDuringPrimingSurvivesRapidRearm);
  RUN_TEST(cancelWhileRadioBlockedStopsPumpAndRejectsLateCompletion);
  RUN_TEST(cancelDuringCompletionWaitKeepsEarlierWorkerConfirmation);
  RUN_TEST(windowClosesDuringFirstWorkerAndItFinishes);
  RUN_TEST(cancelDuringSleepSkipsRemainingWorkers);
  RUN_TEST(dailyWindowIncludesBoundariesAcrossMidnight);
  RUN_TEST(settingsEditsRestartDebounceAndClockRebaseSurvivesReload);
  RUN_TEST(settingsEditPreservesNewerCheckpointAndOtherPreferences);
  RUN_TEST(removedWorkerDiscardsReadingsAndIgnoresLateStatus);
  RUN_TEST(controllerResetStopsPumpThenClearsWorkersAndCredentials);
  RUN_TEST(legacyCheckpointAndShortWorkerRecordsLoadWithDefaults);
  UNITY_END();
}
