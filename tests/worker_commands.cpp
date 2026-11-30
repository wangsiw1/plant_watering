#include <unity.h>
#include <array>
#include <functional>
#include <string>
#include <vector>

#include "BluetoothWorker.h"
#include "BluetoothTransport.h"
#include "Sensor.h"
#include "Valve.h"
#include "esp_mac.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "freertos/queue.h"
#include "freertos/task.h"

using namespace BT_TLV;
namespace {
const std::array<uint8_t, 6> workerMac{2, 0, 0, 0, 0, 1};
const NimBLEAdvertisedDevice mainDevice{{1, 0, 0, 0, 0, 1}};
const NimBLEAdvertisedDevice otherDevice{{1, 0, 0, 0, 0, 2}};
const std::vector<uint8_t> water{0x32, 5, 2, 0, 5, 6, 4, 0, 2, 0, 3};
const std::vector<uint8_t> sleepCommand{0x31, 4, 4, 0, 0, 0, 60};
BtTransport::AdvertHandler receiveAdvert;
void (*controlTask)(void*);
int64_t nowUs = 1000;
BtMessageId id;
BtMessageId incoming;
bool ackStarts;
bool shuttingDown;
bool shutdownOnValveRequest;
std::vector<std::string> trace;
std::vector<int64_t> valveTimes;
std::vector<std::vector<uint8_t>> responses;
std::array<uint8_t, 6> lastResponseTarget;
std::function<void()> duringDelay;
uint16_t soil;

void receive(const std::vector<uint8_t>& body,
             const NimBLEAdvertisedDevice& sender = mainDevice) {
  uint8_t packet[MAX_PACKET_SIZE];
  size_t size = BT_TLV::encodePacket(workerMac.data(), incoming, body.data(), body.size(), packet);
  TEST_ASSERT_GREATER_THAN_UINT(2, size);
  receiveAdvert(packet + 2, size - 2, &sender);
}

void drainCommands() {
  try {
    controlTask(nullptr);
  } catch (const HostTaskBlocked&) {
    // The real control task processed all available commands.
  }
}

void beginCase() {
  nowUs += 300000000;
  btWorkerExpirePairing();
  TEST_ASSERT_FALSE(mainMacIsSet());
  id.sessionId = 0x0102030405060708ULL;
  ++id.sequence;
  incoming = id;
  ackStarts = true;
  shuttingDown = false;
  shutdownOnValveRequest = false;
  trace.clear();
  responses.clear();
  valveTimes.clear();
  duringDelay = {};
  soil = 1111;
}

void assertTrace(std::initializer_list<const char*> expected) {
  TEST_ASSERT_EQUAL_UINT(expected.size(), trace.size());
  size_t i = 0;
  for (auto text : expected) TEST_ASSERT_EQUAL_STRING(text, trace[i++].c_str());
}

void assertAckId(const BtMessageId& actual) {
  TEST_ASSERT_EQUAL_UINT64(id.sessionId, actual.sessionId);
  TEST_ASSERT_EQUAL_UINT32(id.sequence, actual.sequence);
}

void retriesDuringAndAfterWateringNeverReopenValves() {
  beginCase();
  int64_t start = nowUs;
  receive(water);
  duringDelay = [] { receive(water); };
  drainCommands();
  receive(water);
  drainCommands();
  assertTrace({"ack finished", "valve 1", "repeat ack", "valve 0",
               "valve 4", "valve 0", "done", "done"});
  const int64_t expectedTimes[] = {start, start + 2000000, start + 2050000, start + 5050000};
  TEST_ASSERT_EQUAL_INT64_ARRAY(expectedTimes, valveTimes.data(), 4);
  const uint8_t expected[] = {0x42, 5, 2, 0, 5, 8, 12, 1, 2, 3, 4, 5, 6, 7, 8,
                              0, 0, 0, static_cast<uint8_t>(id.sequence)};
  TEST_ASSERT_EQUAL_UINT(2, responses.size());
  for (auto& body : responses) {
    TEST_ASSERT_EQUAL_UINT(sizeof(expected), body.size());
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, body.data(), sizeof(expected));
  }
}

void failedAckPermitsCleanWaterRetry() {
  beginCase();
  ackStarts = false;
  receive(water);
  drainCommands();
  assertTrace({"ack failed"});
  ackStarts = true;
  receive(water);
  drainCommands();
  assertTrace({"ack failed", "ack finished", "valve 1", "valve 0", "valve 4", "valve 0", "done"});
}

void shutdownAfterAckSuppressesValveOperationAndCompletion() {
  beginCase();
  shutdownOnValveRequest = true;
  receive(water);
  drainCommands();
  ++incoming.sequence;
  receive(water);
  receive(sleepCommand);
  drainCommands();
  assertTrace({"ack finished", "valve blocked"});
  TEST_ASSERT_TRUE(responses.empty());
}

void invalidCommandsProduceNoPairingAckOrValveAction() {
  beginCase();
  for (auto body : std::vector<std::vector<uint8_t>>{
           {0x32, 5, 2, 0, 0, 6, 2, 0, 1},  // empty mask
           {0x32, 5, 2, 1, 0, 6, 2, 0, 1},  // outside the eight-pot worker
           {0x32, 5, 2, 0, 5, 6, 2, 0, 1},  // two pots, one duration
           {0x32, 5, 2, 0, 1, 6, 2, 0, 0},
           {0x32, 5, 2, 0, 1, 6, 2, 0, 61},
           {0x32, 5, 2, 0, 1, 6, 2, 0}}) {   // incomplete duration
    receive(body);
    drainCommands();
  }
  TEST_ASSERT_FALSE(mainMacIsSet());
  assertTrace({});
}

void repeatedProbeReusesSnapshotAndPairingExpiresOnlyWhenIdle() {
  beginCase();
  receive({TYPE_CMD_PROBE});
  drainCommands();
  TEST_ASSERT_TRUE(mainMacIsSet());
  soil = 2222;
  receive({TYPE_CMD_PROBE});
  drainCommands();
  receive(water, otherDevice);
  drainCommands();
  assertTrace({"status", "status"});
  TEST_ASSERT_TRUE(responses[0] == responses[1]);
  BtMessageId request{};
  TEST_ASSERT_TRUE(btTlvReadOptionalMessageId(responses[0].data() + 1, responses[0].size() - 1,
                                              FIELD_REQUEST_ID, request));
  assertAckId(request);
  nowUs += 299999999;
  btWorkerExpirePairing();
  TEST_ASSERT_TRUE(mainMacIsSet());
  ++nowUs;
  btWorkerExpirePairing();
  TEST_ASSERT_FALSE(mainMacIsSet());
}

void queuedCommandKeepsItsControllerUntilCompletion() {
  beginCase();
  receive({TYPE_ACK}, otherDevice);
  assertTrace({"received ack"});
  TEST_ASSERT_FALSE(mainMacIsSet());
  receive({TYPE_CMD_PROBE});
  nowUs += 300000000;
  btWorkerExpirePairing();
  TEST_ASSERT_TRUE(mainMacIsSet());
  receive({TYPE_ACK}, otherDevice);
  assertTrace({"received ack"});
  receive({TYPE_ACK});
  drainCommands();
  assertTrace({"received ack", "received ack", "status"});
  btWorkerExpirePairing();
  TEST_ASSERT_TRUE(mainMacIsSet());
}

void newControllerGetsFreshProbeEvenWithSameMessageId() {
  beginCase();
  receive({TYPE_CMD_PROBE});
  drainCommands();
  nowUs += 300000000;
  btWorkerExpirePairing();
  soil = 2222;
  receive({TYPE_CMD_PROBE}, otherDevice);
  drainCommands();
  assertTrace({"status", "status"});
  uint16_t soils[WORKER_POT_COUNT];
  size_t count = 0;
  const auto& reply = responses.back();
  TEST_ASSERT_TRUE(btTlvReadRequiredU16Array(reply.data() + 1, reply.size() - 1,
                                             FIELD_SOIL_LIST, soils, WORKER_POT_COUNT, count));
  TEST_ASSERT_EQUAL_UINT(WORKER_POT_COUNT, count);
  TEST_ASSERT_EQUAL_UINT16(soil, soils[0]);
}

void periodicStatusUsesCurrentPairingAndLeavesProbeReplyIntact() {
  beginCase();
  btWorkerAdvertiseStatus();
  TEST_ASSERT_EQUAL_UINT8_ARRAY(BROADCAST_MAC, lastResponseTarget.data(), 6);
  receive({TYPE_CMD_PROBE});
  drainCommands();
  soil = 2222;
  btWorkerAdvertiseStatus();
  TEST_ASSERT_EQUAL_UINT8_ARRAY(mainDevice.mac, lastResponseTarget.data(), 6);
  receive({TYPE_CMD_PROBE});
  drainCommands();
  assertTrace({"status", "status", "status", "status"});
  TEST_ASSERT_TRUE(responses[0] != responses[2]);
  TEST_ASSERT_TRUE(responses[1] == responses[3]);
}

void otaPrepareRequiresFinishedAck() {
  beginCase();
  ackStarts = false;
  receive({TYPE_CMD_OTA_PREPARE});
  drainCommands();
  ackStarts = true;
  receive({TYPE_CMD_OTA_PREPARE});
  drainCommands();
  assertTrace({"ack failed", "ack finished", "ota window"});
}

void sleepRequiresFinishedAckAndDuplicatesOnlyReack() {
  beginCase();
  ackStarts = false;
  receive(sleepCommand);
  drainCommands();
  assertTrace({"ack failed"});
  ackStarts = true;
  receive(sleepCommand);
  drainCommands();
  receive(sleepCommand);
  drainCommands();
  assertTrace({"ack failed", "ack finished", "valve 0", "wake 60000000", "sleep", "repeat ack"});
}

void trimmedMeanRemovesExactlyOneOfEachExtreme() {
  const uint16_t samples[] = {65535, 0, 65535, 10, 0, 20};
  TEST_ASSERT_EQUAL_UINT16(16391, trimmedMean(samples, 6));
  TEST_ASSERT_EQUAL_UINT16(0, trimmedMean(samples, 2));
  const uint16_t equal[] = {3000, 3000, 3000};
  TEST_ASSERT_EQUAL_UINT16(3000, trimmedMean(equal, 3));
}
}  // namespace

void esp_read_mac(uint8_t mac[6], esp_mac_type_t) {
  std::copy(workerMac.begin(), workerMac.end(), mac);
}
void BtTransport::getSourceMac(const NimBLEAdvertisedDevice* sender, uint8_t out[6]) {
  std::copy_n(sender->mac, 6, out);
}
int64_t esp_timer_get_time() { return nowUs; }
void vTaskDelay(TickType_t ms) {
  if (duringDelay) {
    auto event = duringDelay;
    duringDelay = {};
    event();
  }
  nowUs += ms * 1000LL;
}
int xTaskCreate(void (*task)(void*), const char*, unsigned, void*, unsigned, void*) {
  controlTask = task;
  return pdPASS;
}
bool valveSetMask(uint16_t mask) {
  if (shutdownOnValveRequest) shuttingDown = true;
  if (shuttingDown) {
    trace.push_back("valve blocked");
    return false;
  }
  valveTimes.push_back(nowUs);
  trace.push_back("valve " + std::to_string(mask));
  return true;
}
bool valveIsShuttingDown() { return shuttingDown; }
bool getWorkerSensorSnapshot(WorkerSensorSnapshot& snapshot) {
  snapshot = {};
  snapshot.batteryMv = 3700;
  snapshot.soils[0] = soil;
  return true;
}
void esp_sleep_enable_timer_wakeup(uint64_t us) { trace.push_back("wake " + std::to_string(us)); }
void esp_deep_sleep_start() { trace.push_back("sleep"); }
bool btCryptoInit() { return true; }
void workerOtaServiceBegin() {}
void workerOtaOpenWindow(const uint8_t sourceMac[6], const BtMessageId& requestId, uint32_t windowMs) {
  TEST_ASSERT_EQUAL_UINT8_ARRAY(mainDevice.mac, sourceMac, 6);
  assertAckId(requestId);
  TEST_ASSERT_EQUAL_UINT32(120000, windowMs);
  trace.push_back("ota window");
}
namespace BtTransport {
void setAdvertHandler(AdvertHandler cb) { receiveAdvert = cb; }
void installScanCallbacks() {}
bool startScan() { return true; }
bool initSender() { return true; }
void markAck(const uint8_t[6], const BtMessageId& ackId, uint8_t) {
  assertAckId(ackId);
  trace.push_back("received ack");
}
bool queueAck(const uint8_t[6], const BtMessageId& ackId) {
  assertAckId(ackId);
  trace.push_back("repeat ack");
  return true;
}
BtSendResult sendAckAndWait(const uint8_t[6], const BtMessageId& ackId) {
  assertAckId(ackId);
  trace.push_back(ackStarts ? "ack finished" : "ack failed");
  return {ackStarts ? BtSendStatus::SENT : BtSendStatus::TRANSMIT_FAILED, ackId, ackStarts, nowUs, {}};
}
BtSendResult sendCommand(const uint8_t targetMac[6], const uint8_t* body, size_t len,
                         int, uint32_t, BtBeforeTransmitCb, void*, const BtTransmitGuard*) {
  std::copy_n(targetMac, 6, lastResponseTarget.begin());
  trace.push_back(body[0] == TYPE_EVENT_WATER_DONE ? "done" : "status");
  responses.emplace_back(body, body + len);
  return {};
}
}  // namespace BtTransport

void setup() {
  btWorkerBegin();
  UNITY_BEGIN();
  RUN_TEST(retriesDuringAndAfterWateringNeverReopenValves);
  RUN_TEST(failedAckPermitsCleanWaterRetry);
  RUN_TEST(shutdownAfterAckSuppressesValveOperationAndCompletion);
  RUN_TEST(invalidCommandsProduceNoPairingAckOrValveAction);
  RUN_TEST(repeatedProbeReusesSnapshotAndPairingExpiresOnlyWhenIdle);
  RUN_TEST(queuedCommandKeepsItsControllerUntilCompletion);
  RUN_TEST(newControllerGetsFreshProbeEvenWithSameMessageId);
  RUN_TEST(periodicStatusUsesCurrentPairingAndLeavesProbeReplyIntact);
  RUN_TEST(otaPrepareRequiresFinishedAck);
  RUN_TEST(sleepRequiresFinishedAckAndDuplicatesOnlyReack);
  RUN_TEST(trimmedMeanRemovesExactlyOneOfEachExtreme);
  UNITY_END();
}
