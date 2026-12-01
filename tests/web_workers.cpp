#include <ArduinoJson.h>
#include "WebJsonResponse.h"
#include <unity.h>
#include <vector>

#include "ClockManager.h"
#include "OtaManager.h"
#include "Pump.h"
#include "SettingsStorage.h"
#include "WateringManager.h"
#include "WorkerOtaManager.h"
#include "WorkerRegistry.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "WebRoutes.h"

namespace {
ControllerWebServer server;
const uint8_t mac[] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
const char* const worker = R"({"mac":"aabbccddeeff"})";
bool supportsCompletion, acceptWater, automatic;
uint16_t queuedMask;
std::vector<uint16_t> queuedDurations;

void post(const char* path, const char* body, int expectedStatus, const char* expectedText) {
  server.beginRequest(HTTP_POST, path, body);
  server.complete();
  TEST_ASSERT_EQUAL_INT(expectedStatus, server.status);
  TEST_ASSERT_EQUAL_STRING("text/plain", server.contentType.c_str());
  TEST_ASSERT_EQUAL_STRING(expectedText, server.response.c_str());
}

JsonDocument readList() {
  server.complete();
  TEST_ASSERT_EQUAL_INT(200, server.status);
  TEST_ASSERT_EQUAL_STRING("application/json", server.contentType.c_str());
  TEST_ASSERT_TRUE(server.completeFraming);
  JsonDocument doc;
  TEST_ASSERT_FALSE(deserializeJson(doc, server.response));
  TEST_ASSERT_TRUE(doc.is<JsonArray>());
  return doc;
}

JsonDocument listNodes(const char* path = "/nodes") {
  server.beginRequest(HTTP_GET, path);
  return readList();
}

void workerEditsRoundTripThroughTheStreamedList() {
  TEST_ASSERT_TRUE(resetStoredSettings());
  post("/worker/add", R"({"mac":"aabbccddeeff","name":"Old","workerName":"Balcony"})", 200, "OK");
  JsonDocument nodes = listNodes();
  TEST_ASSERT_EQUAL_UINT(1, nodes.size());
  TEST_ASSERT_EQUAL_STRING("AABBCCDDEEFF", nodes[0]["mac"].as<const char*>());
  TEST_ASSERT_EQUAL_STRING("Balcony", nodes[0]["workerName"].as<const char*>());
  TEST_ASSERT_EQUAL_UINT(2000, nodes[0]["pots"][0]["threshold"].as<unsigned>());
  TEST_ASSERT_EQUAL_UINT(5, nodes[0]["pots"][0]["duration"].as<unsigned>());
  TEST_ASSERT_TRUE(nodes[0]["rssi"].isNull());
  TEST_ASSERT_TRUE(nodes[0]["pots"][0]["soilRaw"].isNull());
  TEST_ASSERT_TRUE(nodes[0]["lastSyncAgo"].isNull());
  TEST_ASSERT_TRUE(listNodes("/nodes/versions")[0]["firmwareVersion"].isNull());

  post("/worker/update",
       R"({"mac":"aabbccddeeff","potIndex":0,"waterInterval":3600,"duration":12,"threshold":1234,"name":"Mint"})",
       200, "OK");
  nodes = listNodes();
  JsonObject pot = nodes[0]["pots"][0].as<JsonObject>();
  TEST_ASSERT_EQUAL_STRING("Mint", pot["name"].as<const char*>());
  TEST_ASSERT_EQUAL_UINT(1234, pot["threshold"].as<unsigned>());
  TEST_ASSERT_EQUAL_UINT(12, pot["duration"].as<unsigned>());
  TEST_ASSERT_EQUAL_UINT(3600, pot["waterInterval"].as<unsigned>());
  post("/worker/remove", worker, 200, "OK");
  TEST_ASSERT_EQUAL_UINT(0, listNodes().size());
}

void invalidEditsRetainTheExistingErrorResponses() {
  TEST_ASSERT_TRUE(resetStoredSettings());
  post("/worker/add", worker, 200, "OK");
  post("/worker/add", R"({"mac":"aabbccddeeff","threshold":4096})", 400, "BAD_VALUES");
  post("/worker/update", R"({"mac":"aabbccddeeff","duration":"2"})", 400, "BAD_VALUES");
  post("/worker/update", R"({"mac":"aabbccddeeff","potIndex":0})", 400, "BAD_WATER_INTERVAL");
  post("/worker/update", R"({"mac":"aabbccddeeff","potIndex":-1})", 400, "BAD_POT_INDEX");
  post("/worker/update", R"({"mac":"aabbccddeeff","name":false,"workerName":"Mint"})", 400, "BAD_NAME");
  post("/worker/update", "", 400, "EMPTY");
  post("/worker/remove", "{}", 400, "BAD_JSON");
  post("/worker/update", "[]", 400, "BAD_JSON");
  String padded(worker);
  padded.append(1024 - padded.size(), ' ');
  post("/worker/update", padded.c_str(), 200, "OK");
  padded += " ";
  post("/worker/remove", padded.c_str(), 413, "BODY_TOO_LARGE");
  WorkerConfig config{};
  TEST_ASSERT_TRUE(findWorkerConfigByMac(mac, config));
  TEST_ASSERT_EQUAL_UINT16(2000, config.thresholds[0]);
  TEST_ASSERT_EQUAL_UINT16(5, config.durations[0]);
}

void fullRegistryStreamsInBoundedWritesAndVersionPollOmitsPotData() {
  TEST_ASSERT_TRUE(resetStoredSettings());
  const char* name = u8"苗圃 \"Mint\" \\ West";
  for (int i = 0; i < MAX_WORKER_COUNT; ++i) {
    char address[13];
    snprintf(address, sizeof(address), "AABBCCDDEE%02X", i);
    TEST_ASSERT_TRUE(addWorkerByHex(address, 1200, 5, name));
    WorkerStatus status{};
    status.messageId.sequence = 1;
    status.potCount = MAX_POTS_PER_DEVICE;
    status.batteryMv = 4000;
    status.firmwareVersion = UINT32_MAX - i;
    status.rssi = -70;
    uint8_t target[6];
    TEST_ASSERT_TRUE(macFromHexString(address, target));
    for (int p = 0; p < MAX_POTS_PER_DEVICE; ++p) {
      status.soils[p] = 1800 + p;
      TEST_ASSERT_TRUE(updateWorkerByHex(address, 1200, 5, 3600, name, p));
    }
    TEST_ASSERT_EQUAL_INT(static_cast<int>(WorkerStatusResult::Accepted),
                          static_cast<int>(recordWorkerStatus(target, status, 2000000)));
  }
  for (bool http11 : {true, false}) {
    server.beginRequest(HTTP_GET, "/nodes");
    server.http11 = http11;
    server.socket.maxWrite = 17;
    JsonDocument nodes = readList();
    TEST_ASSERT_EQUAL_INT(http11, server.chunkedResponse);
    TEST_ASSERT_TRUE(server.socket.largestWrite <= 519);  // 512 bytes plus chunk framing
    TEST_ASSERT_TRUE(server.response.size() > 16000);
    TEST_ASSERT_EQUAL_UINT(MAX_WORKER_COUNT, nodes.size());
    for (int i = 0; i < MAX_WORKER_COUNT; ++i) {
      JsonObject node = nodes[i];
      TEST_ASSERT_EQUAL_STRING(name, node["workerName"].as<const char*>());
      TEST_ASSERT_EQUAL_INT(-70, node["rssi"].as<int>());
      TEST_ASSERT_EQUAL_UINT(8, node["lastSyncAgo"].as<unsigned>());
      TEST_ASSERT_EQUAL_UINT32(UINT32_MAX - i, node["firmwareVersion"].as<uint32_t>());
      TEST_ASSERT_EQUAL_UINT(MAX_POTS_PER_DEVICE, node["pots"].size());
      for (int p = 0; p < MAX_POTS_PER_DEVICE; ++p) {
        TEST_ASSERT_EQUAL_STRING(name, node["pots"][p]["name"].as<const char*>());
        TEST_ASSERT_EQUAL_UINT(1800 + p, node["pots"][p]["soil"].as<unsigned>());
      }
    }
  }
  server.beginRequest(HTTP_GET, "/nodes");
  server.socket.remaining = 850;
  server.complete();
  TEST_ASSERT_FALSE(server.completeFraming);
  TEST_ASSERT_EQUAL_INT(1, server.socket.failedWrites);
  JsonDocument versions = listNodes("/nodes/versions");
  TEST_ASSERT_EQUAL_UINT(MAX_WORKER_COUNT, versions.size());
  for (int i = 0; i < MAX_WORKER_COUNT; ++i) {
    char expected[13];
    snprintf(expected, sizeof(expected), "AABBCCDDEE%02X", i);
    TEST_ASSERT_EQUAL_UINT(2, versions[i].size());
    TEST_ASSERT_EQUAL_STRING(expected, versions[i]["mac"].as<const char*>());
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX - i, versions[i]["firmwareVersion"].as<uint32_t>());
  }
}

void registryEditsDuringTransmissionKeepRecordsConsistent() {
  TEST_ASSERT_TRUE(resetStoredSettings());
  for (const char* address : {"000000000001", "000000000002", "000000000003"})
    TEST_ASSERT_TRUE(addWorkerByHex(address, 1200, 5));
  TEST_ASSERT_TRUE(updateWorkerByHex("000000000001", 1200, 5, 3600, "original", 15));
  server.beginRequest(HTTP_GET, "/nodes");
  server.socket.afterFirstWrite = [] {
    TEST_ASSERT_TRUE(updateWorkerByHex("000000000001", 1200, 5, 3600, "later", 15));
    TEST_ASSERT_TRUE(removeWorkerByHex("000000000002"));
    TEST_ASSERT_TRUE(addWorkerByHex("000000000003", 1200, 5, "updated third"));
    TEST_ASSERT_TRUE(addWorkerByHex("000000000004", 1200, 5));
  };
  JsonDocument nodes = readList();
  TEST_ASSERT_EQUAL_UINT(2, nodes.size());
  TEST_ASSERT_EQUAL_STRING("original", nodes[0]["pots"][15]["name"].as<const char*>());
  TEST_ASSERT_EQUAL_STRING("000000000003", nodes[1]["mac"].as<const char*>());
  TEST_ASSERT_EQUAL_STRING("updated third", nodes[1]["workerName"].as<const char*>());
  TEST_ASSERT_EQUAL_UINT(3, listNodes().size());
}

void manualWateringUsesTheSelectedPotsAndReportsQueueAvailability() {
  TEST_ASSERT_TRUE(resetStoredSettings());
  post("/worker/add", worker, 200, "OK");
  post("/worker/update", R"({"mac":"aabbccddeeff","potIndex":1,"waterInterval":3600,"duration":12})", 200, "OK");
  queuedDurations.clear();
  automatic = true;
  post("/worker/water", worker, 409, "AUTO_MODE");
  automatic = false;
  supportsCompletion = false;
  post("/worker/water", worker, 409, "WORKER_REQUIRES_V6_STATUS");
  TEST_ASSERT_TRUE(queuedDurations.empty());
  supportsCompletion = true;
  acceptWater = true;
  post("/worker/water", worker, 202, "QUEUED");
  TEST_ASSERT_EQUAL_UINT16(3, queuedMask);
  const uint16_t expected[] = {5, 12};
  TEST_ASSERT_EQUAL_UINT(2, queuedDurations.size());
  TEST_ASSERT_EQUAL_UINT16_ARRAY(expected, queuedDurations.data(), 2);
  acceptWater = false;
  post("/worker/water", R"({"mac":"aabbccddeeff","potIndex":1,"duration":4})", 503, "BUSY");
  TEST_ASSERT_EQUAL_UINT16(2, queuedMask);
  TEST_ASSERT_EQUAL_UINT(1, queuedDurations.size());
  TEST_ASSERT_EQUAL_UINT16(4, queuedDurations[0]);
}
}  // namespace

int64_t esp_timer_get_time() { return 10000000; }
uint64_t clockGetCurrentEpochSec() { return 1700000000; }
void esp_read_mac(uint8_t out[6], esp_mac_type_t) { memcpy(out, mac, 6); }
bool otaIsActive() { return false; }
bool workerOtaIsActive() { return false; }
bool getAutoEnabled() { return automatic; }
bool wateringWorkerSupportsCompletion(const uint8_t[6]) { return supportsCompletion; }
bool wateringQueueManual(const uint8_t target[6], uint16_t mask, const uint16_t* durations,
                         size_t count) {
  TEST_ASSERT_EQUAL_HEX8_ARRAY(mac, target, sizeof(mac));
  queuedMask = mask;
  queuedDurations.assign(durations, durations + count);
  return acceptWater;
}

void setup() {
  registerWorkerRoutes(server);
  UNITY_BEGIN();
  RUN_TEST(workerEditsRoundTripThroughTheStreamedList);
  RUN_TEST(invalidEditsRetainTheExistingErrorResponses);
  RUN_TEST(fullRegistryStreamsInBoundedWritesAndVersionPollOmitsPotData);
  RUN_TEST(registryEditsDuringTransmissionKeepRecordsConsistent);
  RUN_TEST(manualWateringUsesTheSelectedPotsAndReportsQueueAvailability);
  UNITY_END();
}
