#include <unity.h>
#include <ArduinoJson.h>
#include "WebJsonResponse.h"

#include "OtaManager.h"
#include "Pump.h"
#include "Settings.h"
#include "WorkerOtaManager.h"
#include "esp_mac.h"
#include "WebRoutes.h"

namespace {
ControllerWebServer server;
const char* const paths[] = {"/ota/main", "/ota/worker"};
RuntimeSnapshot runtime{};
OtaStatusSnapshot controller{};
WorkerOtaStatusSnapshot worker{};
int pumpStops;
const uint8_t bytes[] = {0x00, 0x80, 0xff};

JsonDocument response(int code) {
  JsonDocument doc;
  TEST_ASSERT_EQUAL_INT(code, server.status);
  TEST_ASSERT_EQUAL_STRING("application/json", server.contentType.c_str());
  TEST_ASSERT_FALSE(deserializeJson(doc, server.response));
  return doc;
}

void resetDevice() {
  runtime = {};
  controller = {};
  worker = {};
  pumpStops = 0;
}

void uploadSuccessfully(const char* path) {
  server.beginRequest(HTTP_POST, path);
  server.chunk(UPLOAD_FILE_START);
  server.chunk(UPLOAD_FILE_WRITE, bytes, sizeof(bytes));
  server.chunk(UPLOAD_FILE_END);
  server.complete();
  JsonDocument doc = response(200);
  TEST_ASSERT_TRUE(doc["ok"].as<bool>());
  TEST_ASSERT_EQUAL_UINT(sizeof(bytes), doc["imageSize"].as<unsigned>());
  bool isController = strcmp(path, "/ota/main") == 0;
  TEST_ASSERT_EQUAL_UINT(isController ? 8 : 7, doc["version"].as<unsigned>());
  if (isController) TEST_ASSERT_TRUE(doc["rebooting"].as<bool>());
  else TEST_ASSERT_TRUE(doc["rebooting"].isNull());
}

void missingFilesAndBusyRequestsDoNotStartAnUpdate() {
  for (const char* path : paths) {
    resetDevice();
    server.beginRequest(HTTP_POST, path);
    server.complete();
    TEST_ASSERT_EQUAL_STRING("missing_firmware_file", response(400)["error"].as<const char*>());
    runtime.state = WATERING;
    server.beginRequest(HTTP_POST, path);
    server.chunk(UPLOAD_FILE_START);
    server.chunk(UPLOAD_FILE_END);
    server.complete();
    TEST_ASSERT_EQUAL_STRING("system_busy", response(400)["error"].as<const char*>());
    runtime.autoEnabled = true;
    server.beginRequest(HTTP_POST, path);
    server.chunk(UPLOAD_FILE_START);
    server.complete();
    TEST_ASSERT_EQUAL_STRING("AUTO_MODE", response(409)["error"].as<const char*>());
    TEST_ASSERT_EQUAL_INT(0, pumpStops);
  }
}

void disconnectReleasesTheUploadBeforeTheNextRequest() {
  for (const char* path : paths) {
    resetDevice();
    server.beginRequest(HTTP_POST, path);
    server.chunk(UPLOAD_FILE_START);
    server.chunk(UPLOAD_FILE_WRITE, bytes, sizeof(bytes));
    TEST_ASSERT_TRUE(controller.active || worker.active);
    server.chunk(UPLOAD_FILE_ABORTED);
    TEST_ASSERT_EQUAL_INT(0, server.status);
    TEST_ASSERT_FALSE(controller.active);
    TEST_ASSERT_FALSE(worker.active);
    TEST_ASSERT_EQUAL_INT(READY, runtime.state);
    // The ESP32 parser returns immediately on disconnect, skipping complete().
    uploadSuccessfully(path);
    TEST_ASSERT_EQUAL_INT(2, pumpStops);
  }
}

void successfulControllerUpdateStaysArmedIfClientDisconnectsAfterFileEnd() {
  resetDevice();
  server.beginRequest(HTTP_POST, "/ota/main");
  server.chunk(UPLOAD_FILE_START);
  server.chunk(UPLOAD_FILE_WRITE, bytes, sizeof(bytes));
  server.chunk(UPLOAD_FILE_END);
  server.chunk(UPLOAD_FILE_ABORTED);
  TEST_ASSERT_TRUE(otaUploadSucceeded());
  TEST_ASSERT_TRUE(controller.active);
  TEST_ASSERT_EQUAL_INT(UPDATING, runtime.state);
}

void statusPollsPreserveTypesAndEscapeMessages() {
  resetDevice();
  controller.firmwareVersion = UINT32_MAX;
  server.beginRequest(HTTP_GET, "/ota/status");
  server.socket.maxWrite = 1;
  server.complete();
  JsonDocument status = response(200);
  TEST_ASSERT_TRUE(server.completeFraming);
  TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, status["packageVersion"].as<uint32_t>());
  TEST_ASSERT_TRUE(status["active"].is<bool>());
  TEST_ASSERT_TRUE(status["error"].isNull());
  TEST_ASSERT_EQUAL_STRING("en", status["language"].as<const char*>());

  worker.targetMac[5] = 0xab;
  strcpy(worker.message, u8"retry \"更新\"\\path\n\t\x01");
  server.beginRequest(HTTP_GET, "/ota/worker/status");
  server.complete();
  status = response(200);
  TEST_ASSERT_TRUE(server.completeFraming);
  TEST_ASSERT_EQUAL_STRING("0000000000AB", status["targetMac"].as<const char*>());
  TEST_ASSERT_EQUAL_STRING(worker.message, status["message"].as<const char*>());
}

void oversizedDeploymentBodyReturnsJsonBeforeStoppingThePump() {
  resetDevice();
  String body(1025, ' ');
  server.beginRequest(HTTP_POST, "/ota/worker/start", body.c_str());
  server.complete();
  TEST_ASSERT_EQUAL_STRING("BODY_TOO_LARGE", response(413)["error"].as<const char*>());
  TEST_ASSERT_TRUE(server.completeFraming);
  TEST_ASSERT_EQUAL_INT(0, pumpStops);
}
}  // namespace

bool getAutoEnabled() { return runtime.autoEnabled; }
void getRuntimeSnapshot(RuntimeSnapshot& out) { out = runtime; }
void setRuntimeState(State state, uint32_t) { runtime.state = state; }
void stopPump() { ++pumpStops; }
void getSettingsSnapshot(Settings& out) { out = {}; }
void esp_read_mac(uint8_t[6], esp_mac_type_t) {}

bool otaIsActive() { return controller.active; }
bool otaUploadStart() {
  controller = {};
  controller.active = true;
  return true;
}
bool otaUploadConsume(const uint8_t* data, size_t len) {
  TEST_ASSERT_EQUAL_UINT(sizeof(bytes), len);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(bytes, data, len);
  controller.imageBytesReceived += len;
  return true;
}
bool otaUploadFinish() {
  controller.state = OtaUpdateState::READY_TO_REBOOT;
  controller.expectedImageBytes = controller.imageBytesReceived;
  controller.firmwareVersion = 8;
  return true;
}
bool otaUploadSucceeded() { return controller.state == OtaUpdateState::READY_TO_REBOOT; }
void otaUploadAbort(const char*) {
  if (!otaUploadSucceeded()) controller.state = OtaUpdateState::FAILED;
}
void otaReleaseFailedUpload() {
  if (controller.state == OtaUpdateState::FAILED) controller.active = false;
}
void otaGetStatus(OtaStatusSnapshot& out) { out = controller; }
const char* otaStateName(OtaUpdateState) { return "idle"; }
uint32_t otaCurrentFirmwareVersion() { return 8; }
uint16_t otaCurrentHardwareTarget() { return 2; }

bool workerOtaIsActive() { return worker.active; }
bool workerOtaPackageUploadStart() {
  worker = {};
  worker.active = true;
  return true;
}
bool workerOtaPackageUploadConsume(const uint8_t* data, size_t len) {
  TEST_ASSERT_EQUAL_UINT(sizeof(bytes), len);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(bytes, data, len);
  worker.packageBytesReceived += len;
  return true;
}
bool workerOtaPackageUploadFinish() {
  worker.active = false;
  worker.expectedImageBytes = worker.packageBytesReceived;
  worker.packageVersion = 7;
  return true;
}
void workerOtaPackageUploadAbort(const char*) { worker.active = false; }
void workerOtaGetStatus(WorkerOtaStatusSnapshot& out) { out = worker; }
const char* workerOtaStateName(WorkerOtaJobState) { return "idle"; }
bool workerOtaStartForWorker(const uint8_t[6]) { return false; }

void setup() {
  registerOtaRoutes(server);
  UNITY_BEGIN();
  RUN_TEST(missingFilesAndBusyRequestsDoNotStartAnUpdate);
  RUN_TEST(disconnectReleasesTheUploadBeforeTheNextRequest);
  RUN_TEST(successfulControllerUpdateStaysArmedIfClientDisconnectsAfterFileEnd);
  RUN_TEST(statusPollsPreserveTypesAndEscapeMessages);
  RUN_TEST(oversizedDeploymentBodyReturnsJsonBeforeStoppingThePump);
  UNITY_END();
}
