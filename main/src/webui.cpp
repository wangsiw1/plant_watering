#include "WebUI.h"
#include "web_http.h"
#include "web_routes.h"
#include "ControllerReset.h"
#include "Settings.h"
#include "WifiCredentials.h"
#include "WorkerRegistry.h"
#include "ClockManager.h"
#include "Utility.h"
#include "Sensor.h"
#include "Pump.h"
#include <WebServer.h>
#include <Arduino.h>
#include <ArduinoJson.h>
#include <cstring>
#include "BluetoothMain.h"
// extra system headers for diagnostics
#include <nvs_flash.h>
#include <nvs.h>
#include <esp_system.h>
#include <WiFi.h>
#include "esp_timer.h"
#include "OtaManager.h"
#include "WorkerOtaManager.h"
#include "generated_web_assets.h"

static WebServer server(80);

static TaskHandle_t sLoopTask = nullptr;
static TaskHandle_t sWebTask = nullptr;
static TaskHandle_t sSensorTask = nullptr;
static TaskHandle_t sWateringTask = nullptr;

void webSetDiagnosticsTaskHandles(TaskHandle_t loopTask,
                                  TaskHandle_t webTask,
                                  TaskHandle_t sensorTask,
                                  TaskHandle_t wateringTask) {
  sLoopTask = loopTask;
  sWebTask = webTask;
  sSensorTask = sensorTask;
  sWateringTask = wateringTask;
}

static const char *stateToString(State currentState) {
  switch (currentState) {
    case READY: return "READY";
    case SYNCING: return "SYNCING";
    case WATERING: return "WATERING";
    case SLEEPING: return "SLEEPING";
    case UPDATING: return "UPDATING";
    default: return "UNKNOWN";
  }
}

static bool parseUiLanguage(const char* value, UiLanguage& language) {
  if (!value) return false;
  if (strcmp(value, "en") == 0) {
    language = UiLanguage::ENGLISH;
    return true;
  }
  if (strcmp(value, "zh-CN") == 0) {
    language = UiLanguage::SIMPLIFIED_CHINESE;
    return true;
  }
  return false;
}

static void sendHtmlDocument(const uint8_t* html, size_t length) {
  server.sendHeader("Content-Encoding", "gzip");
  server.sendHeader("Vary", "Accept-Encoding");
  server.sendHeader("Cache-Control", "no-store");
  server.setContentLength(length);
  server.send(200, "text/html; charset=utf-8", "");
  WiFiClient client = server.client();
  while (length > 0) {
    size_t chunk = min(length, static_cast<size_t>(1460));
    size_t written = client.write(html, chunk);
    if (written == 0) break;
    html += written;
    length -= written;
  }
}

static void handleRoot() {
  sendHtmlDocument(ROOT_HTML_GZ, ROOT_HTML_GZ_LEN);
}

static void handleOtaPage() {
  sendHtmlDocument(OTA_HTML_GZ, OTA_HTML_GZ_LEN);
}

static void handleStatus() {
  int tank = getTankLevel();
  unsigned long now = millis()/1000;
  uint32_t tod = clockGetCurrentTimeOfDaySec();
  Settings settings{};
  RuntimeSnapshot runtime{};
  ClockStatusSnapshot clock{};
  getSettingsSnapshot(settings);
  getRuntimeSnapshot(runtime);
  clockGetStatus(clock);
  JsonDocument doc;
  doc["name"] = settings.name;
  doc["auto"] = runtime.autoEnabled;
  doc["tank"] = tank;
  doc["tankSafe"] = isTankSafe();
  doc["now"] = now;
  doc["timeOfDaySec"] = tod;
  doc["dataSyncInterval"] = settings.dataSyncInterval;
  doc["pumpDelay"] = settings.pumpDelaySeconds;
  doc["manualPumpTimeout"] = settings.manualPumpTimeoutSeconds;
  doc["manualPumpActive"] = runtime.pump == PumpMode::Manual;
  doc["tzOffsetMinutes"] = settings.tzOffsetMinutes;
  doc["activeStart"] = settings.activeStart;
  doc["activeEnd"] = settings.activeEnd;
  doc["language"] = uiLanguageCode(settings.language);
  doc["workerCount"] = getWorkerConfigCount();
  doc["maxWorkerCount"] = MAX_WORKER_COUNT;
  doc["state"] = stateToString(runtime.state);
  doc["clockValid"] = clock.valid;
  doc["clockSource"] = clockSourceName(clock.source);
  doc["clockSyncPending"] = clock.ntpSyncPending;
  if (clock.ntpSyncError[0]) doc["clockSyncError"] = clock.ntpSyncError;
  else doc["clockSyncError"] = nullptr;
  int64_t nowUs = esp_timer_get_time();
  if (runtime.autoEnabled && runtime.lastDataSyncUs != 0 &&
      nowUs >= runtime.lastDataSyncUs) {
    doc["lastDataSyncAgo"] =
        static_cast<uint64_t>((nowUs - runtime.lastDataSyncUs) / 1000000LL);
  } else {
    doc["lastDataSyncAgo"] = nullptr;
  }
  if (runtime.autoEnabled && runtime.nextDataSyncUs != 0 &&
      runtime.nextDataSyncUs >= nowUs) {
    doc["nextDataSyncIn"] =
        static_cast<uint64_t>((runtime.nextDataSyncUs - nowUs) / 1000000LL);
  } else {
    doc["nextDataSyncIn"] = nullptr;
  }
  uint64_t curEpoch = clockGetCurrentEpochSec();
  if (curEpoch) doc["epoch"] = curEpoch;

  sendJsonResponse(server, 200, doc);
}

static void handleDiagnostics() {
  JsonDocument doc;
  uint32_t freeHeap = ESP.getFreeHeap();
  uint32_t minFreeHeap = ESP.getMinFreeHeap();
  uint32_t largestFreeBlock = ESP.getMaxAllocHeap();
  uint32_t heapSize = ESP.getHeapSize();
  uint32_t freeSketch = ESP.getFreeSketchSpace();
  uint32_t sketchSize = ESP.getSketchSize();
  uint32_t flashChipSize = ESP.getFlashChipSize();
  uint32_t chipRev = ESP.getChipRevision();
  doc["freeHeap"] = freeHeap;
  doc["minFreeHeap"] = minFreeHeap;
  doc["largestFreeBlock"] = largestFreeBlock;
  doc["heapSize"] = heapSize;
  doc["freeSketchSpace"] = freeSketch;
  doc["sketchSize"] = sketchSize;
  doc["flashChipSize"] = flashChipSize;
  doc["chipRevision"] = chipRev;

  auto addStackHighWaterMark = [&doc](const char* name, TaskHandle_t task) {
    if (task) doc[name] = uxTaskGetStackHighWaterMark(task);
    else doc[name] = nullptr;
  };
  addStackHighWaterMark("loopStackMinFree", sLoopTask);
  addStackHighWaterMark("webStackMinFree", sWebTask);
  addStackHighWaterMark("sensorStackMinFree", sSensorTask);
  addStackHighWaterMark("wateringStackMinFree", sWateringTask);
  UBaseType_t btSenderStackMinFree = 0;
  if (BtTransport::getSenderStackHighWaterMark(btSenderStackMinFree)) {
    doc["btSenderStackMinFree"] = btSenderStackMinFree;
  } else {
    doc["btSenderStackMinFree"] = nullptr;
  }
  // NVS stats (may fail if NVS not initialized)
  nvs_stats_t nvs_stats; // from nvs_flash.h
  if (nvs_get_stats(NULL, &nvs_stats) == ESP_OK) {
    doc["nvs_entries"] = (uint32_t)nvs_stats.used_entries;
    doc["nvs_total_entries"] = (uint32_t)nvs_stats.total_entries;
  } else {
    doc["nvs_entries"] = nullptr;
    doc["nvs_total_entries"] = nullptr;
  }
  // WiFi RSSI if connected
  if (WiFi.status() == WL_CONNECTED) doc["rssi"] = WiFi.RSSI();
  else doc["rssi"] = nullptr;

  sendJsonResponse(server, 200, doc);
}

static void handleTimeSync() {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  JsonDocument doc;
  if (WiFi.status() != WL_CONNECTED) {
    doc["ok"] = false;
    doc["error"] = "WIFI_DISCONNECTED";
    sendJsonResponse(server, 503, doc);
    return;
  }
  bool accepted = clockRequestNtpSync();
  doc["ok"] = accepted;
  doc["pending"] = accepted;
  if (!accepted) doc["error"] = "WIFI_DISCONNECTED";
  sendJsonResponse(server, accepted ? 202 : 503, doc);
}

static void handlePumpToggle() {
  RuntimeSnapshot runtime{};
  getRuntimeSnapshot(runtime);
  if (runtime.pump == PumpMode::Manual) {
    stopPump();
    server.send(200, "text/plain", "OK");
    return;
  }
  if (otaIsActive() || workerOtaIsActive()) {
    server.send(409, "text/plain", "OTA_ACTIVE");
    return;
  }
  if (getAutoEnabled()) {
    server.send(409, "text/plain", "AUTO_MODE");
    return;
  }
  if (!isTankSafe()) {
    server.send(409, "text/plain", "TANK_UNSAFE");
    return;
  }
  Settings settings{};
  getSettingsSnapshot(settings);
  if (!startManualPump(settings.manualPumpTimeoutSeconds)) {
    if (!isTankSafe()) {
      server.send(409, "text/plain", "TANK_UNSAFE");
      return;
    }
    server.send(503, "text/plain", "PUMP_UNAVAILABLE");
    return;
  }
  server.send(200, "text/plain", "OK");
}

static void handleSettings() {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  String body = server.arg("plain");
  if (body.isEmpty()) { server.send(400, "text/plain", "EMPTY"); return; }
  JsonDocument doc;
  if (deserializeJson(doc, body) || !doc.is<JsonObject>()) {
    server.send(400, "text/plain", "BAD_JSON");
    return;
  }

  SettingsEdit edit{};
  bool oldAuto = getAutoEnabled();
  bool newAuto = oldAuto;
  bool hasManualTime = false;
  uint32_t manualTimeSec = 0;
  if (!doc["name"].isNull()) {
    if (!doc["name"].is<const char*>() ||
        !isValidWebName(doc["name"].as<const char*>())) {
      server.send(400, "text/plain", "BAD_NAME");
      return;
    }
    edit.name = doc["name"].as<const char*>();
  }
  if (!doc["language"].isNull()) {
    UiLanguage language;
    if (!doc["language"].is<const char*>() ||
        !parseUiLanguage(doc["language"].as<const char*>(), language)) {
      server.send(400, "text/plain", "BAD_LANGUAGE");
      return;
    }
    edit.language.set(language);
  }
  if (!doc["auto"].isNull()) {
    if (!doc["auto"].is<bool>()) { server.send(400, "text/plain", "BAD_AUTO"); return; }
    newAuto = doc["auto"].as<bool>();
  }
  if (newAuto && (otaIsActive() || workerOtaIsActive())) {
    server.send(409, "text/plain", "OTA_ACTIVE");
    return;
  }
  if (!doc["dsint"].isNull()) {
    if (!doc["dsint"].is<uint32_t>()) { server.send(400, "text/plain", "BAD_SYNC_INTERVAL"); return; }
    edit.dataSyncInterval.set(doc["dsint"].as<uint32_t>());
  }
  if (!doc["pumpDelay"].isNull()) {
    if (!doc["pumpDelay"].is<uint32_t>()) { server.send(400, "text/plain", "BAD_PUMP_DELAY"); return; }
    uint32_t value = doc["pumpDelay"].as<uint32_t>();
    if (value > 30) { server.send(400, "text/plain", "BAD_PUMP_DELAY"); return; }
    edit.pumpDelaySeconds.set(static_cast<uint8_t>(value));
  }
  if (!doc["manualPumpTimeout"].isNull()) {
    if (!doc["manualPumpTimeout"].is<uint32_t>()) { server.send(400, "text/plain", "BAD_MANUAL_PUMP_TIMEOUT"); return; }
    uint32_t value = doc["manualPumpTimeout"].as<uint32_t>();
    if (value < 1 || value > 60) { server.send(400, "text/plain", "BAD_MANUAL_PUMP_TIMEOUT"); return; }
    edit.manualPumpTimeoutSeconds.set(static_cast<uint8_t>(value));
  }
  if (!doc["activeStart"].isNull()) {
    if (!doc["activeStart"].is<uint32_t>()) { server.send(400, "text/plain", "BAD_ACTIVE_START"); return; }
    edit.activeStart.set(doc["activeStart"].as<uint32_t>());
  }
  if (!doc["activeEnd"].isNull()) {
    if (!doc["activeEnd"].is<uint32_t>()) { server.send(400, "text/plain", "BAD_ACTIVE_END"); return; }
    edit.activeEnd.set(doc["activeEnd"].as<uint32_t>());
  }
  if (!doc["newTime"].isNull()) {
    if (!doc["newTime"].is<const char*>()) {
      server.send(400, "text/plain", "BAD_TIME");
      return;
    }
    const char* value = doc["newTime"];
    int hours = 0;
    int minutes = 0;
    char trailing = '\0';
    if (!value || sscanf(value, "%d:%d%c", &hours, &minutes, &trailing) != 2 ||
        hours < 0 || hours > 23 || minutes < 0 || minutes > 59) {
      server.send(400, "text/plain", "BAD_TIME");
      return;
    }
    hasManualTime = true;
    manualTimeSec = hours * 3600u + minutes * 60u;
  }

  if (doc["tzOffsetMinutes"].is<int>()) {
    int value = doc["tzOffsetMinutes"].as<int>();
    if (value < -840 || value > 840) {
      server.send(400, "text/plain", "BAD_TIMEZONE");
      return;
    }
    edit.tzOffsetMinutes.set(value);
  } else if (doc["tzOffset"].is<const char*>()) {
    const char* value = doc["tzOffset"];
    int hours = 0;
    int minutes = 0;
    char trailing = '\0';
    if (!value || (value[0] != '+' && value[0] != '-') ||
        sscanf(value + 1, "%d:%d%c", &hours, &minutes, &trailing) != 2 ||
        hours > 14 || minutes > 59 || (hours == 14 && minutes != 0)) {
      server.send(400, "text/plain", "BAD_TIMEZONE");
      return;
    }
    int sign = value[0] == '-' ? -1 : 1;
    edit.tzOffsetMinutes.set(sign * (hours * 60 + minutes));
  } else if (!doc["tzOffsetMinutes"].isNull() || !doc["tzOffset"].isNull()) {
    server.send(400, "text/plain", "BAD_TIMEZONE");
    return;
  }

  if (!applySettingsEdit(edit)) {
    server.send(400, "text/plain", "BAD_SETTINGS");
    return;
  }
  if (newAuto != oldAuto && !setAutoEnabled(newAuto)) {
    server.send(503, "text/plain", "PUMP_UNAVAILABLE");
    return;
  }

  if (hasManualTime && !clockSetUserTimeOfDaySec(manualTimeSec)) {
      server.send(400, "text/plain", "BAD_TIME");
      return;
  }
  server.send(200, "text/plain", "OK");
}

static void handleClearWifiCred() {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  bool ok = clearWifiCredentials();
  server.send(ok?200:400, "text/plain", ok?"OK":"ERR");
}

static void handleClearAllSettings() {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  bool ok = clearAllSettings();
  if (ok && WiFi.status() == WL_CONNECTED) clockRequestNtpSync();
  server.send(ok?200:400, "text/plain", ok?"OK":"ERR");
}

void webBegin() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/diagnostics", HTTP_GET, handleDiagnostics);
  server.on("/pump/toggle", HTTP_POST, handlePumpToggle);
  server.on("/settings", HTTP_ANY, handleSettings);
  server.on("/time/sync", HTTP_POST, handleTimeSync);
  registerWorkerRoutes(server);
  server.on("/wifi/clear", HTTP_POST, handleClearWifiCred);
  server.on("/settings/clear_all", HTTP_POST, handleClearAllSettings);
  server.on("/ota", HTTP_GET, handleOtaPage);
  registerOtaRoutes(server);
  server.begin();
}

void webHandleClientLoop() {
  server.handleClient();
}
