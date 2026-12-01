#include "WebUI.h"
#include "WebHttp.h"
#include "WebRoutes.h"
#include "ControllerReset.h"
#include "Settings.h"
#include "WifiCredentials.h"
#include "WorkerRegistry.h"
#include "ClockManager.h"
#include "Utility.h"
#include "Sensor.h"
#include "Pump.h"
#include "WebJsonResponse.h"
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

static ControllerWebServer server(80);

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
  bool tankSafe = isTankSafe();
  int workerCount = getWorkerConfigCount();
  int64_t nowUs = esp_timer_get_time();
  uint64_t curEpoch = clockGetCurrentEpochSec();
  WebJsonResponse json(server, 200);
  json.beginObject();
  json.field("name", settings.name);
  json.field("auto", runtime.autoEnabled);
  json.field("tank", tank);
  json.field("tankSafe", tankSafe);
  json.field("now", now);
  json.field("timeOfDaySec", tod);
  json.field("dataSyncInterval", settings.dataSyncInterval);
  json.field("pumpDelay", settings.pumpDelaySeconds);
  json.field("manualPumpTimeout", settings.manualPumpTimeoutSeconds);
  json.field("manualPumpActive", runtime.pump == PumpMode::Manual);
  json.field("tzOffsetMinutes", settings.tzOffsetMinutes);
  json.field("activeStart", settings.activeStart);
  json.field("activeEnd", settings.activeEnd);
  json.field("language", uiLanguageCode(settings.language));
  json.field("workerCount", workerCount);
  json.field("maxWorkerCount", MAX_WORKER_COUNT);
  json.field("state", stateToString(runtime.state));
  json.field("clockValid", clock.valid);
  json.field("clockSource", clockSourceName(clock.source));
  json.field("clockSyncPending", clock.ntpSyncPending);
  json.field("clockSyncError", clock.ntpSyncError[0] ? clock.ntpSyncError : nullptr);
  if (runtime.autoEnabled && runtime.lastDataSyncUs != 0 &&
      nowUs >= runtime.lastDataSyncUs) {
    json.field("lastDataSyncAgo", static_cast<uint64_t>((nowUs - runtime.lastDataSyncUs) / 1000000LL));
  } else {
    json.field("lastDataSyncAgo", nullptr);
  }
  if (runtime.autoEnabled && runtime.nextDataSyncUs != 0 &&
      runtime.nextDataSyncUs >= nowUs) {
    json.field("nextDataSyncIn", static_cast<uint64_t>((runtime.nextDataSyncUs - nowUs) / 1000000LL));
  } else {
    json.field("nextDataSyncIn", nullptr);
  }
  if (curEpoch) json.field("epoch", curEpoch);

  json.endObject();
  json.finish();
}

static void handleDiagnostics() {
  uint32_t freeHeap = ESP.getFreeHeap();
  uint32_t minFreeHeap = ESP.getMinFreeHeap();
  uint32_t largestFreeBlock = ESP.getMaxAllocHeap();
  uint32_t heapSize = ESP.getHeapSize();
  uint32_t freeSketch = ESP.getFreeSketchSpace();
  uint32_t sketchSize = ESP.getSketchSize();
  uint32_t flashChipSize = ESP.getFlashChipSize();
  uint32_t chipRev = ESP.getChipRevision();
  WebJsonResponse json(server, 200);
  json.beginObject();
  json.field("freeHeap", freeHeap);
  json.field("minFreeHeap", minFreeHeap);
  json.field("largestFreeBlock", largestFreeBlock);
  json.field("heapSize", heapSize);
  json.field("freeSketchSpace", freeSketch);
  json.field("sketchSize", sketchSize);
  json.field("flashChipSize", flashChipSize);
  json.field("chipRevision", chipRev);

  auto addStackHighWaterMark = [&json](const char* name, TaskHandle_t task) {
    if (task) json.field(name, uxTaskGetStackHighWaterMark(task));
    else json.field(name, nullptr);
  };
  addStackHighWaterMark("loopStackMinFree", sLoopTask);
  addStackHighWaterMark("webStackMinFree", sWebTask);
  addStackHighWaterMark("sensorStackMinFree", sSensorTask);
  addStackHighWaterMark("wateringStackMinFree", sWateringTask);
  UBaseType_t btSenderStackMinFree = 0;
  if (BtTransport::getSenderStackHighWaterMark(btSenderStackMinFree)) {
    json.field("btSenderStackMinFree", btSenderStackMinFree);
  } else {
    json.field("btSenderStackMinFree", nullptr);
  }
  // NVS stats (may fail if NVS not initialized)
  nvs_stats_t nvs_stats; // from nvs_flash.h
  if (nvs_get_stats(NULL, &nvs_stats) == ESP_OK) {
    json.field("nvs_entries", (uint32_t)nvs_stats.used_entries);
    json.field("nvs_total_entries", (uint32_t)nvs_stats.total_entries);
  } else {
    json.field("nvs_entries", nullptr);
    json.field("nvs_total_entries", nullptr);
  }
  // WiFi RSSI if connected
  if (WiFi.status() == WL_CONNECTED) json.field("rssi", WiFi.RSSI());
  else json.field("rssi", nullptr);

  json.endObject();
  json.finish();
}

static void handleTimeSync() {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  bool connected = WiFi.status() == WL_CONNECTED;
  bool accepted = connected && clockRequestNtpSync();
  WebJsonResponse json(server, accepted ? 202 : 503);
  json.beginObject();
  json.field("ok", accepted);
  if (connected) json.field("pending", accepted);
  if (!accepted) json.field("error", "WIFI_DISCONNECTED");
  json.endObject();
  json.finish();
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
  JsonDocument doc;
  if (!readJsonObject(server, doc, {"name", "language", "auto", "dsint", "pumpDelay",
                                   "manualPumpTimeout", "activeStart", "activeEnd", "newTime",
                                   "tzOffsetMinutes", "tzOffset"}, JsonRequestError::TextWithEmpty)) return;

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
