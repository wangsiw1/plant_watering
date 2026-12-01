#include "WebRoutes.h"

#include "AutoWateringPolicy.h"
#include "ClockManager.h"
#include "OtaManager.h"
#include "Pump.h"
#include "Utility.h"
#include "WateringManager.h"
#include "WorkerOtaManager.h"
#include "WorkerRegistry.h"
#include "WebHttp.h"
#include "WebJsonResponse.h"
#include <esp_timer.h>

namespace {
void writeFirmwareVersion(WebJsonResponse& json, uint32_t version) {
  if (version) json.field("firmwareVersion", version);
  else json.field("firmwareVersion", nullptr);
}

void writePots(WebJsonResponse& json, const WorkerConfig& config,
               const WorkerStatus& status, uint64_t nowUtc) {
  json.beginArray("pots");
  for (int p = 0; p < config.potCount && p < MAX_POTS_PER_DEVICE && json.good(); ++p) {
    json.beginObject();
    json.field("index", p);
    json.field("name", config.potName[p]);
    json.field("threshold", config.thresholds[p]);
    json.field("duration", config.durations[p]);
    json.field("waterInterval", config.waterIntervals[p]);
    if (p < status.potCount) {
      json.field("soil", getCorrectedSoilMoisture(status.batteryMv, status.soils[p]));
      json.field("soilRaw", status.soils[p]);
    } else {
      json.field("soil", nullptr);
      json.field("soilRaw", nullptr);
    }
    uint32_t last = config.lastAutoWateringUtcSec[p];
    if (last && nowUtc >= last) json.field("lastAutoWateringAgo", nowUtc - last);
    else json.field("lastAutoWateringAgo", nullptr);
    json.endObject();
  }
  json.endArray();
}

void handleNodes(ControllerWebServer& server) {
  WorkerVersion workers[MAX_WORKER_COUNT];
  int count = getWorkerVersions(workers);
  int64_t nowUs = esp_timer_get_time();
  uint64_t nowUtc = clockGetCurrentEpochSec();
  WebJsonResponse json(server, 200);
  json.beginArray();
  for (int i = 0; i < count && json.good(); ++i) {
    WorkerConfig config;
    WorkerNode node;
    if (!getWorkerSnapshot(workers[i].mac, config, node)) continue;
    char mac[13];
    formatWebMac(config.mac, mac);
    json.beginObject();
    json.field("mac", mac);
    json.field("workerName", config.workerName);
    json.field("potCount", config.potCount);
    writePots(json, config, node.status, nowUtc);
    json.field("battery", calculateBatteryPercent(node.status.batteryMv));
    json.field("batteryMv", node.status.batteryMv);
    if (node.statusGeneration && node.status.rssi != 0x7FFF) json.field("rssi", node.status.rssi);
    else json.field("rssi", nullptr);
    if (node.lastSyncUs && nowUs >= node.lastSyncUs)
      json.field("lastSyncAgo", (nowUs - node.lastSyncUs) / 1000000LL);
    else json.field("lastSyncAgo", nullptr);
    json.field("nodePotCount", node.status.potCount);
    writeFirmwareVersion(json, node.status.firmwareVersion);
    json.endObject();
  }
  json.endArray();
  json.finish();
}

void handleWorkerVersions(ControllerWebServer& server) {
  WorkerVersion workers[MAX_WORKER_COUNT];
  int count = getWorkerVersions(workers);
  WebJsonResponse json(server, 200);
  json.beginArray();
  for (int i = 0; i < count && json.good(); ++i) {
    char mac[13];
    formatWebMac(workers[i].mac, mac);
    json.beginObject();
    json.field("mac", mac);
    writeFirmwareVersion(json, workers[i].firmwareVersion);
    json.endObject();
  }
  json.endArray();
  json.finish();
}

bool readPotSettings(JsonObjectConst fields, uint16_t& threshold, uint16_t& duration) {
  JsonVariantConst thresholdField = fields["threshold"];
  JsonVariantConst durationField = fields["duration"];
  if ((!thresholdField.isNull() && !thresholdField.is<uint32_t>()) ||
      (!durationField.isNull() && !durationField.is<uint32_t>())) return false;
  uint32_t thresholdValue = thresholdField | 2000u;
  uint32_t durationValue = durationField | 5u;
  if (thresholdValue > 4095 || durationValue == 0 || durationValue > 60) return false;
  threshold = static_cast<uint16_t>(thresholdValue);
  duration = static_cast<uint16_t>(durationValue);
  return true;
}

bool readOptionalName(JsonVariantConst field, const char*& name) {
  if (field.isNull()) return true;
  if (!field.is<const char*>() || !isValidWebName(field.as<const char*>())) return false;
  name = field.as<const char*>();
  return true;
}

bool readPotIndex(JsonVariantConst field, int& index) {
  if (field.isNull()) {
    index = -1;
    return true;
  }
  if (!field.is<int>()) return false;
  index = field.as<int>();
  return index >= 0 && index < MAX_POTS_PER_DEVICE;
}

void handleWorkerAdd(ControllerWebServer& server) {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  JsonDocument doc;
  if (!readJsonObject(server, doc, {"mac", "threshold", "duration", "name", "workerName"})) return;
  const char* mac = doc["mac"].as<const char*>();
  if (!mac) { server.send(400, "text/plain", "BAD_MAC"); return; }
  uint16_t threshold, duration;
  if (!readPotSettings(doc.as<JsonObjectConst>(), threshold, duration)) {
    server.send(400, "text/plain", "BAD_VALUES");
    return;
  }
  const char* name = nullptr;
  if (!readOptionalName(doc["workerName"].isNull() ? doc["name"] : doc["workerName"], name)) {
    server.send(400, "text/plain", "BAD_NAME");
    return;
  }
  bool ok = addWorkerByHex(mac, threshold, duration, name && *name ? name : nullptr);
  server.send(ok ? 200 : 400, "text/plain", ok ? "OK" : "ERR");
}

void handleWorkerRemove(ControllerWebServer& server) {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  JsonDocument doc;
  if (!readJsonObject(server, doc, {"mac"})) return;
  if (!doc["mac"].is<const char*>()) {
    server.send(400, "text/plain", "BAD_JSON");
    return;
  }
  bool ok = removeWorkerByHex(doc["mac"].as<const char*>());
  server.send(ok ? 200 : 400, "text/plain", ok ? "OK" : "ERR");
}

void handleWorkerUpdate(ControllerWebServer& server) {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  JsonDocument doc;
  if (!readJsonObject(server, doc, {"mac", "threshold", "duration", "name", "workerName",
                                    "potIndex", "waterInterval"}, JsonRequestError::TextWithEmpty)) return;
  const char* mac = doc["mac"].as<const char*>();
  if (!mac) { server.send(400, "text/plain", "BAD_MAC"); return; }
  uint16_t threshold, duration;
  if (!readPotSettings(doc.as<JsonObjectConst>(), threshold, duration)) {
    server.send(400, "text/plain", "BAD_VALUES");
    return;
  }
  const char* name = nullptr;
  if (!readOptionalName(doc["name"], name) || !readOptionalName(doc["workerName"], name)) {
    server.send(400, "text/plain", "BAD_NAME");
    return;
  }
  int potIndex;
  if (!readPotIndex(doc["potIndex"], potIndex)) {
    server.send(400, "text/plain", "BAD_POT_INDEX");
    return;
  }
  uint32_t waterInterval = DEFAULT_WATER_INTERVAL;
  if (potIndex >= 0) {
    if (!doc["waterInterval"].is<uint32_t>() ||
        !validWaterInterval(doc["waterInterval"].as<uint32_t>())) {
      server.send(400, "text/plain", "BAD_WATER_INTERVAL");
      return;
    }
    waterInterval = doc["waterInterval"].as<uint32_t>();
  }
  bool ok = updateWorkerByHex(mac, threshold, duration, waterInterval, name, potIndex);
  server.send(ok ? 200 : 400, "text/plain", ok ? "OK" : "ERR");
}

void handleWorkerWater(ControllerWebServer& server) {
  if (otaIsActive() || workerOtaIsActive()) {
    server.send(409, "text/plain", "OTA_ACTIVE");
    return;
  }
  if (server.method() != HTTP_POST) { server.send(405); return; }
  if (getAutoEnabled()) { server.send(409, "text/plain", "AUTO_MODE"); return; }
  int dur = -1;
  JsonDocument doc;
  if (!readJsonObject(server, doc, {"mac", "duration", "potIndex"})) return;
  if (!doc["mac"].is<const char*>()) { server.send(400, "text/plain", "BAD_MAC"); return; }
  const char* mac = doc["mac"].as<const char*>();
  if (!doc["duration"].isNull()) {
    if (!doc["duration"].is<int>()) { server.send(400, "text/plain", "BAD_DURATION"); return; }
    dur = doc["duration"].as<int>();
    if (dur <= 0 || dur > 60) { server.send(400, "text/plain", "BAD_DURATION"); return; }
  }
  int potIndex;
  if (!readPotIndex(doc["potIndex"], potIndex)) {
    server.send(400, "text/plain", "BAD_POT_INDEX");
    return;
  }
  uint8_t macb[6];
  if (!macFromHexString(mac, macb)) { server.send(400, "text/plain", "BAD_MAC"); return; }
  WorkerConfig worker{};
  if (!findWorkerConfigByMac(macb, worker)) {
    server.send(400, "text/plain", "NO_WORKER");
    return;
  }
  uint16_t potMask = 0;
  uint16_t durations[MAX_POTS_PER_DEVICE] = {};
  int durCount = 0;
  if (potIndex >= 0) {
    if (potIndex >= worker.potCount) {
      server.send(400, "text/plain", "BAD_POT_INDEX");
      return;
    }
    if (dur <= 0) dur = worker.durations[potIndex];
    potMask = (uint16_t)(1u << potIndex);
    durations[durCount++] = (uint16_t)dur;
  } else {
    int potCount = min(static_cast<int>(worker.potCount), MAX_POTS_PER_DEVICE);
    for (int p = 0; p < potCount; ++p) {
      potMask |= (uint16_t)(1u << p);
      durations[durCount++] =
          dur > 0 ? static_cast<uint16_t>(dur) : worker.durations[p];
    }
  }
  if (!wateringWorkerSupportsCompletion(macb)) {
    server.send(409, "text/plain", "WORKER_REQUIRES_V6_STATUS");
    return;
  }
  bool queued = wateringQueueManual(macb, potMask, durations, durCount);
  server.send(queued ? 202 : 503, "text/plain",
              queued ? "QUEUED" : "BUSY");
}

}  // namespace

void registerWorkerRoutes(ControllerWebServer& server) {
  server.on("/nodes", HTTP_GET, [&server] { handleNodes(server); });
  server.on("/nodes/versions", HTTP_GET, [&server] { handleWorkerVersions(server); });
  server.on("/worker/add", HTTP_POST, [&server] { handleWorkerAdd(server); });
  server.on("/worker/remove", HTTP_POST, [&server] { handleWorkerRemove(server); });
  server.on("/worker/update", HTTP_POST, [&server] { handleWorkerUpdate(server); });
  server.on("/worker/water", HTTP_POST, [&server] { handleWorkerWater(server); });
}
