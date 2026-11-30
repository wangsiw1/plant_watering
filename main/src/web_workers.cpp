#include "web_routes.h"

#include "AutoWateringPolicy.h"
#include "ClockManager.h"
#include "OtaManager.h"
#include "Pump.h"
#include "Utility.h"
#include "WateringManager.h"
#include "WorkerOtaManager.h"
#include "WorkerRegistry.h"
#include "web_http.h"
#include <WebServer.h>
#include <StreamUtils.h>
#include <esp_timer.h>

namespace {
constexpr size_t JSON_STREAM_BUFFER_SIZE = 512;

void sendNodesResponse(WebServer& server, JsonDocument& doc) {
  server.setContentLength(measureJson(doc));
  server.send(200, "application/json", "");
  WiFiClient client = server.client();
  WriteBufferingStream bufferedClient(client, JSON_STREAM_BUFFER_SIZE);
  serializeJson(doc, bufferedClient);
  bufferedClient.flush();
}

void handleNodes(WebServer& server) {
  // Return configured worker devices with latest discovered readings when available
  JsonDocument doc;
  JsonArray arr = doc.to<JsonArray>();
  int64_t nowUs = esp_timer_get_time();
  uint64_t nowUtc = clockGetCurrentEpochSec();
  int workerCount = getWorkerConfigCount();
  for (int i = 0; i < workerCount; ++i) {
    WorkerConfig wc{};
    if (!getWorkerConfigAt(i, wc)) continue;
    char macs[32];
    sprintf(macs, "%02X%02X%02X%02X%02X%02X", wc.mac[0],wc.mac[1],wc.mac[2],wc.mac[3],wc.mac[4],wc.mac[5]);
    JsonObject o = arr.add<JsonObject>();
    o["mac"] = macs;
    o["workerName"] = wc.workerName;
    o["potCount"] = wc.potCount;
    JsonArray pots = o["pots"].to<JsonArray>();
    WorkerNode node{};
    bool hasNode = getWorkerNode(wc.mac, node);
    if (hasNode) {
      o["battery"] = calculateBatteryPercent(node.status.batteryMv);
      o["batteryMv"] = node.status.batteryMv;
      if (node.statusGeneration != 0 && node.status.rssi != 0x7FFF) {
        o["rssi"] = node.status.rssi;
      } else {
        o["rssi"] = nullptr;
      }
      if (node.lastSyncUs != 0 && nowUs >= node.lastSyncUs) {
        o["lastSyncAgo"] =
            static_cast<uint64_t>((nowUs - node.lastSyncUs) / 1000000LL);
      } else {
        o["lastSyncAgo"] = nullptr;
      }
      o["nodePotCount"] = node.status.potCount;
      if (node.status.firmwareVersion != 0) {
        o["firmwareVersion"] = node.status.firmwareVersion;
      } else {
        o["firmwareVersion"] = nullptr;
      }
    } else {
      o["battery"] = nullptr;
      o["batteryMv"] = nullptr;
      o["rssi"] = nullptr;
      o["lastSyncAgo"] = nullptr;
      o["nodePotCount"] = nullptr;
      o["firmwareVersion"] = nullptr;
    }
    int potCount = wc.potCount;
    if (potCount > MAX_POTS_PER_DEVICE) potCount = MAX_POTS_PER_DEVICE;
    for (int p = 0; p < potCount; ++p) {
      JsonObject po = pots.add<JsonObject>();
      po["index"] = p;
      po["name"] = wc.potName[p];
      po["threshold"] = wc.thresholds[p];
      po["duration"] = wc.durations[p];
      po["waterInterval"] = wc.waterIntervals[p];
      if (hasNode && p < node.status.potCount) {
        po["soil"] =
            (int)getCorrectedSoilMoisture(node.status.batteryMv, node.status.soils[p]);
        po["soilRaw"] = (int)node.status.soils[p];
      } else {
        po["soil"] = nullptr;
        po["soilRaw"] = nullptr;
      }
      uint32_t lastAutoWateringUtc = wc.lastAutoWateringUtcSec[p];
      if (lastAutoWateringUtc != 0 && nowUtc >= lastAutoWateringUtc) {
        po["lastAutoWateringAgo"] = nowUtc - lastAutoWateringUtc;
      } else {
        po["lastAutoWateringAgo"] = nullptr;
      }
    }
  }
  sendNodesResponse(server, doc);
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

void handleWorkerAdd(WebServer& server) {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  JsonDocument doc;
  if (deserializeJson(doc, server.arg("plain")) || !doc.is<JsonObject>()) {
    server.send(400, "text/plain", "BAD_JSON");
    return;
  }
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

void handleWorkerRemove(WebServer& server) {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  JsonDocument doc;
  if (deserializeJson(doc, server.arg("plain")) || !doc["mac"].is<const char*>()) {
    server.send(400, "text/plain", "BAD_JSON");
    return;
  }
  bool ok = removeWorkerByHex(doc["mac"].as<const char*>());
  server.send(ok ? 200 : 400, "text/plain", ok ? "OK" : "ERR");
}

void handleWorkerUpdate(WebServer& server) {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  String body = server.arg("plain");
  if (body.isEmpty()) { server.send(400, "text/plain", "EMPTY"); return; }
  JsonDocument doc;
  if (deserializeJson(doc, body) || !doc.is<JsonObject>()) {
    server.send(400, "text/plain", "BAD_JSON");
    return;
  }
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

void handleWorkerWater(WebServer& server) {
  if (otaIsActive() || workerOtaIsActive()) {
    server.send(409, "text/plain", "OTA_ACTIVE");
    return;
  }
  if (server.method() != HTTP_POST) { server.send(405); return; }
  if (getAutoEnabled()) { server.send(409, "text/plain", "AUTO_MODE"); return; }
  String body = server.arg("plain");
  int dur = -1;
  JsonDocument doc;
  if (body.isEmpty() || deserializeJson(doc, body) || !doc.is<JsonObject>()) {
    server.send(400, "text/plain", "BAD_JSON");
    return;
  }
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

void registerWorkerRoutes(WebServer& server) {
  server.on("/nodes", HTTP_GET, [&server] { handleNodes(server); });
  server.on("/worker/add", HTTP_POST, [&server] { handleWorkerAdd(server); });
  server.on("/worker/remove", HTTP_POST, [&server] { handleWorkerRemove(server); });
  server.on("/worker/update", HTTP_POST, [&server] { handleWorkerUpdate(server); });
  server.on("/worker/water", HTTP_POST, [&server] { handleWorkerWater(server); });
}
