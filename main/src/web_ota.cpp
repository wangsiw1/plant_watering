#include "web_routes.h"

#include "OtaManager.h"
#include "Pump.h"
#include "Settings.h"
#include "Utility.h"
#include "WorkerOtaManager.h"
#include "web_http.h"
#include <WebServer.h>
#include <cctype>
#include <cstdio>

namespace {
// WebServer processes one request at a time. The chunk and completion callbacks
// for each upload endpoint share its request until completion or disconnect.
struct UploadRequest {
  bool sawFile = false;
  bool started = false;
  bool accepted = false;
  bool finished = false;
  char error[sizeof(WorkerOtaStatusSnapshot::message)] = {};
  int errorStatus = 400;

  void setError(const char* reason) {
    snprintf(error, sizeof(error), "%s", reason);
  }
};

UploadRequest controllerUpload;
UploadRequest workerUpload;

void handleOtaStatus(WebServer& server) {
  OtaStatusSnapshot status{};
  Settings settings{};
  otaGetStatus(status);
  getSettingsSnapshot(settings);
  JsonDocument doc;
  doc["state"] = otaStateName(status.state);
  doc["active"] = status.active;
  doc["packageBytesReceived"] = status.packageBytesReceived;
  doc["imageBytesReceived"] = status.imageBytesReceived;
  doc["expectedImageBytes"] = status.expectedImageBytes;
  doc["packageVersion"] = status.firmwareVersion;
  doc["packageHardware"] = status.hardwareTarget;
  doc["currentVersion"] = otaCurrentFirmwareVersion();
  doc["currentHardware"] = otaCurrentHardwareTarget();
  doc["language"] = uiLanguageCode(settings.language);
  doc["freeHeapAtStart"] = status.freeHeapAtStart;
  doc["largestBlockAtStart"] = status.largestBlockAtStart;
  if (status.error[0]) doc["error"] = status.error;
  else doc["error"] = nullptr;

  sendJsonResponse(server, 200, doc);
}

void handleOtaUploadChunk(WebServer& server) {
  HTTPUpload& upload = server.upload();
  switch (upload.status) {
    case UPLOAD_FILE_START: {
      if (getAutoEnabled()) {
        controllerUpload.sawFile = true;
        controllerUpload.setError("AUTO_MODE");
        controllerUpload.errorStatus = 409;
        return;
      }
      if (controllerUpload.sawFile) {
        controllerUpload.setError("multiple_files_not_allowed");
        if (controllerUpload.started) otaUploadAbort(controllerUpload.error);
        controllerUpload.accepted = false;
        return;
      }
      controllerUpload.sawFile = true;
      RuntimeSnapshot runtime{};
      getRuntimeSnapshot(runtime);
      if (runtime.state == WATERING || runtime.state == SYNCING ||
          otaIsActive() || workerOtaIsActive()) {
        controllerUpload.setError("system_busy");
        return;
      }
      stopPump();
      controllerUpload.started = true;
      if (!otaUploadStart()) {
        OtaStatusSnapshot status{};
        otaGetStatus(status);
        controllerUpload.setError(status.error[0] ? status.error : "ota_start_failed");
        return;
      }
      controllerUpload.accepted = true;
      setRuntimeState(UPDATING);
      break;
    }

    case UPLOAD_FILE_WRITE:
      if (controllerUpload.accepted &&
          !otaUploadConsume(upload.buf, upload.currentSize)) {
        OtaStatusSnapshot status{};
        otaGetStatus(status);
        controllerUpload.setError(status.error);
        controllerUpload.accepted = false;
      }
      break;

    case UPLOAD_FILE_END:
      controllerUpload.finished = true;
      if (controllerUpload.accepted && !otaUploadFinish()) {
        OtaStatusSnapshot status{};
        otaGetStatus(status);
        controllerUpload.setError(status.error);
        controllerUpload.accepted = false;
      }
      break;

    case UPLOAD_FILE_ABORTED:
      if (!controllerUpload.error[0]) controllerUpload.setError("upload_aborted");
      if (controllerUpload.started) {
        otaUploadAbort(controllerUpload.error);
        otaReleaseFailedUpload();
        if (!otaUploadSucceeded()) setRuntimeState(getAutoEnabled() ? SLEEPING : READY);
      }
      // WebServer drops the connection without calling the completion handler.
      controllerUpload = {};
      break;

    default:
      break;
  }
}

void handleOtaRequestComplete(WebServer& server) {
  bool succeeded = controllerUpload.sawFile && controllerUpload.finished && otaUploadSucceeded();
  if (!controllerUpload.sawFile && !controllerUpload.error[0]) {
    controllerUpload.setError("missing_firmware_file");
  } else if (!succeeded && !controllerUpload.error[0]) {
    OtaStatusSnapshot status{};
    otaGetStatus(status);
    controllerUpload.setError(status.error[0] ? status.error : "update_failed");
  }

  JsonDocument doc;
  doc["ok"] = succeeded;
  if (succeeded) {
    OtaStatusSnapshot status{};
    otaGetStatus(status);
    doc["version"] = status.firmwareVersion;
    doc["imageSize"] = status.expectedImageBytes;
    doc["rebooting"] = true;
  } else {
    doc["error"] = controllerUpload.error;
  }
  String response;
  serializeJson(doc, response);
  server.send(succeeded ? 200 : controllerUpload.errorStatus,
              "application/json", response);

  if (!succeeded && controllerUpload.started) {
    otaReleaseFailedUpload();
    setRuntimeState(getAutoEnabled() ? SLEEPING : READY);
  }
  controllerUpload = {};
}

void handleWorkerOtaStatus(WebServer& server) {
  WorkerOtaStatusSnapshot status{};
  workerOtaGetStatus(status);
  JsonDocument doc;
  doc["state"] = workerOtaStateName(status.state);
  doc["active"] = status.active;
  if (status.targetMac[0] || status.targetMac[1] || status.targetMac[2] ||
      status.targetMac[3] || status.targetMac[4] || status.targetMac[5]) {
    char mac[13];
    macToHexLower(status.targetMac, mac);
    for (char* p = mac; *p; ++p) *p = toupper(*p);
    doc["targetMac"] = mac;
  } else {
    doc["targetMac"] = nullptr;
  }
  doc["packageBytesReceived"] = status.packageBytesReceived;
  doc["imageBytesSent"] = status.imageBytesSent;
  doc["expectedImageBytes"] = status.expectedImageBytes;
  doc["packageVersion"] = status.packageVersion;
  doc["packageHardware"] = status.packageHardware;
  doc["message"] = status.message;
  sendJsonResponse(server, 200, doc);
}

void handleWorkerOtaUploadChunk(WebServer& server) {
  HTTPUpload& upload = server.upload();
  switch (upload.status) {
    case UPLOAD_FILE_START: {
      if (getAutoEnabled()) {
        workerUpload.sawFile = true;
        workerUpload.setError("AUTO_MODE");
        workerUpload.errorStatus = 409;
        return;
      }
      if (workerUpload.sawFile) {
        workerUpload.setError("multiple_files_not_allowed");
        if (workerUpload.started) {
          workerOtaPackageUploadAbort(workerUpload.error);
        }
        workerUpload.accepted = false;
        return;
      }
      workerUpload.sawFile = true;
      RuntimeSnapshot runtime{};
      getRuntimeSnapshot(runtime);
      if (runtime.state == WATERING || runtime.state == SYNCING ||
          otaIsActive() || workerOtaIsActive()) {
        workerUpload.setError("system_busy");
        return;
      }
      stopPump();
      workerUpload.started = true;
      if (!workerOtaPackageUploadStart()) {
        WorkerOtaStatusSnapshot status{};
        workerOtaGetStatus(status);
        workerUpload.setError(status.message[0] ? status.message : "worker_ota_start_failed");
        return;
      }
      workerUpload.accepted = true;
      break;
    }

    case UPLOAD_FILE_WRITE:
      if (workerUpload.accepted &&
          !workerOtaPackageUploadConsume(upload.buf, upload.currentSize)) {
        WorkerOtaStatusSnapshot status{};
        workerOtaGetStatus(status);
        workerUpload.setError(status.message);
        workerOtaPackageUploadAbort(workerUpload.error);
        workerUpload.accepted = false;
      }
      break;

    case UPLOAD_FILE_END:
      workerUpload.finished = true;
      if (workerUpload.accepted && !workerOtaPackageUploadFinish()) {
        WorkerOtaStatusSnapshot status{};
        workerOtaGetStatus(status);
        workerUpload.setError(status.message);
        workerUpload.accepted = false;
      }
      break;

    case UPLOAD_FILE_ABORTED:
      if (!workerUpload.error[0]) {
        workerUpload.setError("upload_aborted");
      }
      if (workerUpload.started) {
        workerOtaPackageUploadAbort(workerUpload.error);
      }
      workerUpload = {};
      break;

    default:
      break;
  }
}

void handleWorkerOtaRequestComplete(WebServer& server) {
  bool succeeded = workerUpload.sawFile && workerUpload.finished &&
                   !workerUpload.error[0];
  if (!workerUpload.sawFile && !workerUpload.error[0]) {
    workerUpload.setError("missing_firmware_file");
  } else if (!succeeded && !workerUpload.error[0]) {
    WorkerOtaStatusSnapshot status{};
    workerOtaGetStatus(status);
    workerUpload.setError(status.message[0] ? status.message : "worker_update_failed");
  }

  JsonDocument doc;
  doc["ok"] = succeeded;
  if (succeeded) {
    WorkerOtaStatusSnapshot status{};
    workerOtaGetStatus(status);
    doc["version"] = status.packageVersion;
    doc["imageSize"] = status.expectedImageBytes;
  } else {
    doc["error"] = workerUpload.error;
  }
  String response;
  serializeJson(doc, response);
  server.send(succeeded ? 200 : workerUpload.errorStatus,
              "application/json", response);

  if (!succeeded && workerUpload.started) {
    workerOtaPackageUploadAbort(workerUpload.error);
  }
  workerUpload = {};
}

void handleWorkerOtaStart(WebServer& server) {
  if (server.method() != HTTP_POST) { server.send(405); return; }
  if (getAutoEnabled()) {
    server.send(409, "application/json", "{\"error\":\"AUTO_MODE\"}");
    return;
  }
  if (otaIsActive() || workerOtaIsActive()) {
    server.send(409, "application/json", "{\"error\":\"OTA_ACTIVE\"}");
    return;
  }
  RuntimeSnapshot runtime{};
  getRuntimeSnapshot(runtime);
  if (runtime.state == WATERING || runtime.state == SYNCING) {
    server.send(409, "application/json", "{\"error\":\"system_busy\"}");
    return;
  }
  String body = server.arg("plain");
  JsonDocument doc;
  if (body.isEmpty() || deserializeJson(doc, body) || !doc.is<JsonObject>() ||
      !doc["mac"].is<const char*>()) {
    server.send(400, "application/json", "{\"error\":\"BAD_JSON\"}");
    return;
  }
  uint8_t mac[6];
  if (!macFromHexString(doc["mac"].as<const char*>(), mac)) {
    server.send(400, "application/json", "{\"error\":\"BAD_MAC\"}");
    return;
  }
  stopPump();
  bool started = workerOtaStartForWorker(mac);
  WorkerOtaStatusSnapshot status{};
  workerOtaGetStatus(status);
  JsonDocument out;
  out["ok"] = started;
  out["state"] = workerOtaStateName(status.state);
  out["message"] = status.message;
  if (!started) out["error"] = status.message[0] ? status.message : "start_failed";
  sendJsonResponse(server, started ? 202 : 400, out);
}

}  // namespace

void registerOtaRoutes(WebServer& server) {
  server.on("/ota/status", HTTP_GET, [&server] { handleOtaStatus(server); });
  server.on("/ota/main", HTTP_POST,
            [&server] { handleOtaRequestComplete(server); },
            [&server] { handleOtaUploadChunk(server); });
  server.on("/ota/worker/status", HTTP_GET, [&server] { handleWorkerOtaStatus(server); });
  server.on("/ota/worker", HTTP_POST,
            [&server] { handleWorkerOtaRequestComplete(server); },
            [&server] { handleWorkerOtaUploadChunk(server); });
  server.on("/ota/worker/start", HTTP_POST, [&server] { handleWorkerOtaStart(server); });
}
