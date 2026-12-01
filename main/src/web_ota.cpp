#include "WebRoutes.h"

#include "OtaManager.h"
#include "Pump.h"
#include "Settings.h"
#include "Utility.h"
#include "WorkerOtaManager.h"
#include "WebHttp.h"
#include "WebJsonResponse.h"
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

void handleOtaStatus(ControllerWebServer& server) {
  OtaStatusSnapshot status{};
  Settings settings{};
  otaGetStatus(status);
  getSettingsSnapshot(settings);
  WebJsonResponse json(server, 200);
  json.beginObject();
  json.field("state", otaStateName(status.state));
  json.field("active", status.active);
  json.field("packageBytesReceived", status.packageBytesReceived);
  json.field("imageBytesReceived", status.imageBytesReceived);
  json.field("expectedImageBytes", status.expectedImageBytes);
  json.field("packageVersion", status.firmwareVersion);
  json.field("packageHardware", status.hardwareTarget);
  json.field("currentVersion", otaCurrentFirmwareVersion());
  json.field("currentHardware", otaCurrentHardwareTarget());
  json.field("language", uiLanguageCode(settings.language));
  json.field("freeHeapAtStart", status.freeHeapAtStart);
  json.field("largestBlockAtStart", status.largestBlockAtStart);
  json.field("error", status.error[0] ? status.error : nullptr);

  json.endObject();
  json.finish();
}

void handleOtaUploadChunk(ControllerWebServer& server) {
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

void handleOtaRequestComplete(ControllerWebServer& server) {
  bool succeeded = controllerUpload.sawFile && controllerUpload.finished && otaUploadSucceeded();
  if (!controllerUpload.sawFile && !controllerUpload.error[0]) {
    controllerUpload.setError("missing_firmware_file");
  } else if (!succeeded && !controllerUpload.error[0]) {
    OtaStatusSnapshot status{};
    otaGetStatus(status);
    controllerUpload.setError(status.error[0] ? status.error : "update_failed");
  }

  WebJsonResponse json(server, succeeded ? 200 : controllerUpload.errorStatus);
  json.beginObject();
  json.field("ok", succeeded);
  if (succeeded) {
    OtaStatusSnapshot status{};
    otaGetStatus(status);
    json.field("version", status.firmwareVersion);
    json.field("imageSize", status.expectedImageBytes);
    json.field("rebooting", true);
  } else {
    json.field("error", controllerUpload.error);
  }
  json.endObject();
  json.finish();

  if (!succeeded && controllerUpload.started) {
    otaReleaseFailedUpload();
    setRuntimeState(getAutoEnabled() ? SLEEPING : READY);
  }
  controllerUpload = {};
}

void handleWorkerOtaStatus(ControllerWebServer& server) {
  WorkerOtaStatusSnapshot status{};
  workerOtaGetStatus(status);
  WebJsonResponse json(server, 200);
  json.beginObject();
  json.field("state", workerOtaStateName(status.state));
  json.field("active", status.active);
  if (status.targetMac[0] || status.targetMac[1] || status.targetMac[2] ||
      status.targetMac[3] || status.targetMac[4] || status.targetMac[5]) {
    char mac[13];
    formatWebMac(status.targetMac, mac);
    json.field("targetMac", mac);
  } else {
    json.field("targetMac", nullptr);
  }
  json.field("packageBytesReceived", status.packageBytesReceived);
  json.field("imageBytesSent", status.imageBytesSent);
  json.field("expectedImageBytes", status.expectedImageBytes);
  json.field("packageVersion", status.packageVersion);
  json.field("packageHardware", status.packageHardware);
  json.field("message", status.message);
  json.endObject();
  json.finish();
}

void handleWorkerOtaUploadChunk(ControllerWebServer& server) {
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

void handleWorkerOtaRequestComplete(ControllerWebServer& server) {
  bool succeeded = workerUpload.sawFile && workerUpload.finished &&
                   !workerUpload.error[0];
  if (!workerUpload.sawFile && !workerUpload.error[0]) {
    workerUpload.setError("missing_firmware_file");
  } else if (!succeeded && !workerUpload.error[0]) {
    WorkerOtaStatusSnapshot status{};
    workerOtaGetStatus(status);
    workerUpload.setError(status.message[0] ? status.message : "worker_update_failed");
  }

  WebJsonResponse json(server, succeeded ? 200 : workerUpload.errorStatus);
  json.beginObject();
  json.field("ok", succeeded);
  if (succeeded) {
    WorkerOtaStatusSnapshot status{};
    workerOtaGetStatus(status);
    json.field("version", status.packageVersion);
    json.field("imageSize", status.expectedImageBytes);
  } else {
    json.field("error", workerUpload.error);
  }
  json.endObject();
  json.finish();

  if (!succeeded && workerUpload.started) {
    workerOtaPackageUploadAbort(workerUpload.error);
  }
  workerUpload = {};
}

void handleWorkerOtaStart(ControllerWebServer& server) {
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
  JsonDocument doc;
  if (!readJsonObject(server, doc, {"mac"}, JsonRequestError::Json)) return;
  if (!doc["mac"].is<const char*>()) {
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
  WebJsonResponse json(server, started ? 202 : 400);
  json.beginObject();
  json.field("ok", started);
  json.field("state", workerOtaStateName(status.state));
  json.field("message", status.message);
  if (!started) json.field("error", status.message[0] ? status.message : "start_failed");
  json.endObject();
  json.finish();
}

}  // namespace

void registerOtaRoutes(ControllerWebServer& server) {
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
