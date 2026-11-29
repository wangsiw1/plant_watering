#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <WiFiProvisioner.h>

#include "SettingsStorage.h"
#include "WifiCredentials.h"
#include "WifiManager.h"
#include "Pump.h"
#include "Sensor.h"
#include "WebUI.h"
#include "BluetoothMain.h"
#include "Utility.h"
#include "ClockManager.h"
#include "WateringManager.h"
#include "OtaManager.h"
#include "WorkerOtaManager.h"
#include "AutoRecovery.h"
#include "StatusLed.h"

namespace {
String gMdnsName;
bool gMdnsStarted = false;

void startMdnsIfNeeded() {
  if (gMdnsStarted || gMdnsName.isEmpty()) return;
  if (!MDNS.begin(gMdnsName.c_str())) {
    LOG("Error starting mDNS");
    return;
  }
  gMdnsStarted = true;
  LOG("mDNS started: %s.local", gMdnsName.c_str());
}

}

void TaskWeb(void*) {
  for (;;) {
    webHandleClientLoop();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void TaskSensor(void*) {
  for (;;) {
    readTankLevel();
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
}

void setup() {
  Serial.begin(115200);
  bool resumeAutoAfterCrash = autoRecoveryInitialize();
  otaManagerInit();
  workerOtaManagerInit();
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  statusLedBegin();
  vTaskDelay(pdMS_TO_TICKS(3000));
  char btmac[13];
  getBtMacHex(btmac);
  LOG("Bluetooth MAC address: %s", btmac);

  char wifiLast6[7];
  getWifiMacLast6Hex(wifiLast6);
  gMdnsName = String("plant-watering-") + wifiLast6;

  loadSettings();
  clockManagerInit();

  WiFiProvisioner provisioner;
  WiFiProvisioner::Config &config = provisioner.getConfig();
  config.PROJECT_TITLE = "Plant Watering";
  config.AP_NAME = gMdnsName.c_str();
  provisioner.onSuccess([](const char* ssid, const char* password, const char*) {
    saveWifiCred(ssid, password);
  });
  provisioner.getConfig().SHOW_INPUT_FIELD = false;
  provisioner.getConfig().SHOW_RESET_FIELD = false;

  WiFiStartupResult wifiResult = connectToWiFi();
  bool bootOfflineForRecovery =
      resumeAutoAfterCrash &&
      wifiResult == WiFiStartupResult::CONNECTION_FAILED;
  if (wifiResult != WiFiStartupResult::CONNECTED &&
      !bootOfflineForRecovery) {
    provisioner.startProvisioning();
    while (WiFi.status() != WL_CONNECTED) delay(500);
  } else if (bootOfflineForRecovery) {
    LOG("Crash recovery continuing offline; WiFi will retry in background");
  }
  initializeWiFiMaintenance();
  clockRequestNtpSync();

  bool pumpReady = pumpBegin();
  if (!pumpReady) LOG("Pump controller unavailable");
  sensorBegin();
  wateringManagerInit();
  btMainBegin();
  startMdnsIfNeeded();

  webBegin();
  TaskHandle_t webTask = nullptr;
  TaskHandle_t sensorTask = nullptr;
  TaskHandle_t wateringTask = nullptr;
  xTaskCreate(TaskSensor, "sensorTask", 2048, nullptr, 2, &sensorTask);
  xTaskCreate(TaskWorkerSchedule, "waterTask", 8192, nullptr, 2, &wateringTask);
  if (!pumpReady || !wateringTask || !otaMarkRunningAppValid()) {
    LOG("OTA running app validation did not complete");
  }
  if (resumeAutoAfterCrash && pumpReady && wateringTask) {
    LOG("Restoring auto mode after eligible crash/watchdog reset");
    setAutoEnabled(true);
  }
  xTaskCreate(TaskWeb, "webTask", 6144, nullptr, 1, &webTask);
  webSetDiagnosticsTaskHandles(xTaskGetCurrentTaskHandle(), webTask,
                               sensorTask, wateringTask);
}

void loop() {
  if (!workerOtaIsActive()) BT_TLV::btCommonServiceScan();
  if (serviceWiFiMaintenance()) {
    LOG("WiFi reconnected; requesting NTP sync");
    clockRequestNtpSync();
    startMdnsIfNeeded();
  }
  clockManagerLoop();
  otaManagerLoop();
  workerOtaManagerLoop();
  maybeSaveSettings();
  vTaskDelay(pdMS_TO_TICKS(1000));
}
