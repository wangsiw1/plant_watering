#include "Settings.h"
#include "ClockCheckpoint.h"
#include "SettingsStorage.h"
#include "WifiCredentials.h"
#include "SettingsState.h"

#include "AutoWateringPolicy.h"

#include <Preferences.h>
#include <atomic>
#include <cstring>
#include <nvs.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace {
constexpr uint32_t DATA_SYNC_INTERVAL_MIN = 60;
constexpr uint32_t DATA_SYNC_INTERVAL_MAX = 2419200;
constexpr uint8_t PUMP_DELAY_SECONDS_DEFAULT = 1;
constexpr uint8_t PUMP_DELAY_SECONDS_MAX = 30;
constexpr uint8_t MANUAL_PUMP_TIMEOUT_SECONDS_DEFAULT = 10;
constexpr uint8_t MANUAL_PUMP_TIMEOUT_SECONDS_MIN = 1;
constexpr uint8_t MANUAL_PUMP_TIMEOUT_SECONDS_MAX = 60;
constexpr int64_t SAVE_DEBOUNCE_US = 5000000LL;

Settings gSettings{};
uint64_t gSavedUtcSec = 0;
// Keep the worker snapshot off the task stacks. The persistence lock protects it.
WorkerConfig gPersistenceWorkers[MAX_WORKER_COUNT]{};
uint32_t gDirtyGeneration = 0;
uint32_t gSavedGeneration = 0;
int64_t gDirtyAtUs = 0;
std::atomic<bool> gWifiCredentialsAvailable{false};

SemaphoreHandle_t configMutex() {
  static SemaphoreHandle_t mutex = xSemaphoreCreateMutex();
  return mutex;
}

SemaphoreHandle_t persistenceMutex() {
  static SemaphoreHandle_t mutex = xSemaphoreCreateMutex();
  return mutex;
}

// Acquire before the settings lock whenever an operation needs both.
class PersistenceLock {
 public:
  PersistenceLock() { xSemaphoreTake(persistenceMutex(), portMAX_DELAY); }
  ~PersistenceLock() { xSemaphoreGive(persistenceMutex()); }
  PersistenceLock(const PersistenceLock&) = delete;
  PersistenceLock& operator=(const PersistenceLock&) = delete;
};

Settings defaultSettings() {
  Settings defaults{};
  char defaultName[7];
  getWifiMacLast6Hex(defaultName);
  copyUtf8Truncated(defaultName, defaults.name, sizeof(defaults.name));
  defaults.dataSyncInterval = 3600;
  defaults.pumpDelaySeconds = PUMP_DELAY_SECONDS_DEFAULT;
  defaults.manualPumpTimeoutSeconds = MANUAL_PUMP_TIMEOUT_SECONDS_DEFAULT;
  defaults.activeEnd = 86399;
  defaults.language = UiLanguage::ENGLISH;
  return defaults;
}

bool validSettings(const Settings& value) {
  return value.dataSyncInterval >= DATA_SYNC_INTERVAL_MIN &&
         value.dataSyncInterval <= DATA_SYNC_INTERVAL_MAX &&
         value.pumpDelaySeconds <= PUMP_DELAY_SECONDS_MAX &&
         value.manualPumpTimeoutSeconds >= MANUAL_PUMP_TIMEOUT_SECONDS_MIN &&
         value.manualPumpTimeoutSeconds <= MANUAL_PUMP_TIMEOUT_SECONDS_MAX &&
         value.activeStart < 86400 && value.activeEnd < 86400 &&
         value.tzOffsetMinutes >= -14 * 60 &&
         value.tzOffsetMinutes <= 14 * 60 &&
         (value.language == UiLanguage::ENGLISH ||
          value.language == UiLanguage::SIMPLIFIED_CHINESE);
}

class SnapshotPreferences : public Preferences {
 public:
  bool saveNameIfChanged(const char* key, const char* name) {
    // Use the open Preferences handle. NVS distinguishes a missing string from
    // one too large for the buffer; the bounded Preferences getter merges them.
    size_t length = sizeof(storedName_);
    switch (nvs_get_str(_handle, key, storedName_, &length)) {
      case ESP_OK:
        if (strcmp(storedName_, name) == 0) return true;
        break;
      case ESP_ERR_NVS_NOT_FOUND:
      case ESP_ERR_NVS_TYPE_MISMATCH:
        if (*name == '\0') return true;  // Missing names compare as empty on save.
        break;
      case ESP_ERR_NVS_INVALID_LENGTH:
        break;  // An oversized legacy string differs from every permitted name.
      default:
        return false;
    }
    // Preferences::putString returns zero for both a successful empty write and an error.
    return nvs_set_str(_handle, key, name) == ESP_OK && nvs_commit(_handle) == ESP_OK;
  }

 private:
  char storedName_[UTF8_NAME_STORAGE_BYTES];
};

bool writeSnapshot(const Settings& settings, uint64_t savedUtcSec, int workerCount) {
  SnapshotPreferences prefs;
  if (!prefs.begin("plant", false)) return false;
  if (!prefs.saveNameIfChanged("name", settings.name)) return false;
  if (prefs.getUInt("dsint", 0) != settings.dataSyncInterval)
    prefs.putUInt("dsint", settings.dataSyncInterval);
  if (prefs.getUChar("pdelay", UINT8_MAX) != settings.pumpDelaySeconds)
    prefs.putUChar("pdelay", settings.pumpDelaySeconds);
  if (prefs.getUChar("mptime", UINT8_MAX) !=
      settings.manualPumpTimeoutSeconds)
    prefs.putUChar("mptime", settings.manualPumpTimeoutSeconds);
  if (prefs.getUInt("start", UINT32_MAX) != settings.activeStart)
    prefs.putUInt("start", settings.activeStart);
  if (prefs.getUInt("end", UINT32_MAX) != settings.activeEnd)
    prefs.putUInt("end", settings.activeEnd);
  if (prefs.getInt("tz", INT32_MAX) != settings.tzOffsetMinutes)
    prefs.putInt("tz", settings.tzOffsetMinutes);
  if (prefs.getUChar("lang", UINT8_MAX) !=
      static_cast<uint8_t>(settings.language)) {
    prefs.putUChar("lang", static_cast<uint8_t>(settings.language));
  }

  uint64_t previous64 = 0;
  if (prefs.getBytes("utc64", &previous64, sizeof(previous64)) != sizeof(previous64) ||
      previous64 != savedUtcSec) {
    prefs.putBytes("utc64", &savedUtcSec, sizeof(savedUtcSec));
  }
  if (prefs.getUInt("wcount", UINT32_MAX) != static_cast<uint32_t>(workerCount))
    prefs.putUInt("wcount", workerCount);

  for (int i = 0; i < workerCount; ++i) {
    const WorkerConfig& worker = gPersistenceWorkers[i];
    char key[24];
    uint8_t previousMac[6] = {};
    snprintf(key, sizeof(key), "wmac%d", i);
    if (prefs.getBytes(key, previousMac, sizeof(previousMac)) != sizeof(previousMac) ||
        memcmp(previousMac, worker.mac, sizeof(previousMac)) != 0) {
      prefs.putBytes(key, worker.mac, 6);
    }
    snprintf(key, sizeof(key), "wname%d", i);
    if (!prefs.saveNameIfChanged(key, worker.workerName)) return false;
    snprintf(key, sizeof(key), "wpc%d", i);
    if (prefs.getUChar(key, 0) != worker.potCount)
      prefs.putUChar(key, worker.potCount);
    uint16_t previousValues[MAX_POTS_PER_DEVICE] = {};
    snprintf(key, sizeof(key), "wtharr%d", i);
    if (prefs.getBytes(key, previousValues, sizeof(previousValues)) !=
            sizeof(previousValues) ||
        memcmp(previousValues, worker.thresholds, sizeof(previousValues)) != 0) {
      prefs.putBytes(key, worker.thresholds, sizeof(worker.thresholds));
    }
    memset(previousValues, 0, sizeof(previousValues));
    snprintf(key, sizeof(key), "wdurarr%d", i);
    if (prefs.getBytes(key, previousValues, sizeof(previousValues)) !=
            sizeof(previousValues) ||
        memcmp(previousValues, worker.durations, sizeof(previousValues)) != 0) {
      prefs.putBytes(key, worker.durations, sizeof(worker.durations));
    }
    uint32_t previousIntervals[MAX_POTS_PER_DEVICE] = {};
    snprintf(key, sizeof(key), "wintarr%d", i);
    if (prefs.getBytes(key, previousIntervals, sizeof(previousIntervals)) !=
            sizeof(previousIntervals) ||
        memcmp(previousIntervals, worker.waterIntervals,
               sizeof(previousIntervals)) != 0) {
      prefs.putBytes(key, worker.waterIntervals,
                     sizeof(worker.waterIntervals));
    }
    uint32_t previousWatering[MAX_POTS_PER_DEVICE] = {};
    snprintf(key, sizeof(key), "wlastarr%d", i);
    if (prefs.getBytes(key, previousWatering, sizeof(previousWatering)) !=
            sizeof(previousWatering) ||
        memcmp(previousWatering, worker.lastAutoWateringUtcSec,
               sizeof(previousWatering)) != 0) {
      prefs.putBytes(key, worker.lastAutoWateringUtcSec,
                     sizeof(worker.lastAutoWateringUtcSec));
    }
    for (int pot = 0; pot < worker.potCount; ++pot) {
      snprintf(key, sizeof(key), "wpnm%d_%d", i, pot);
      if (!prefs.saveNameIfChanged(key, worker.potName[pot])) return false;
    }
  }
  prefs.end();
  return true;
}

int readSnapshot(Settings& loaded, uint64_t& savedUtcSec) {
  int workerCount = 0;
  Preferences prefs;
  if (prefs.begin("plant", true)) {
    String name = prefs.getString("name", loaded.name);
    copyUtf8Truncated(name.c_str(), loaded.name, sizeof(loaded.name));
    loaded.dataSyncInterval =
        constrain(prefs.getUInt("dsint", 3600), DATA_SYNC_INTERVAL_MIN, DATA_SYNC_INTERVAL_MAX);
    loaded.pumpDelaySeconds = static_cast<uint8_t>(constrain(
        prefs.getUChar("pdelay", PUMP_DELAY_SECONDS_DEFAULT), 0,
        PUMP_DELAY_SECONDS_MAX));
    loaded.manualPumpTimeoutSeconds = static_cast<uint8_t>(constrain(
        prefs.getUChar("mptime", MANUAL_PUMP_TIMEOUT_SECONDS_DEFAULT),
        MANUAL_PUMP_TIMEOUT_SECONDS_MIN, MANUAL_PUMP_TIMEOUT_SECONDS_MAX));
    loaded.activeStart =
        min(prefs.getUInt("start", 0), static_cast<uint32_t>(86399));
    loaded.activeEnd =
        min(prefs.getUInt("end", 86399), static_cast<uint32_t>(86399));
    loaded.tzOffsetMinutes =
        static_cast<int16_t>(constrain(prefs.getInt("tz", 0), -14 * 60, 14 * 60));
    uint8_t storedLanguage = prefs.getUChar(
        "lang", static_cast<uint8_t>(UiLanguage::ENGLISH));
    loaded.language =
        storedLanguage == static_cast<uint8_t>(UiLanguage::SIMPLIFIED_CHINESE)
            ? UiLanguage::SIMPLIFIED_CHINESE
            : UiLanguage::ENGLISH;
    if (prefs.getBytes("utc64", &savedUtcSec, sizeof(savedUtcSec)) !=
        sizeof(savedUtcSec)) {
      uint64_t legacyLocalEpoch = 0;
      if (prefs.getBytes("epoch64", &legacyLocalEpoch, sizeof(legacyLocalEpoch)) ==
          sizeof(legacyLocalEpoch)) {
        int64_t migrated =
            static_cast<int64_t>(legacyLocalEpoch) -
            static_cast<int64_t>(loaded.tzOffsetMinutes) * 60;
        savedUtcSec = migrated > 0 ? static_cast<uint64_t>(migrated) : 0;
      }
    }
    int storedCount = min(static_cast<int>(prefs.getUInt("wcount", 0)),
                          MAX_WORKER_COUNT);
    for (int i = 0; i < storedCount; ++i) {
      WorkerConfig worker{};
      char key[24];
      snprintf(key, sizeof(key), "wmac%d", i);
      if (prefs.getBytes(key, worker.mac, 6) != 6) continue;
      bool duplicate = false;
      for (int existing = 0; existing < workerCount; ++existing) {
        if (memcmp(gPersistenceWorkers[existing].mac, worker.mac, 6) == 0)
          duplicate = true;
      }
      if (duplicate) continue;
      snprintf(key, sizeof(key), "wname%d", i);
      String workerName = prefs.getString(key, "");
      copyUtf8Truncated(workerName.c_str(), worker.workerName,
                        sizeof(worker.workerName));
      snprintf(key, sizeof(key), "wpc%d", i);
      worker.potCount =
          static_cast<uint8_t>(constrain(prefs.getUChar(key, 1), 1, MAX_POTS_PER_DEVICE));
      for (int pot = 0; pot < MAX_POTS_PER_DEVICE; ++pot) {
        worker.thresholds[pot] = DEFAULT_WORKER_THRESHOLD;
        worker.durations[pot] = DEFAULT_WORKER_DURATION;
        worker.waterIntervals[pot] = DEFAULT_WATER_INTERVAL;
        worker.lastAutoWateringUtcSec[pot] = 0;
      }
      snprintf(key, sizeof(key), "wtharr%d", i);
      prefs.getBytes(key, worker.thresholds, sizeof(worker.thresholds));
      snprintf(key, sizeof(key), "wdurarr%d", i);
      prefs.getBytes(key, worker.durations, sizeof(worker.durations));
      snprintf(key, sizeof(key), "wintarr%d", i);
      if (prefs.getBytesLength(key) == sizeof(worker.waterIntervals)) {
        prefs.getBytes(key, worker.waterIntervals,
                       sizeof(worker.waterIntervals));
      }
      snprintf(key, sizeof(key), "wlastarr%d", i);
      if (prefs.getBytesLength(key) ==
          sizeof(worker.lastAutoWateringUtcSec)) {
        prefs.getBytes(key, worker.lastAutoWateringUtcSec,
                       sizeof(worker.lastAutoWateringUtcSec));
      }
      for (int pot = 0; pot < worker.potCount; ++pot) {
        worker.thresholds[pot] = min(worker.thresholds[pot], static_cast<uint16_t>(4095));
        worker.durations[pot] =
            static_cast<uint16_t>(constrain(worker.durations[pot], 1, 60));
        worker.waterIntervals[pot] = constrain(
            worker.waterIntervals[pot], WATER_INTERVAL_MIN,
            WATER_INTERVAL_MAX);
        snprintf(key, sizeof(key), "wpnm%d_%d", i, pot);
        String potName = prefs.getString(key, "");
        copyUtf8Truncated(potName.c_str(), worker.potName[pot],
                          sizeof(worker.potName[pot]));
      }
      gPersistenceWorkers[workerCount++] = worker;
    }
    prefs.end();
  }
  return workerCount;
}
}  // namespace

SettingsLock::SettingsLock() { xSemaphoreTake(configMutex(), portMAX_DELAY); }
SettingsLock::~SettingsLock() { xSemaphoreGive(configMutex()); }

void SettingsLock::markChanged() const {
  ++gDirtyGeneration;
  if (gDirtyGeneration == 0) ++gDirtyGeneration;
  gDirtyAtUs = esp_timer_get_time();
}

void loadSettings() {
  PersistenceLock persistence;
  Settings loaded = defaultSettings();
  uint64_t savedUtcSec = 0;
  int workerCount = readSnapshot(loaded, savedUtcSec);
  SettingsLock lock;
  gSettings = loaded;
  gSavedUtcSec = savedUtcSec;
  replaceWorkerConfigs(lock, gPersistenceWorkers, workerCount);
  gSavedGeneration = gDirtyGeneration;
}

void getSettingsSnapshot(Settings& out) {
  SettingsLock lock;
  out = gSettings;
}

bool applySettingsEdit(const SettingsEdit& edit) {
  SettingsLock lock;
  Settings next = gSettings;
  if (edit.name) copyUtf8Truncated(edit.name, next.name, sizeof(next.name));
  if (edit.dataSyncInterval.supplied) next.dataSyncInterval = edit.dataSyncInterval.value;
  if (edit.pumpDelaySeconds.supplied) next.pumpDelaySeconds = edit.pumpDelaySeconds.value;
  if (edit.manualPumpTimeoutSeconds.supplied) {
    next.manualPumpTimeoutSeconds = edit.manualPumpTimeoutSeconds.value;
  }
  if (edit.activeStart.supplied) next.activeStart = edit.activeStart.value;
  if (edit.activeEnd.supplied) next.activeEnd = edit.activeEnd.value;
  if (edit.tzOffsetMinutes.supplied) next.tzOffsetMinutes = edit.tzOffsetMinutes.value;
  if (edit.language.supplied) next.language = edit.language.value;
  if (!validSettings(next)) return false;
  gSettings = next;
  lock.markChanged();
  return true;
}

uint64_t getSavedUtc() {
  SettingsLock lock;
  return gSavedUtcSec;
}

void setSavedUtc(uint64_t utcSec, bool saveImmediately) {
  {
    SettingsLock lock;
    gSavedUtcSec = utcSec;
    lock.markChanged();
  }
  if (saveImmediately) saveSettingsNow();
}

void recordClockCorrection(uint64_t oldNowUtcSec, uint64_t newNowUtcSec,
                           bool saveImmediately) {
  {
    SettingsLock lock;
    rebaseWorkerHistory(lock, oldNowUtcSec, newNowUtcSec);
    gSavedUtcSec = newNowUtcSec;
    lock.markChanged();
  }
  if (saveImmediately) saveSettingsNow();
}

bool loadWifiCredentials(String& ssid, String& password) {
  PersistenceLock persistence;
  Preferences prefs;
  if (!prefs.begin("plant", true)) {
    gWifiCredentialsAvailable.store(false);
    return false;
  }
  ssid = prefs.getString("ssid", "");
  password = prefs.getString("password", "");
  prefs.end();
  gWifiCredentialsAvailable.store(!ssid.isEmpty());
  return !ssid.isEmpty();
}

bool hasWifiCredentials() {
  return gWifiCredentialsAvailable.load();
}

void saveWifiCred(const char* ssid, const char* password) {
  PersistenceLock persistence;
  Preferences prefs;
  if (!prefs.begin("plant", false)) return;
  prefs.putString("ssid", ssid ? ssid : "");
  prefs.putString("password", password ? password : "");
  prefs.end();
  gWifiCredentialsAvailable.store(ssid && ssid[0] != '\0');
}

bool clearWifiCredentials() {
  PersistenceLock persistence;
  Preferences prefs;
  if (!prefs.begin("plant", false)) return false;
  prefs.remove("ssid");
  prefs.remove("password");
  prefs.end();
  gWifiCredentialsAvailable.store(false);
  return true;
}

bool resetStoredSettings() {
  PersistenceLock persistence;
  Preferences prefs;
  if (!prefs.begin("plant", false)) return false;
  bool cleared = prefs.clear();
  prefs.end();
  if (!cleared) return false;

  Settings defaults = defaultSettings();
  SettingsLock lock;
  gSettings = defaults;
  gSavedUtcSec = 0;
  replaceWorkerConfigs(lock, nullptr, 0);
  gWifiCredentialsAvailable.store(false);
  lock.markChanged();
  return true;
}

void saveSettingsNow() {
  PersistenceLock persistence;
  Settings settings;
  uint64_t savedUtcSec;
  int workerCount;
  uint32_t generation;
  {
    SettingsLock lock;
    settings = gSettings;
    savedUtcSec = gSavedUtcSec;
    workerCount = copyWorkerConfigs(lock, gPersistenceWorkers);
    generation = gDirtyGeneration;
  }

  if (writeSnapshot(settings, savedUtcSec, workerCount)) {
    SettingsLock lock;
    gSavedGeneration = generation;
  }
}

void maybeSaveSettings() {
  bool due;
  {
    SettingsLock lock;
    due = gDirtyGeneration != gSavedGeneration &&
          esp_timer_get_time() - gDirtyAtUs >= SAVE_DEBOUNCE_US;
  }
  if (due) saveSettingsNow();
}
