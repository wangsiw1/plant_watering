#include <Preferences.h>
#include <unity.h>

#include "ClockCheckpoint.h"
#include "Settings.h"
#include "SettingsStorage.h"
#include "WorkerRegistry.h"
#include "esp_mac.h"
#include "esp_timer.h"

namespace {
int64_t nowUs;
constexpr char workerMac[] = "000000000001";

void checkpointComparesAllNamesAndOnlyWritesAnEditedName() {
  TEST_ASSERT_TRUE(resetStoredSettings());
  const char* name = u8"Greenhouse 苗";
  for (int i = 0; i < MAX_WORKER_COUNT; ++i) {
    char mac[13];
    snprintf(mac, sizeof(mac), "%012X", i + 1);
    TEST_ASSERT_TRUE(addWorkerByHex(mac, 2000, 5, name));
    for (int p = 0; p < MAX_POTS_PER_DEVICE; ++p)
      TEST_ASSERT_TRUE(updateWorkerByHex(mac, 2000, 5, 3600, name, p));
  }
  const unsigned nameCount = 1 + MAX_WORKER_COUNT * (1 + MAX_POTS_PER_DEVICE);
  auto& store = hostPlantNvs();
  saveSettingsNow();
  TEST_ASSERT_EQUAL_UINT(nameCount, store.stringWrites);
  store.stringReads = store.stringWrites = 0;
  setSavedUtc(1700000000, true);
  TEST_ASSERT_EQUAL_UINT(nameCount, store.stringReads);
  TEST_ASSERT_EQUAL_UINT(0, store.stringWrites);
  TEST_ASSERT_TRUE(updateWorkerByHex(workerMac, 2000, 5, 3600, "Mint", 15));
  saveSettingsNow();
  TEST_ASSERT_EQUAL_UINT(1, store.stringWrites);
  loadSettings();
  WorkerConfig worker{};
  TEST_ASSERT_TRUE(getWorkerConfigAt(0, worker));
  TEST_ASSERT_EQUAL_STRING("Mint", worker.potName[15]);
  TEST_ASSERT_EQUAL_STRING(name, worker.potName[14]);
}

void missingAndEmptyNamesKeepTheirStorageSemantics() {
  TEST_ASSERT_TRUE(resetStoredSettings());
  TEST_ASSERT_TRUE(addWorkerByHex(workerMac, 2000, 5));
  TEST_ASSERT_TRUE(updateWorkerByHex(workerMac, 2000, 5, 3600, "", 1));
  Preferences prefs;
  prefs.begin("plant", false);
  prefs.putString("wpnm0_0", "");
  prefs.putUInt("wpnm0_1", 42);
  auto& store = hostPlantNvs();
  store.stringWrites = 0;
  saveSettingsNow();
  TEST_ASSERT_EQUAL_UINT(1, store.stringWrites);  // Only the controller's default name.
  TEST_ASSERT_EQUAL_STRING("missing", prefs.getString("wname0", "missing").c_str());
  TEST_ASSERT_EQUAL_STRING("", prefs.getString("wpnm0_0", "missing").c_str());
  TEST_ASSERT_EQUAL_UINT32(42, prefs.getUInt("wpnm0_1", 0));

  SettingsEdit edit{};
  edit.name = "";
  TEST_ASSERT_TRUE(applySettingsEdit(edit));
  TEST_ASSERT_TRUE(updateWorkerByHex(workerMac, 2000, 5, 3600, "Basil", 1));
  saveSettingsNow();
  TEST_ASSERT_EQUAL_STRING("", prefs.getString("name", "missing").c_str());
  TEST_ASSERT_EQUAL_STRING("Basil", prefs.getString("wpnm0_1", "missing").c_str());
  loadSettings();
  Settings loaded{};
  getSettingsSnapshot(loaded);
  TEST_ASSERT_EQUAL_STRING("", loaded.name);
}

void oversizedLegacyNamesAreNormalizedOnceAtUtf8Boundaries() {
  TEST_ASSERT_TRUE(resetStoredSettings());
  TEST_ASSERT_TRUE(addWorkerByHex(workerMac, 2000, 5));
  saveSettingsNow();
  const std::string exact = std::string(61, 'a') + u8"苗";  // 64 bytes
  const std::string prefix(63, 'b');
  Preferences prefs;
  prefs.begin("plant", false);
  prefs.putString("name", (exact + "x").c_str());
  prefs.putString("wname0", (prefix + u8"苗").c_str());
  prefs.putString("wpnm0_0", (exact + "y").c_str());
  loadSettings();
  TEST_ASSERT_TRUE(updateWorkerByHex(workerMac, 2000, 5, 3600, "", 0));
  auto& store = hostPlantNvs();
  store.stringWrites = 0;
  saveSettingsNow();
  TEST_ASSERT_EQUAL_UINT(3, store.stringWrites);
  TEST_ASSERT_EQUAL_STRING(exact.c_str(), prefs.getString("name", "missing").c_str());
  TEST_ASSERT_EQUAL_STRING(prefix.c_str(), prefs.getString("wname0", "missing").c_str());
  TEST_ASSERT_EQUAL_STRING("", prefs.getString("wpnm0_0", "missing").c_str());
  saveSettingsNow();
  TEST_ASSERT_EQUAL_UINT(3, store.stringWrites);
}

void failedNameReadOrWriteKeepsAClearPendingForRetry() {
  TEST_ASSERT_TRUE(resetStoredSettings());
  saveSettingsNow();
  SettingsEdit edit{};
  edit.name = "";
  TEST_ASSERT_TRUE(applySettingsEdit(edit));
  nowUs += 5000000;
  auto& store = hostPlantNvs();
  store.stringWrites = 0;
  store.nextReadError = ESP_ERR_NO_MEM;
  maybeSaveSettings();
  TEST_ASSERT_EQUAL_UINT(0, store.stringWrites);
  store.nextWriteError = ESP_ERR_NO_MEM;
  maybeSaveSettings();
  TEST_ASSERT_EQUAL_UINT(0, store.stringWrites);
  TEST_ASSERT_FALSE(store.strings.at("name").empty());
  maybeSaveSettings();
  TEST_ASSERT_EQUAL_UINT(1, store.stringWrites);
  TEST_ASSERT_EQUAL_STRING("", store.strings.at("name").c_str());
}
}  // namespace

int64_t esp_timer_get_time() { return nowUs; }
void esp_read_mac(uint8_t out[6], esp_mac_type_t) { std::fill_n(out, 6, 0); }

void setup() {
  UNITY_BEGIN();
  RUN_TEST(checkpointComparesAllNamesAndOnlyWritesAnEditedName);
  RUN_TEST(missingAndEmptyNamesKeepTheirStorageSemantics);
  RUN_TEST(oversizedLegacyNamesAreNormalizedOnceAtUtf8Boundaries);
  RUN_TEST(failedNameReadOrWriteKeepsAClearPendingForRetry);
  UNITY_END();
}
