#pragma once

#include "Utility.h"

enum class UiLanguage : uint8_t {
  ENGLISH = 0,
  SIMPLIFIED_CHINESE = 1
};

struct Settings {
  char name[UTF8_NAME_STORAGE_BYTES];
  uint32_t dataSyncInterval;
  uint8_t pumpDelaySeconds;
  uint8_t manualPumpTimeoutSeconds;
  uint32_t activeStart;
  uint32_t activeEnd;
  int16_t tzOffsetMinutes;
  UiLanguage language;
};

template <typename T>
struct SettingChange {
  T value{};
  bool supplied = false;

  void set(T next) {
    value = next;
    supplied = true;
  }
};

struct SettingsEdit {
  // A null name means no edit. The caller owns the string until apply returns.
  const char* name = nullptr;
  SettingChange<uint32_t> dataSyncInterval;
  SettingChange<uint8_t> pumpDelaySeconds;
  SettingChange<uint8_t> manualPumpTimeoutSeconds;
  SettingChange<uint32_t> activeStart;
  SettingChange<uint32_t> activeEnd;
  SettingChange<int16_t> tzOffsetMinutes;
  SettingChange<UiLanguage> language;
};

void getSettingsSnapshot(Settings& out);
// Applies the supplied preferences together under the settings lock.
bool applySettingsEdit(const SettingsEdit& edit);
