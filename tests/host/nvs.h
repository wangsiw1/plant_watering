#pragma once

#include "esp_err.h"
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

constexpr esp_err_t ESP_ERR_NVS_NOT_FOUND = 0x1102;
constexpr esp_err_t ESP_ERR_NVS_TYPE_MISMATCH = 0x1103;
constexpr esp_err_t ESP_ERR_NVS_INVALID_LENGTH = 0x110c;

// Preferences and native NVS calls share the same "plant" namespace.
struct HostNvs {
  std::map<std::string, std::string> strings;
  std::map<std::string, std::vector<uint8_t>> bytes;
  size_t stringReads = 0;
  size_t stringWrites = 0;
  esp_err_t nextReadError = ESP_OK;
  esp_err_t nextWriteError = ESP_OK;
};

inline HostNvs& hostPlantNvs() {
  static HostNvs store;
  return store;
}

using nvs_handle_t = HostNvs*;

inline esp_err_t nvs_get_str(nvs_handle_t store, const char* key, char* out, size_t* length) {
  ++store->stringReads;
  if (store->nextReadError != ESP_OK) {
    esp_err_t error = store->nextReadError;
    store->nextReadError = ESP_OK;
    return error;
  }
  auto it = store->strings.find(key);
  if (it == store->strings.end())
    return store->bytes.count(key) ? ESP_ERR_NVS_TYPE_MISMATCH : ESP_ERR_NVS_NOT_FOUND;
  const size_t required = it->second.size() + 1;
  if (out && *length < required) return ESP_ERR_NVS_INVALID_LENGTH;
  if (out) std::memcpy(out, it->second.c_str(), required);
  *length = required;
  return ESP_OK;
}

inline esp_err_t nvs_set_str(nvs_handle_t store, const char* key, const char* value) {
  if (store->nextWriteError != ESP_OK) {
    esp_err_t error = store->nextWriteError;
    store->nextWriteError = ESP_OK;
    return error;
  }
  ++store->stringWrites;
  store->bytes.erase(key);
  store->strings[key] = value;
  return ESP_OK;
}

inline esp_err_t nvs_commit(nvs_handle_t) { return ESP_OK; }
