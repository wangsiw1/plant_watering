#pragma once
#include "Arduino.h"
#include "nvs.h"

// The firmware stores its settings in one NVS namespace ("plant").
class Preferences {
  template<class T> T get(const char* key, T fallback) {
    T value{};
    return getBytes(key, &value, sizeof(value)) == sizeof(value) ? value : fallback;
  }
protected:
  nvs_handle_t _handle = nullptr;
public:
  bool begin(const char* name, bool) {
    if (std::strcmp(name, "plant") != 0) return false;
    _handle = &hostPlantNvs();
    return true;
  }
  void end() { _handle = nullptr; }
  bool clear() { *_handle = {}; return true; }
  void remove(const char* key) {
    _handle->strings.erase(key);
    _handle->bytes.erase(key);
  }
  size_t getBytesLength(const char* key) {
    auto it = _handle->bytes.find(key);
    return it == _handle->bytes.end() ? 0 : it->second.size();
  }
  size_t getBytes(const char* key, void* out, size_t capacity) {
    size_t size = getBytesLength(key);
    if (!size || size > capacity) return 0;
    std::memcpy(out, _handle->bytes.at(key).data(), size);
    return size;
  }
  size_t putBytes(const char* key, const void* value, size_t size) {
    const auto* bytes = static_cast<const uint8_t*>(value);
    _handle->strings.erase(key);
    _handle->bytes[key].assign(bytes, bytes + size);
    return size;
  }
  String getString(const char* key, const char* fallback) {
    auto it = _handle->strings.find(key);
    return it == _handle->strings.end() ? fallback : it->second.c_str();
  }
  size_t putString(const char* key, const char* value) {
    if (nvs_set_str(_handle, key, value) != ESP_OK) return 0;
    return std::strlen(value);
  }
  uint32_t getUInt(const char* key, uint32_t fallback) { return get(key, fallback); }
  int getInt(const char* key, int fallback) { return get(key, fallback); }
  uint8_t getUChar(const char* key, uint8_t fallback) { return get(key, fallback); }
  size_t putUInt(const char* key, uint32_t v) { return putBytes(key, &v, sizeof(v)); }
  size_t putInt(const char* key, int v) { return putBytes(key, &v, sizeof(v)); }
  size_t putUChar(const char* key, uint8_t v) { return putBytes(key, &v, sizeof(v)); }
};
