#pragma once
#include "Arduino.h"
#include <map>
#include <vector>

// The firmware stores its settings in one NVS namespace ("plant").
class Preferences {
  using Bytes = std::vector<uint8_t>;
  static std::map<std::string, Bytes>& values() {
    static std::map<std::string, Bytes> data;
    return data;
  }
  template<class T> T get(const char* key, T fallback) {
    T value{};
    return getBytes(key, &value, sizeof(value)) == sizeof(value) ? value : fallback;
  }
public:
  bool begin(const char* name, bool) { return std::strcmp(name, "plant") == 0; }
  void end() {}
  bool clear() { values().clear(); return true; }
  void remove(const char* key) { values().erase(key); }
  size_t getBytesLength(const char* key) {
    auto it = values().find(key);
    return it == values().end() ? 0 : it->second.size();
  }
  size_t getBytes(const char* key, void* out, size_t capacity) {
    size_t size = getBytesLength(key);
    if (!size || size > capacity) return 0;
    std::memcpy(out, values().at(key).data(), size);
    return size;
  }
  size_t putBytes(const char* key, const void* value, size_t size) {
    const auto* bytes = static_cast<const uint8_t*>(value);
    values()[key] = Bytes(bytes, bytes + size);
    return size;
  }
  String getString(const char* key, const char* fallback) {
    auto it = values().find(key);
    if (it == values().end()) return fallback;
    return String(it->second.begin(), it->second.end());
  }
  size_t putString(const char* key, const char* value) {
    return putBytes(key, value, std::strlen(value));
  }
  uint32_t getUInt(const char* key, uint32_t fallback) { return get(key, fallback); }
  int getInt(const char* key, int fallback) { return get(key, fallback); }
  uint8_t getUChar(const char* key, uint8_t fallback) { return get(key, fallback); }
  size_t putUInt(const char* key, uint32_t v) { return putBytes(key, &v, sizeof(v)); }
  size_t putInt(const char* key, int v) { return putBytes(key, &v, sizeof(v)); }
  size_t putUChar(const char* key, uint8_t v) { return putBytes(key, &v, sizeof(v)); }
};
