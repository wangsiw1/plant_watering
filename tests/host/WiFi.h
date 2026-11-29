#pragma once
constexpr int WL_CONNECTED = 3;
struct HostWiFi {
  void setAutoReconnect(bool) {}
  void begin(const char*, const char* = nullptr) {}
  int status() const { return 0; }
  void reconnect() {}
};
static HostWiFi WiFi;
