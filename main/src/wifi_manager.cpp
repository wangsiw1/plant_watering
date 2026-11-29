#include "WifiManager.h"

#include "Utility.h"
#include "WifiCredentials.h"

#include <WiFi.h>
#include "esp_timer.h"

namespace {
constexpr uint32_t WIFI_RECONNECT_DELAYS_MS[] = {5000, 15000, 30000, 60000};
constexpr size_t LAST_RECONNECT_DELAY =
    sizeof(WIFI_RECONNECT_DELAYS_MS) / sizeof(WIFI_RECONNECT_DELAYS_MS[0]) - 1;

// Initialized by setup and advanced by the main loop.
bool gWasConnected = false;
size_t gReconnectAttempt = 0;
int64_t gNextReconnectUs = 0;
}  // namespace

WiFiStartupResult connectToWiFi() {
  String ssid;
  String password;
  if (!loadWifiCredentials(ssid, password)) return WiFiStartupResult::NO_SAVED_CREDENTIALS;
  WiFi.setAutoReconnect(true);
  if (password.isEmpty()) WiFi.begin(ssid.c_str());
  else WiFi.begin(ssid.c_str(), password.c_str());
  int64_t deadline = esp_timer_get_time() + 10000000LL;
  while (WiFi.status() != WL_CONNECTED && esp_timer_get_time() < deadline) {
    delay(250);
  }
  return WiFi.status() == WL_CONNECTED ? WiFiStartupResult::CONNECTED
                                       : WiFiStartupResult::CONNECTION_FAILED;
}

void initializeWiFiMaintenance() {
  WiFi.setAutoReconnect(true);
  gWasConnected = WiFi.status() == WL_CONNECTED;
  gReconnectAttempt = 0;
  gNextReconnectUs = 0;
}

bool serviceWiFiMaintenance() {
  if (WiFi.status() == WL_CONNECTED) {
    bool reconnected = !gWasConnected;
    gWasConnected = true;
    gReconnectAttempt = 0;
    gNextReconnectUs = 0;
    return reconnected;
  }

  int64_t nowUs = esp_timer_get_time();
  if (gWasConnected || gNextReconnectUs == 0) {
    gWasConnected = false;
    gReconnectAttempt = 0;
    gNextReconnectUs = nowUs + static_cast<int64_t>(WIFI_RECONNECT_DELAYS_MS[0]) * 1000;
  } else if (nowUs >= gNextReconnectUs && hasWifiCredentials()) {
    gReconnectAttempt = min(gReconnectAttempt + 1, LAST_RECONNECT_DELAY);
    gNextReconnectUs =
        nowUs + static_cast<int64_t>(WIFI_RECONNECT_DELAYS_MS[gReconnectAttempt]) * 1000;
    LOG("WiFi reconnect attempt=%u", static_cast<unsigned>(gReconnectAttempt));
    WiFi.reconnect();
  }
  return false;
}
