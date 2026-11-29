#pragma once

#include <stdint.h>

enum class WiFiStartupResult : uint8_t {
  CONNECTED,
  NO_SAVED_CREDENTIALS,
  CONNECTION_FAILED
};

WiFiStartupResult connectToWiFi();
void initializeWiFiMaintenance();
// Returns true when the station changes from disconnected to connected.
bool serviceWiFiMaintenance();
