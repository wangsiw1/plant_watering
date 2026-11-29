#pragma once

#include <Arduino.h>

bool loadWifiCredentials(String& ssid, String& password);
bool hasWifiCredentials();
void saveWifiCred(const char* ssid, const char* password);
bool clearWifiCredentials();
