#pragma once

#include "freertos/FreeRTOS.h"
#include <string>

class NimBLEAdvertisedDevice;
constexpr uint8_t BLE_ADDR_PUBLIC = 0;
struct NimBLEAddress { NimBLEAddress(const uint8_t*, uint8_t) {} };

struct NimBLEScan {
  bool scanning = true;
  void stop() { scanning = false; }
  bool isScanning() const { return scanning; }
};
struct NimBLERemoteCharacteristic {
  std::string readValue();
  bool writeValue(const uint8_t* data, size_t len, bool response);
};
struct NimBLERemoteService {
  NimBLERemoteCharacteristic* getCharacteristic(const char* uuid);
};
struct NimBLEClient {
  bool connected = false;
  void setConnectionParams(int, int, int, int) {}
  void setConnectTimeout(unsigned) {}
  bool connect(const NimBLEAddress&) { return connected = true; }
  bool isConnected() const { return connected; }
  void disconnect() { connected = false; }
  size_t getMTU() const { return 23; }
  NimBLERemoteService* getService(const char* uuid);
};
struct NimBLEDevice {
  static void setMTU(unsigned) {}
  static NimBLEScan* getScan();
  static NimBLEClient* createClient();
  static void deleteClient(NimBLEClient* client);
};
