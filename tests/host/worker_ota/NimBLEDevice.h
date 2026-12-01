#pragma once

#include "freertos/FreeRTOS.h"
#include <cstddef>
#include <vector>

class NimBLEAdvertisedDevice;
constexpr uint8_t BLE_ADDR_PUBLIC = 0;
struct NimBLEAddress { NimBLEAddress(const uint8_t*, uint8_t) {} };

struct NimBLEScan {
  bool scanning = true;
  void stop() { scanning = false; }
  bool isScanning() const { return scanning; }
};
struct NimBLERemoteCharacteristic {
  std::vector<uint8_t> readValue();
  bool writeValue(const uint8_t* data, size_t len, bool response);
};
struct NimBLERemoteService {
  NimBLERemoteCharacteristic* getCharacteristic(const char* uuid);
};
struct NimBLEClient {
  bool connected = false;
  size_t mtu = 23;
  void setConnectionParams(int, int, int, int) {}
  void setConnectTimeout(unsigned) {}
  bool connect(const NimBLEAddress&) { return connected = true; }
  bool isConnected() const { return connected; }
  void disconnect() { connected = false; }
  size_t getMTU() const { return mtu; }
  NimBLERemoteService* getService(const char* uuid);
};
struct NimBLEDevice {
  static void setMTU(unsigned) {}
  static NimBLEScan* getScan();
  static NimBLEClient* createClient();
  static void deleteClient(NimBLEClient* client);
};
