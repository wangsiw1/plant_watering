#pragma once
#include "freertos/FreeRTOS.h"

struct NimBLEAdvertisedDevice {
  uint8_t mac[6];
};
struct NimBLEScan {
  void setInterval(int) {}
  void setWindow(int) {}
  void setMaxResults(int) {}
};
constexpr int ESP_PWR_LVL_P9 = 9;
struct NimBLEDevice {
  static void init(const char*) {}
  static void setPower(int) {}
  static NimBLEScan* getScan() {
    static NimBLEScan scan;
    return &scan;
  }
};
