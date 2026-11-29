#pragma once
#include <stdint.h>
enum esp_mac_type_t { ESP_MAC_BT, ESP_MAC_WIFI_STA };
void esp_read_mac(uint8_t mac[6], esp_mac_type_t type);
