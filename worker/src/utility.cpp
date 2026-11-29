#include "Utility.h"
#include <esp_mac.h>
#include <cstring>
#include <cctype>
#include <cstdio>

static inline int hexchar_to_nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

bool macFromHexString(const char *macHex, uint8_t out[6]) {
  if (!macHex) return false;
  size_t len = strlen(macHex);
  if (len != 12) return false;
  for (int i = 0; i < 6; ++i) {
    int hi = hexchar_to_nibble(macHex[i*2]);
    int lo = hexchar_to_nibble(macHex[i*2 + 1]);
    if (hi < 0 || lo < 0) return false;
    out[i] = (uint8_t)((hi << 4) | lo);
  }
  return true;
}

void macToHexLower(const uint8_t mac[6], char out[13]) {
  if (!out) return;
  snprintf(out, 13, "%02x%02x%02x%02x%02x%02x",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

void getBtMacHex(char out[13]) {
  uint8_t mac[6];
  esp_read_mac(mac, ESP_MAC_BT);
  macToHexLower(mac, out);
}

uint16_t trimmedMean(const uint16_t *values, size_t count) {
  if (count < 3) return 0;

  uint16_t minimum = values[0];
  uint16_t maximum = values[0];
  uint64_t sum = values[0];
  for (size_t i = 1; i < count; ++i) {
    const uint16_t sample = values[i];
    if (sample < minimum) minimum = sample;
    if (sample > maximum) maximum = sample;
    sum += sample;
  }

  return static_cast<uint16_t>((sum - minimum - maximum) / (count - 2));
}
