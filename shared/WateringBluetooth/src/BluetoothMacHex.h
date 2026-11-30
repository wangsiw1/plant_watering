#pragma once

#include <stdint.h>
#include <stdio.h>

// Format the six address bytes as twelve lowercase hex digits and a terminating null.
inline void macToHexLower(const uint8_t mac[6], char out[13]) {
  if (!out) return;
  snprintf(out, 13, "%02x%02x%02x%02x%02x%02x",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}
