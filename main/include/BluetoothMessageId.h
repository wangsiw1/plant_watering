#pragma once

#include <stdint.h>

struct BtMessageId {
  uint64_t sessionId;
  uint32_t sequence;
};
