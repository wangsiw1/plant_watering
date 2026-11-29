#pragma once

#include <stdint.h>

uint64_t getSavedUtc();
void setSavedUtc(uint64_t utcSec, bool saveImmediately);
void recordClockCorrection(uint64_t oldNowUtcSec, uint64_t newNowUtcSec,
                           bool saveImmediately);
