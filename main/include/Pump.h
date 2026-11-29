#pragma once

#include <stdint.h>

enum State : uint8_t {
  READY,
  SYNCING,
  WATERING,
  SLEEPING,
  UPDATING
};

enum class PumpMode : uint8_t { Off, Manual, Automatic };

struct RuntimeSnapshot {
  State state;
  bool autoEnabled;
  int64_t lastDataSyncUs;
  int64_t nextDataSyncUs;
  uint32_t modeGeneration;
  PumpMode pump;
};

void getRuntimeSnapshot(RuntimeSnapshot& out);
bool getAutoEnabled();
bool setAutoEnabled(bool enabled);
void setRuntimeState(State state, uint32_t generation = 0);
void setDataSyncRuntime(int64_t lastSyncUs, int64_t nextSyncUs, uint32_t generation);

bool pumpBegin();
bool startManualPump(uint8_t timeoutSeconds);
void stopPump();
bool startAutomaticPump(uint32_t generation);
void stopAutomaticPump(uint32_t generation);
bool automaticPumpRunning(uint32_t generation);
bool automaticModeCurrent(uint32_t generation);

// Serializes the start of a radio advertisement with confirmation of Auto Off.
void lockAutomaticTransmitStart();
void unlockAutomaticTransmitStart();
