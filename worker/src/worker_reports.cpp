#include "WorkerReports.h"

#include "BluetoothTransport.h"
#include "Sensor.h"
#include "Utility.h"

#include <cstring>

#ifndef FW_VERSION
#error "FW_VERSION must be supplied by PlatformIO build_flags"
#endif

namespace WorkerReports {
namespace {
using namespace BT_TLV;

bool buildStatus(BtBodyBuilder& body, const BtMessageId* requestId) {
  WorkerSensorSnapshot snapshot{};
  if (!getWorkerSensorSnapshot(snapshot)) {
    return false;
  }

  btBodyBegin(body, TYPE_STATUS);
  if (!btTlvAppendU16(body, FIELD_BATT, snapshot.batteryMv) ||
      !btTlvAppendU8(body, FIELD_POT_COUNT, WORKER_POT_COUNT) ||
      !btTlvAppendU32(body, FIELD_FW_VERSION, FW_VERSION)) {
    return false;
  }
  uint8_t soilBytes[WORKER_POT_COUNT * 2];
  for (size_t i = 0; i < WORKER_POT_COUNT; ++i) {
    soilBytes[i * 2] = static_cast<uint8_t>(snapshot.soils[i] >> 8);
    soilBytes[i * 2 + 1] = static_cast<uint8_t>(snapshot.soils[i]);
  }
  return btTlvAppend(body, FIELD_SOIL_LIST, soilBytes, sizeof(soilBytes)) &&
         (!requestId || btTlvAppendMessageId(body, FIELD_REQUEST_ID, *requestId));
}
}  // namespace

void advertiseStatus(const uint8_t targetMac[6]) {
  BtBodyBuilder body;
  if (!buildStatus(body, nullptr)) return;
  char targetText[13];
  macToHexLower(targetMac, targetText);
  LOG("BT worker status send target=%s pots=%u fw_version=%lu",
      targetText, static_cast<unsigned>(WORKER_POT_COUNT),
      static_cast<unsigned long>(FW_VERSION));
  BtSendResult result = BtTransport::sendCommand(targetMac, body.data, body.len, 2, 700);
  LOG("BT worker status result target=%s status=%s id=%08lx%08lx:%lu",
      targetText, BtTransport::statusName(result.status),
      static_cast<unsigned long>(result.messageId.sessionId >> 32),
      static_cast<unsigned long>(result.messageId.sessionId & 0xFFFFFFFFULL),
      static_cast<unsigned long>(result.messageId.sequence));
}

bool replyToProbe(const uint8_t targetMac[6], const BtMessageId& requestId) {
  // Only the command task accesses this cache. A retry gets the original sample.
  static uint8_t cachedMac[6] = {};
  static BtMessageId cachedId{};
  static BtBodyBuilder cachedStatus{};
  if (cachedId.sessionId != requestId.sessionId || cachedId.sequence != requestId.sequence ||
      memcmp(cachedMac, targetMac, sizeof(cachedMac)) != 0) {
    if (!buildStatus(cachedStatus, &requestId)) return false;
    cachedId = requestId;
    memcpy(cachedMac, targetMac, sizeof(cachedMac));
  }
  BtTransport::sendCommand(targetMac, cachedStatus.data, cachedStatus.len, 2, 700);
  return true;
}

void sendWaterDone(const uint8_t targetMac[6], const BtMessageId& requestId, uint16_t potMask) {
  BtBodyBuilder done;
  btBodyBegin(done, TYPE_EVENT_WATER_DONE);
  if (!btTlvAppendU16(done, FIELD_POT_MASK, potMask) ||
      !btTlvAppendMessageId(done, FIELD_REQUEST_ID, requestId)) return;
  BtSendResult result = BtTransport::sendCommand(targetMac, done.data, done.len, 2, 700);
  LOG("BT worker water done mask=0x%04x status=%s",
      static_cast<unsigned>(potMask), BtTransport::statusName(result.status));
}
}  // namespace WorkerReports
