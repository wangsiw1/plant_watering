#pragma once

#include "BluetoothProtocol.h"
#include "BluetoothTransmitGuard.h"
#include <NimBLEDevice.h>

enum class BtSendStatus : uint8_t {
  INVALID,
  QUEUE_FULL,
  TRANSMIT_FAILED,
  SENT,
  ACKED
};

struct BtSendResult {
  BtSendStatus status;
  BtMessageId messageId;
  bool transmissionStarted;
  int64_t lastStartedUs;
  uint8_t ackMac[6];
};

using BtBeforeTransmitCb = void(*)(const BtMessageId& messageId, void* context);

namespace BtTransport {
  using AdvertHandler = void(*)(const uint8_t* data, size_t len,
                                const NimBLEAdvertisedDevice* adv);

  const char* statusName(BtSendStatus status);
  bool initSender();
  bool getSenderStackHighWaterMark(UBaseType_t& outBytes);
  void setAdvertHandler(AdvertHandler handler);
  void installScanCallbacks();

  BtSendResult sendCommand(const uint8_t targetMac[6],
                           const uint8_t* payload, size_t len,
                           int retries, uint32_t ackTimeoutMs,
                           BtBeforeTransmitCb beforeTransmit = nullptr,
                           void* context = nullptr, const BtTransmitGuard* guard = nullptr);
  bool queueAck(const uint8_t targetMac[6], const BtMessageId& messageId);
  BtSendResult sendAckAndWait(const uint8_t targetMac[6], const BtMessageId& messageId);
  void markAck(const uint8_t sourceMac[6], const BtMessageId& messageId,
               uint8_t requestType = 0);
  bool startScan();
  void serviceScan();

  size_t makeEventPacket(const uint8_t targetMac[6], const BT_TLV::BtBodyBuilder& body,
                         uint8_t* out);
  void getSourceMac(const NimBLEAdvertisedDevice* adv, uint8_t outMac[6]);
}
