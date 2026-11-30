#pragma once

#include "BluetoothMessageId.h"
#include <stddef.h>

namespace BT_TLV {
  constexpr size_t MAX_BODY_SIZE = 64;
  constexpr size_t PACKET_HEADER_SIZE = 18;
  constexpr size_t GCM_TAG_SIZE = 16;
  constexpr size_t MAX_PACKET_SIZE = 2 + PACKET_HEADER_SIZE + MAX_BODY_SIZE + GCM_TAG_SIZE;

  constexpr uint8_t TYPE_ACK = 0x20;
  constexpr uint8_t TYPE_CMD_PROBE = 0x30;
  constexpr uint8_t TYPE_CMD_SLEEP = 0x31;
  constexpr uint8_t TYPE_CMD_WATER = 0x32;
  constexpr uint8_t TYPE_CMD_OTA_PREPARE = 0x33;
  constexpr uint8_t TYPE_STATUS = 0x40;
  constexpr uint8_t TYPE_CONFIG = 0x41;
  constexpr uint8_t TYPE_EVENT_WATER_DONE = 0x42;
  constexpr uint8_t TYPE_EVENT_OTA_READY = 0x43;

  constexpr uint8_t FIELD_BATT = 0x01;
  constexpr uint8_t FIELD_POT_COUNT = 0x02;
  constexpr uint8_t FIELD_SOIL_LIST = 0x03;
  constexpr uint8_t FIELD_SLEEP_SEC = 0x04;
  constexpr uint8_t FIELD_POT_MASK = 0x05;
  constexpr uint8_t FIELD_DURATION_LIST = 0x06;
  constexpr uint8_t FIELD_FW_VERSION = 0x07;
  constexpr uint8_t FIELD_REQUEST_ID = 0x08;

  struct TlvFieldView {
    uint8_t type;
    uint8_t len;
    const uint8_t* value;
  };

  struct BtBodyBuilder {
    uint8_t data[MAX_BODY_SIZE];
    size_t len;
  };

  void btBodyBegin(BtBodyBuilder& body, uint8_t msgType);
  bool btTlvAppend(BtBodyBuilder& body, uint8_t type, const uint8_t* value, uint8_t len);
  bool btTlvAppendU8(BtBodyBuilder& body, uint8_t type, uint8_t value);
  bool btTlvAppendU16(BtBodyBuilder& body, uint8_t type, uint16_t value);
  bool btTlvAppendU32(BtBodyBuilder& body, uint8_t type, uint32_t value);
  bool btTlvAppendMessageId(BtBodyBuilder& body, uint8_t type, const BtMessageId& id);
  bool btTlvReadOptionalMessageId(const uint8_t* tlvs, size_t tlvsLen, uint8_t type,
                                  BtMessageId& out);
  bool btTlvNext(const uint8_t* tlvs, size_t tlvsLen, size_t& offset, TlvFieldView& field);
  bool btTlvReadRequiredU8(const uint8_t* tlvs, size_t tlvsLen, uint8_t type, uint8_t& out);
  bool btTlvReadRequiredU16(const uint8_t* tlvs, size_t tlvsLen, uint8_t type, uint16_t& out);
  bool btTlvReadRequiredU32(const uint8_t* tlvs, size_t tlvsLen, uint8_t type, uint32_t& out);
  bool btTlvReadOptionalU32(const uint8_t* tlvs, size_t tlvsLen, uint8_t type,
                            uint32_t& out, bool& found);
  bool btTlvReadRequiredBytes(const uint8_t* tlvs, size_t tlvsLen, uint8_t type,
                              const uint8_t*& out, uint8_t& outLen);
  bool btTlvReadRequiredU16Array(const uint8_t* tlvs, size_t tlvsLen, uint8_t type,
                                 uint16_t* out, size_t maxCount, size_t& outCount);

  constexpr uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

  // The encoder includes the two manufacturer bytes. The scanner strips them before decoding.
  size_t encodePacket(const uint8_t targetMac[6], const BtMessageId& messageId,
                      const uint8_t* payload, size_t payloadLen, uint8_t* out);
  bool decodePacket(const uint8_t* data, size_t len, uint8_t targetMac[6],
                    BtMessageId& messageId, uint8_t (&payload)[MAX_BODY_SIZE], size_t& payloadLen);
}
