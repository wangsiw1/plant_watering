#include "BluetoothProtocol.h"

#include <cstring>

namespace {
bool findFirstField(const uint8_t* tlvs, size_t tlvsLen, uint8_t type,
                    BT_TLV::TlvFieldView& match, bool& found) {
  found = false;
  size_t offset = 0;
  BT_TLV::TlvFieldView field{};
  while (offset < tlvsLen) {
    if (!BT_TLV::btTlvNext(tlvs, tlvsLen, offset, field)) return false;
    if (!found && field.type == type) {
      match = field;
      found = true;
    }
  }
  return true;
}
}  // namespace

namespace BT_TLV {
void btBodyBegin(BtBodyBuilder& body, uint8_t msgType) {
  body.len = 1;
  body.data[0] = msgType;
}

bool btTlvAppend(BtBodyBuilder& body, uint8_t type, const uint8_t* value, uint8_t len) {
  if (body.len + 2u + len > MAX_BODY_SIZE) return false;
  body.data[body.len++] = type;
  body.data[body.len++] = len;
  if (len) {
    memcpy(body.data + body.len, value, len);
    body.len += len;
  }
  return true;
}

bool btTlvAppendU8(BtBodyBuilder& body, uint8_t type, uint8_t value) {
  return btTlvAppend(body, type, &value, 1);
}

bool btTlvAppendU16(BtBodyBuilder& body, uint8_t type, uint16_t value) {
  uint8_t raw[2] = {static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)};
  return btTlvAppend(body, type, raw, sizeof(raw));
}

bool btTlvAppendU32(BtBodyBuilder& body, uint8_t type, uint32_t value) {
  uint8_t raw[4] = {
    static_cast<uint8_t>(value >> 24), static_cast<uint8_t>(value >> 16),
    static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value)
  };
  return btTlvAppend(body, type, raw, sizeof(raw));
}

bool btTlvAppendMessageId(BtBodyBuilder& body, uint8_t type, const BtMessageId& id) {
  uint8_t bytes[12];
  for (size_t i = 0; i < 8; ++i) {
    bytes[i] = static_cast<uint8_t>(id.sessionId >> (56 - i * 8));
  }
  for (size_t i = 0; i < 4; ++i) {
    bytes[8 + i] = static_cast<uint8_t>(id.sequence >> (24 - i * 8));
  }
  return btTlvAppend(body, type, bytes, sizeof(bytes));
}

bool btTlvReadOptionalMessageId(const uint8_t* tlvs, size_t tlvsLen, uint8_t type,
                                BtMessageId& out) {
  TlvFieldView field{};
  bool found = false;
  out = {};
  if (!findFirstField(tlvs, tlvsLen, type, field, found)) return false;
  if (!found) return true;
  if (field.len != 12) return false;
  for (size_t i = 0; i < 8; ++i) out.sessionId = (out.sessionId << 8) | field.value[i];
  for (size_t i = 8; i < 12; ++i) out.sequence = (out.sequence << 8) | field.value[i];
  return out.sessionId && out.sequence;
}

bool btTlvNext(const uint8_t* tlvs, size_t tlvsLen, size_t& offset,
               TlvFieldView& field) {
  if (!tlvs || offset + 2 > tlvsLen) return false;
  uint8_t len = tlvs[offset + 1];
  if (offset + 2u + len > tlvsLen) return false;
  field.type = tlvs[offset];
  field.len = len;
  field.value = tlvs + offset + 2;
  offset += 2u + len;
  return true;
}

bool btTlvReadRequiredU8(const uint8_t* tlvs, size_t len, uint8_t type, uint8_t& out) {
  TlvFieldView field{};
  bool found = false;
  if (!findFirstField(tlvs, len, type, field, found) || !found || field.len != 1) return false;
  out = field.value[0];
  return true;
}

bool btTlvReadRequiredU16(const uint8_t* tlvs, size_t len, uint8_t type, uint16_t& out) {
  TlvFieldView field{};
  bool found = false;
  if (!findFirstField(tlvs, len, type, field, found) || !found || field.len != 2) return false;
  out = (static_cast<uint16_t>(field.value[0]) << 8) | field.value[1];
  return true;
}

bool btTlvReadRequiredU32(const uint8_t* tlvs, size_t len, uint8_t type, uint32_t& out) {
  TlvFieldView field{};
  bool found = false;
  if (!findFirstField(tlvs, len, type, field, found) || !found || field.len != 4) return false;
  out = (static_cast<uint32_t>(field.value[0]) << 24) |
        (static_cast<uint32_t>(field.value[1]) << 16) |
        (static_cast<uint32_t>(field.value[2]) << 8) | field.value[3];
  return true;
}

bool btTlvReadOptionalU32(const uint8_t* tlvs, size_t len, uint8_t type,
                          uint32_t& out, bool& found) {
  TlvFieldView field{};
  if (!findFirstField(tlvs, len, type, field, found)) return false;
  if (!found) {
    out = 0;
    return true;
  }
  if (field.len != 4) return false;
  out = (static_cast<uint32_t>(field.value[0]) << 24) |
        (static_cast<uint32_t>(field.value[1]) << 16) |
        (static_cast<uint32_t>(field.value[2]) << 8) | field.value[3];
  return true;
}

bool btTlvReadRequiredBytes(const uint8_t* tlvs, size_t len, uint8_t type,
                            const uint8_t*& out, uint8_t& outLen) {
  TlvFieldView field{};
  bool found = false;
  if (!findFirstField(tlvs, len, type, field, found) || !found) return false;
  out = field.value;
  outLen = field.len;
  return true;
}

bool btTlvReadRequiredU16Array(const uint8_t* tlvs, size_t len, uint8_t type,
                               uint16_t* out, size_t maxCount, size_t& outCount) {
  const uint8_t* bytes = nullptr;
  uint8_t bytesLen = 0;
  outCount = 0;
  if (!btTlvReadRequiredBytes(tlvs, len, type, bytes, bytesLen) || bytesLen % 2 != 0) {
    return false;
  }
  outCount = bytesLen / 2;
  if (outCount > maxCount) return false;
  for (size_t i = 0; i < outCount; ++i) {
    out[i] = (static_cast<uint16_t>(bytes[i * 2]) << 8) | bytes[i * 2 + 1];
  }
  return true;
}
}  // namespace BT_TLV
