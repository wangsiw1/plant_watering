#include "BluetoothProtocol.h"
#include "BluetoothCrypto.h"

#include <cstring>

#ifndef USE_BT_CRYPTO
#define USE_BT_CRYPTO 1
#endif

namespace BT_TLV {
size_t encodePacket(const uint8_t targetMac[6], const BtMessageId& messageId,
                    const uint8_t* payload, size_t payloadLen, uint8_t* out) {
  if (!targetMac || !payload || !out || payloadLen == 0 ||
      payloadLen > MAX_BODY_SIZE) {
    return 0;
  }
  size_t pos = 0;
  out[pos++] = 0xFF;
  out[pos++] = 0xFF;
  memcpy(out + pos, targetMac, 6);
  pos += 6;
  for (int i = 0; i < 8; ++i) {
    out[pos++] = static_cast<uint8_t>(messageId.sessionId >> (56 - i * 8));
  }
  out[pos++] = static_cast<uint8_t>(messageId.sequence >> 24);
  out[pos++] = static_cast<uint8_t>(messageId.sequence >> 16);
  out[pos++] = static_cast<uint8_t>(messageId.sequence >> 8);
  out[pos++] = static_cast<uint8_t>(messageId.sequence);

#if USE_BT_CRYPTO
  size_t encryptedLen = 0;
  if (!btEncryptPayload(payload, payloadLen, targetMac, messageId,
                        out + pos, encryptedLen)) {
    return 0;
  }
  pos += encryptedLen;
#else
  memcpy(out + pos, payload, payloadLen);
  pos += payloadLen;
#endif
  return pos;
}

bool decodePacket(const uint8_t* data, size_t len, uint8_t targetMac[6],
                  BtMessageId& messageId, uint8_t (&payload)[MAX_BODY_SIZE], size_t& payloadLen) {
  constexpr size_t overhead = PACKET_HEADER_SIZE + (USE_BT_CRYPTO ? GCM_TAG_SIZE : 0);
  if (!data || len <= overhead || len > overhead + MAX_BODY_SIZE) return false;
  memcpy(targetMac, data, 6);
  messageId.sessionId = 0;
  for (int i = 0; i < 8; ++i) {
    messageId.sessionId = (messageId.sessionId << 8) | data[6 + i];
  }
  messageId.sequence = (static_cast<uint32_t>(data[14]) << 24) |
                       (static_cast<uint32_t>(data[15]) << 16) |
                       (static_cast<uint32_t>(data[16]) << 8) | data[17];

  const uint8_t* encoded = data + PACKET_HEADER_SIZE;
  size_t encodedLen = len - PACKET_HEADER_SIZE;
#if USE_BT_CRYPTO
  return btDecryptPayload(encoded, encodedLen, targetMac, messageId, payload, payloadLen);
#else
  memcpy(payload, encoded, encodedLen);
  payloadLen = encodedLen;
  return true;
#endif
}
}  // namespace BT_TLV
