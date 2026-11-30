#include "BluetoothProtocol.h"
#include <unity.h>

namespace {
// Existing water command for pots 0 and 2, for two and three seconds.
const uint8_t waterPacket[] = {
    0xff, 0xff, 1, 2, 3, 4, 5, 6,
    1, 2, 3, 4, 5, 6, 7, 8, 0x11, 0x22, 0x33, 0x44,
#if USE_BT_CRYPTO
    // AES-GCM ciphertext followed by the 16-byte authentication tag.
    0x5a, 0x5d, 0xa2, 0x55, 0xd5, 0xc6, 0xc3, 0xf0, 0xf7, 0x8e, 0xa2,
    0xb8, 0x4b, 0x44, 0xbf, 0x02, 0xa2, 0x87, 0xfa, 0xc9, 0x60, 0xb5,
    0x04, 0x46, 0xd6, 0x90, 0x72
#else
    0x32, 0x05, 2, 0, 5, 0x06, 4, 0, 2, 0, 3
#endif
};

void encodeWaterCommand() {
  BT_TLV::BtBodyBuilder body;
  BT_TLV::btBodyBegin(body, BT_TLV::TYPE_CMD_WATER);
  TEST_ASSERT_TRUE(BT_TLV::btTlvAppendU16(body, BT_TLV::FIELD_POT_MASK, 5));
  const uint8_t durations[] = {0, 2, 0, 3};
  TEST_ASSERT_TRUE(BT_TLV::btTlvAppend(body, BT_TLV::FIELD_DURATION_LIST,
                                       durations, sizeof(durations)));
  const uint8_t mac[] = {1, 2, 3, 4, 5, 6};
  uint8_t packet[BT_TLV::MAX_PACKET_SIZE];
  size_t size = BT_TLV::encodePacket(mac, {0x0102030405060708ULL, 0x11223344},
                                    body.data, body.len, packet);
  TEST_ASSERT_EQUAL_UINT(sizeof(waterPacket), size);
  TEST_ASSERT_EQUAL_HEX8_ARRAY(waterPacket, packet, size);
}

void decodeWaterCommand() {
  uint8_t mac[6];
  BtMessageId id{};
  uint8_t payload[BT_TLV::MAX_BODY_SIZE];
  size_t size;
  TEST_ASSERT_TRUE(BT_TLV::decodePacket(waterPacket + 2, sizeof(waterPacket) - 2,
                                       mac, id, payload, size));
  TEST_ASSERT_EQUAL_HEX8_ARRAY(waterPacket + 2, mac, sizeof(mac));
  TEST_ASSERT_EQUAL_HEX64(0x0102030405060708ULL, id.sessionId);
  TEST_ASSERT_EQUAL_HEX32(0x11223344, id.sequence);
  TEST_ASSERT_EQUAL_UINT8(BT_TLV::TYPE_CMD_WATER, payload[0]);
  uint16_t mask;
  TEST_ASSERT_TRUE(BT_TLV::btTlvReadRequiredU16(payload + 1, size - 1,
                                               BT_TLV::FIELD_POT_MASK, mask));
  TEST_ASSERT_EQUAL_UINT16(5, mask);
  uint16_t durations[2];
  size_t count;
  TEST_ASSERT_TRUE(BT_TLV::btTlvReadRequiredU16Array(payload + 1, size - 1,
      BT_TLV::FIELD_DURATION_LIST, durations, 2, count));
  TEST_ASSERT_EQUAL_UINT(2, count);
  TEST_ASSERT_EQUAL_UINT16(2, durations[0]);
  TEST_ASSERT_EQUAL_UINT16(3, durations[1]);
}
}  // namespace

void setup() {
  UNITY_BEGIN();
  RUN_TEST(encodeWaterCommand);
  RUN_TEST(decodeWaterCommand);
  UNITY_END();
}
