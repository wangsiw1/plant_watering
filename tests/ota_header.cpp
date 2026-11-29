#include <unity.h>
#include <array>
#include "FirmwarePackage.h"

namespace {
using namespace FirmwarePackage;
// PWOTA001, format 1, little-endian 64-byte header, v0x1234, 256-byte image.
const std::array<uint8_t, HEADER_SIZE> mainHeader{
  'P','W','O','T','A','0','0','1', 1,0, 64,0, 1,1, 2,0, 0x34,0x12,0,0, 0,1,0,0,
  0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
};

void validPackageFitsSlotExactly() {
  Header header{};
  TEST_ASSERT_TRUE(parseMainHeader(mainHeader.data(), mainHeader.size(), 256, header) == ParseError::NONE);
  TEST_ASSERT_EQUAL_UINT32(0x1234, header.firmwareVersion);
  TEST_ASSERT_EQUAL_UINT32(256, header.imageSize);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(mainHeader.data() + 24, header.imageSha256, 32);
  TEST_ASSERT_TRUE(parseMainHeader(mainHeader.data(), mainHeader.size(), 255, header) == ParseError::BAD_IMAGE_SIZE);
}

void headerRejectionReportsTheInvalidField() {
  struct InvalidField { size_t offset; uint8_t value; ParseError error; };
  const InvalidField invalid[] = {
    {0, 'Q', ParseError::BAD_MAGIC}, {8, 2, ParseError::BAD_FORMAT},
    {10, 63, ParseError::BAD_HEADER_SIZE}, {12, ROLE_WORKER, ParseError::BAD_ROLE},
    {13, 2, ParseError::BAD_CHIP}, {14, 1, ParseError::BAD_HARDWARE},
    {21, 0, ParseError::BAD_IMAGE_SIZE}, {63, 1, ParseError::BAD_RESERVED}
  };
  Header header{};
  for (const auto& field : invalid) {
    auto bytes = mainHeader;
    bytes[field.offset] = field.value;
    TEST_ASSERT_TRUE(parseMainHeader(bytes.data(), bytes.size(), 256, header) == field.error);
  }
  auto bytes = mainHeader;
  bytes[16] = bytes[17] = 0;
  TEST_ASSERT_TRUE(parseMainHeader(bytes.data(), bytes.size(), 256, header) == ParseError::BAD_VERSION);
  TEST_ASSERT_TRUE(parseMainHeader(bytes.data(), 63, 256, header) == ParseError::BAD_LENGTH);
}

void stagedWorkerPackagePreservesRemoteHardwareTarget() {
  auto bytes = mainHeader;
  Header header{};
  TEST_ASSERT_TRUE(parseWorkerHeader(bytes.data(), bytes.size(), 256, header) == ParseError::BAD_ROLE);
  bytes[12] = ROLE_WORKER;
  bytes[14] = 202;
  TEST_ASSERT_TRUE(parseWorkerHeader(bytes.data(), bytes.size(), 256, header) == ParseError::NONE);
  TEST_ASSERT_EQUAL_UINT16(202, header.hardwareTarget);
}
}  // namespace

void setup() {
  UNITY_BEGIN();
  RUN_TEST(validPackageFitsSlotExactly);
  RUN_TEST(headerRejectionReportsTheInvalidField);
  RUN_TEST(stagedWorkerPackagePreservesRemoteHardwareTarget);
  UNITY_END();
}
