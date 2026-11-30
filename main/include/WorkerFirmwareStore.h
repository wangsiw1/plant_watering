#pragma once

#include "FirmwarePackage.h"
#include <FS.h>

namespace WorkerFirmwareStore {

enum class MountResult { Unavailable, Empty, Stored, InvalidPackage };
MountResult mount(FirmwarePackage::Header& storedHeader);

struct UploadProgress {
  uint32_t receivedBytes;
  FirmwarePackage::Header header;
};

// The OTA manager owns the single upload or deployment in progress.
// Operations return nullptr on success, or a status message with static lifetime.
const char* beginUpload();
const char* append(const uint8_t* data, size_t len, UploadProgress& progress);
const char* finishUpload();
void abortUpload();
const char* checkStoredPackage();

// Opening reads the wire header and positions the file at the first image byte.
// A reader owns one file for the duration of a deployment.
class Reader {
 public:
  Reader() = default;
  Reader(const Reader&) = delete;
  Reader& operator=(const Reader&) = delete;

  bool open();
  const FirmwarePackage::Header& header() const { return header_; }
  const uint8_t* headerBytes() const { return headerBytes_; }
  bool readImage(uint8_t* out, size_t len);

 private:
  fs::File file_;
  uint8_t headerBytes_[FirmwarePackage::HEADER_SIZE]{};
  FirmwarePackage::Header header_{};
  size_t remaining_ = 0;
};

}  // namespace WorkerFirmwareStore
