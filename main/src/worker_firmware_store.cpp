#include "WorkerFirmwareStore.h"

#include <LittleFS.h>
#include <algorithm>
#include <cstring>
#include <mbedtls/md.h>

namespace WorkerFirmwareStore {
namespace {
constexpr char PACKAGE_PATH[] = "/worker_fw.ota";
constexpr char TEMP_PATH[] = "/worker_fw.tmp";
constexpr uint32_t WORKER_OTA_SLOT_SIZE = 0x140000;
bool mounted = false;

struct Upload {
  fs::File file;
  size_t capacity = 0;
  uint8_t headerBytes[FirmwarePackage::HEADER_SIZE]{};
  UploadProgress progress{};
  mbedtls_md_context_t sha256{};

  const char* write(const uint8_t* data, size_t len) {
    if (!file || !data || !len) return "worker_package_write_failed";
    if (len > FirmwarePackage::HEADER_SIZE + WORKER_OTA_SLOT_SIZE - progress.receivedBytes) {
      return "worker_package_size_mismatch";
    }
    if (file.write(data, len) != len) return "worker_package_write_failed";
    size_t previous = progress.receivedBytes;
    progress.receivedBytes += len;
    if (previous < sizeof(headerBytes)) {
      size_t take = std::min(len, sizeof(headerBytes) - previous);
      memcpy(headerBytes + previous, data, take);
      if (previous + take < sizeof(headerBytes)) return nullptr;
      FirmwarePackage::Header header{};
      auto error = FirmwarePackage::parseWorkerHeader(
          headerBytes, sizeof(headerBytes), WORKER_OTA_SLOT_SIZE, header);
      if (error != FirmwarePackage::ParseError::NONE) return FirmwarePackage::parseErrorName(error);
      if (sizeof(headerBytes) + header.imageSize > capacity) {
        return "worker_package_too_large_for_storage";
      }
      progress.header = header;
      data += take;
      len -= take;
    }
    if (progress.receivedBytes > sizeof(headerBytes) + progress.header.imageSize) {
      return "worker_package_size_mismatch";
    }
    if (len && mbedtls_md_update(&sha256, data, len) != 0) return "worker_package_hash_failed";
    return nullptr;
  }

  const char* verify() {
    if (!file || !progress.header.imageSize ||
        progress.receivedBytes != sizeof(headerBytes) + progress.header.imageSize) {
      return "worker_package_size_mismatch";
    }
    uint8_t digest[32];
    if (mbedtls_md_finish(&sha256, digest) != 0) return "worker_package_hash_failed";
    return memcmp(digest, progress.header.imageSha256, sizeof(digest)) == 0
               ? nullptr : "worker_package_sha256_mismatch";
  }

  void reset() {
    file.close();
    mbedtls_md_free(&sha256);
    progress = {};
  }
};
Upload upload;
}  // namespace

bool Reader::open() {
  remaining_ = 0;
  header_ = {};
  file_ = LittleFS.open(PACKAGE_PATH, FILE_READ);
  if (!file_ || file_.read(headerBytes_, sizeof(headerBytes_)) != sizeof(headerBytes_) ||
      FirmwarePackage::parseWorkerHeader(headerBytes_, sizeof(headerBytes_), WORKER_OTA_SLOT_SIZE,
                                         header_) != FirmwarePackage::ParseError::NONE) {
    file_.close();
    return false;
  }
  remaining_ = header_.imageSize;
  return true;
}

bool Reader::readImage(uint8_t* out, size_t len) {
  if (!file_ || !out || len > remaining_) return false;
  if (file_.read(out, len) != len) {
    file_.close();
    return false;
  }
  remaining_ -= len;
  return true;
}

MountResult mount(FirmwarePackage::Header& storedHeader) {
  mounted = LittleFS.begin(true);
  if (!mounted) return MountResult::Unavailable;
  if (!LittleFS.exists(PACKAGE_PATH)) return MountResult::Empty;
  Reader reader;
  if (!reader.open()) {
    LittleFS.remove(PACKAGE_PATH);
    return MountResult::InvalidPackage;
  }
  storedHeader = reader.header();
  return MountResult::Stored;
}

const char* checkStoredPackage() {
  if (!mounted) return "Worker firmware storage unavailable";
  return LittleFS.exists(PACKAGE_PATH) ? nullptr : "No worker firmware uploaded";
}

void abortUpload() {
  upload.reset();
  if (mounted) LittleFS.remove(TEMP_PATH);
}

const char* beginUpload() {
  if (!mounted) return "Worker firmware storage unavailable";
  // Reclaim the previous package's space before measuring upload capacity.
  abortUpload();
  LittleFS.remove(PACKAGE_PATH);
  if (LittleFS.exists(TEMP_PATH) || LittleFS.exists(PACKAGE_PATH)) {
    return "Worker firmware storage cleanup failed";
  }
  const size_t total = LittleFS.totalBytes();
  const size_t used = LittleFS.usedBytes();
  upload.capacity = total >= used ? total - used : 0;
  upload.file = LittleFS.open(TEMP_PATH, FILE_WRITE);
  if (!upload.file) return "Worker firmware storage open failed";
  mbedtls_md_init(&upload.sha256);
  const auto* sha256 = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
  if (mbedtls_md_setup(&upload.sha256, sha256, 0) != 0 || mbedtls_md_starts(&upload.sha256) != 0) {
    abortUpload();
    return "worker_package_hash_start_failed";
  }
  return nullptr;
}

const char* append(const uint8_t* data, size_t len, UploadProgress& progress) {
  const char* error = upload.write(data, len);
  progress = upload.progress;
  if (error) abortUpload();
  return error;
}

const char* finishUpload() {
  const char* error = upload.verify();
  upload.reset();
  if (!error && !LittleFS.rename(TEMP_PATH, PACKAGE_PATH)) error = "worker_package_store_failed";
  if (error && mounted) LittleFS.remove(TEMP_PATH);
  return error;
}
}  // namespace WorkerFirmwareStore
