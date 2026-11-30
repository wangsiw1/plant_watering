#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace fs {
class File {
 public:
  using Bytes = std::vector<uint8_t>;
  File() = default;
  explicit File(std::shared_ptr<Bytes> bytes) : bytes_(bytes) {}

  explicit operator bool() const { return bool(bytes_); }
  void close() { bytes_.reset(); }
  size_t read(uint8_t* out, size_t len) {
    len = std::min(len, bytes_->size() - offset_);
    if (len) memcpy(out, bytes_->data() + offset_, len);
    offset_ += len;
    return len;
  }
  size_t write(const uint8_t* data, size_t len) {
    bytes_->insert(bytes_->end(), data, data + len);
    return len;
  }

 private:
  std::shared_ptr<Bytes> bytes_;
  size_t offset_ = 0;
};
}  // namespace fs
