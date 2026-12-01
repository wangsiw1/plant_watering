#include "WebJsonResponse.h"

#include <cstring>

namespace {
constexpr char hex[] = "0123456789abcdef";
}  // namespace

bool ControllerWebServer::writeAll(const char* data, size_t length) {
  while (length) {
    size_t sent = _currentClient.write(reinterpret_cast<const uint8_t*>(data), length);
    if (!sent) return false;
    data += sent;
    length -= sent;
  }
  return true;
}

bool ControllerWebServer::beginJsonResponse(int status, size_t length, bool& chunked) {
  String headers;
  setContentLength(length);
  _prepareHeader(headers, status, "application/json", 0);
  chunked = _chunked;
  _chunked = false;  // WebServer must not append another terminating chunk.
  return writeAll(headers.c_str(), headers.length());
}

WebJsonResponse::WebJsonResponse(ControllerWebServer& server, int status)
    : server_(server), status_(status) {}

void WebJsonResponse::flush(bool final) {
  if (!good_) return;
  if (!started_) {
    started_ = true;
    good_ = server_.beginJsonResponse(status_, final ? used_ : CONTENT_LENGTH_UNKNOWN, chunked_);
    if (!good_) return;
  }
  if (used_) {
    char* buffer = server_.jsonBuffer_;
    char* payload = buffer + server_.prefixSize;
    if (chunked_) {
      // Send framing and payload in the same socket write.
      buffer[0] = hex[used_ >> 8];
      buffer[1] = hex[(used_ >> 4) & 15];
      buffer[2] = hex[used_ & 15];
      memcpy(buffer + 3, "\r\n", 2);
      memcpy(payload + used_, "\r\n", 2);
      good_ = server_.writeAll(buffer, server_.prefixSize + used_ + 2);
    } else {
      good_ = server_.writeAll(payload, used_);
    }
    used_ = 0;
  }
  if (good_ && final && chunked_) good_ = server_.writeAll("0\r\n\r\n", 5);
}

void WebJsonResponse::append(const char* data, size_t length) {
  while (length && good_) {
    if (used_ == server_.payloadSize) {
      flush(false);
      if (!good_) return;
    }
    size_t available = server_.payloadSize - used_;
    size_t count = length < available ? length : available;
    memcpy(server_.jsonBuffer_ + server_.prefixSize + used_, data, count);
    used_ += count;
    data += count;
    length -= count;
  }
}

void WebJsonResponse::quoted(const char* value) {
  append("\"", 1);
  const char* start = value;
  for (const char* p = value; ; ++p) {
    unsigned char c = static_cast<unsigned char>(*p);
    if (c >= 0x20 && c != '"' && c != '\\') continue;
    append(start, p - start);
    if (!c) break;
    if (c < 0x20) {
      char escape[] = {'\\', 'u', '0', '0', hex[c >> 4], hex[c & 15]};
      append(escape, sizeof(escape));
    } else {
      append("\\", 1);
      append(p, 1);
    }
    start = p + 1;
  }
  append("\"", 1);
}

void WebJsonResponse::prefix(const char* key) {
  if (comma_) append(",", 1);
  comma_ = true;
  if (key) {
    quoted(key);
    append(":", 1);
  }
}

void WebJsonResponse::beginObject() {
  prefix(nullptr);
  append("{", 1);
  comma_ = false;
}

void WebJsonResponse::endObject() {
  append("}", 1);
  comma_ = true;
}

void WebJsonResponse::beginArray(const char* key) {
  prefix(key);
  append("[", 1);
  comma_ = false;
}

void WebJsonResponse::endArray() {
  append("]", 1);
  comma_ = true;
}

void WebJsonResponse::field(const char* key, const char* value) {
  prefix(key);
  if (value) quoted(value);
  else append("null", 4);
}

void WebJsonResponse::field(const char* key, bool value) {
  prefix(key);
  if (value) append("true", 4);
  else append("false", 5);
}

void WebJsonResponse::integer(bool negative, uint64_t magnitude) {
  char digits[21];  // 20 decimal digits, with room for a sign
  char* end = digits + sizeof(digits);
  char* pos = end;
  do {
    *--pos = '0' + magnitude % 10;
    magnitude /= 10;
  } while (magnitude);
  if (negative) *--pos = '-';
  append(pos, end - pos);
}

void WebJsonResponse::finish() {
  flush(true);
}
