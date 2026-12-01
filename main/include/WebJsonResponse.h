#pragma once

#include <WebServer.h>
#include <type_traits>

// Use WebServer's normal headers and HTTP version negotiation. The response
// writer owns the body framing so it can retry partial socket writes.
class ControllerWebServer : public WebServer {
 public:
  using WebServer::WebServer;

 private:
  friend class WebJsonResponse;
  static constexpr size_t payloadSize = 512;
  static constexpr size_t prefixSize = 5;  // three hex digits and CRLF
  static_assert(payloadSize <= 0xfff, "chunk length must fit three hex digits");
  char jsonBuffer_[prefixSize + payloadSize + 2];  // trailing CRLF for chunks
  bool beginJsonResponse(int status, size_t length, bool& chunked);
  bool writeAll(const char* data, size_t length);
};

// One response at a time on the synchronous web task. finish() flushes the
// final bytes. A failed socket stays failed for the rest of this response.
class WebJsonResponse {
 public:
  WebJsonResponse(ControllerWebServer& server, int status);
  WebJsonResponse(const WebJsonResponse&) = delete;
  WebJsonResponse& operator=(const WebJsonResponse&) = delete;

  void beginObject();
  void endObject();
  void beginArray(const char* key = nullptr);
  void endArray();
  void field(const char* key, const char* value);  // nullptr emits JSON null
  void field(const char* key, bool value);
  template<typename T>
  typename std::enable_if<std::is_integral<T>::value>::type
  field(const char* key, T value) {
    prefix(key);
    const uint64_t bits = static_cast<uint64_t>(value);
    const bool negative = std::is_signed<T>::value && value < 0;
    integer(negative, negative ? uint64_t(0) - bits : bits);
  }

  bool good() const { return good_; }
  void finish();

 private:
  void prefix(const char* key);
  void quoted(const char* value);
  void integer(bool negative, uint64_t magnitude);
  void append(const char* data, size_t length);
  void flush(bool final);

  ControllerWebServer& server_;
  int status_;
  size_t used_ = 0;
  bool good_ = true;
  bool started_ = false;
  bool chunked_ = false;
  bool comma_ = false;
};
