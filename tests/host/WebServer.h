#pragma once

#include "Arduino.h"
#include <functional>
#include <map>
#include <cstdlib>
#include <utility>

enum HTTPMethod { HTTP_GET, HTTP_POST };
enum HTTPUploadStatus { UPLOAD_FILE_START, UPLOAD_FILE_WRITE, UPLOAD_FILE_END, UPLOAD_FILE_ABORTED };
struct HTTPUpload {
  HTTPUploadStatus status;
  const uint8_t* buf;
  size_t currentSize;
};

constexpr size_t CONTENT_LENGTH_UNKNOWN = SIZE_MAX;

struct TestSocket {
  String bytes;
  size_t maxWrite = SIZE_MAX;
  size_t remaining = SIZE_MAX;
  size_t largestWrite = 0;
  int failedWrites = 0;
  std::function<void()> afterFirstWrite;
};

struct WiFiClient {
  TestSocket& socket;
  size_t write(const uint8_t* data, size_t len) {
    socket.largestWrite = std::max(socket.largestWrite, len);
    size_t count = std::min({len, socket.maxWrite, socket.remaining});
    if (!count) ++socket.failedWrites;
    socket.bytes.append(reinterpret_cast<const char*>(data), count);
    socket.remaining -= count;
    if (socket.afterFirstWrite) {
      auto callback = std::move(socket.afterFirstWrite);
      callback();
    }
    return count;
  }
};

// Dispatch the same registered handlers that WebServer invokes on the device.
class WebServer {
  using Handler = std::function<void()>;
  struct Route { Handler complete, chunk; };
  std::map<std::pair<HTTPMethod, std::string>, Route> routes;
  Route* current = nullptr;
  HTTPMethod requestMethod = HTTP_GET;
  String requestBody;
  HTTPUpload currentUpload{};
  String expectedHeaders;

  bool decodeResponse() {
    const String& bytes = socket.bytes;
    if (bytes.compare(0, expectedHeaders.size(), expectedHeaders) != 0) return false;
    size_t pos = expectedHeaders.size();
    if (!chunkedResponse) {
      response.append(bytes.data() + pos, bytes.size() - pos);
      return contentLength == CONTENT_LENGTH_UNKNOWN || response.size() == contentLength;
    }
    while (pos < bytes.size()) {
      char* end = nullptr;
      const char* start = bytes.c_str() + pos;
      size_t length = std::strtoul(start, &end, 16);
      if (end == start || strncmp(end, "\r\n", 2) != 0) return false;
      pos = end - bytes.c_str() + 2;
      if (length > bytes.size() - pos || bytes.compare(pos + length, 2, "\r\n") != 0)
        return false;
      response.append(bytes.data() + pos, length);
      pos += length + 2;
      if (!length) return pos == bytes.size();
    }
    return false;
  }

 protected:
  WiFiClient _currentClient{socket};
  bool _chunked = false;
  void _prepareHeader(String& headers, int code, const char* type, size_t) {
    status = code;
    contentType = type;
    _chunked = chunkedResponse = http11 && contentLength == CONTENT_LENGTH_UNKNOWN;
    expectedHeaders = http11 ? "HTTP/1.1 " : "HTTP/1.0 ";
    expectedHeaders += std::to_string(code) + "\r\nContent-Type: " + type + "\r\n";
    if (_chunked) expectedHeaders += "Transfer-Encoding: chunked\r\n";
    if (contentLength != CONTENT_LENGTH_UNKNOWN)
      expectedHeaders += "Content-Length: " + std::to_string(contentLength) + "\r\n";
    expectedHeaders += "Connection: close\r\n\r\n";
    headers = expectedHeaders;
  }

 public:
  TestSocket socket;
  bool http11 = true;
  bool chunkedResponse = false;
  bool completeFraming = false;
  int status = 0;
  size_t contentLength = 0;
  String contentType, response;

  void on(const char* path, HTTPMethod method, Handler complete, Handler chunk = {}) {
    routes[{method, path}] = {complete, chunk};
  }
  void beginRequest(HTTPMethod method, const char* path, const char* body = "") {
    current = &routes.at({method, path});
    requestMethod = method;
    requestBody = body;
    status = 0;
    contentLength = 0;
    expectedHeaders.clear();
    socket = {};
    _chunked = chunkedResponse = completeFraming = false;
    http11 = true;
    response.clear();
    contentType.clear();
  }
  void chunk(HTTPUploadStatus event, const uint8_t* data = nullptr, size_t size = 0) {
    currentUpload = {event, data, size};
    current->chunk();
  }
  void complete() {
    current->complete();
    if (_chunked) socket.bytes += "0\r\n\r\n";  // WebServer::_finalizeResponse
    if (!expectedHeaders.empty()) completeFraming = decodeResponse();
  }

  HTTPUpload& upload() { return currentUpload; }
  HTTPMethod method() const { return requestMethod; }
  WiFiClient client() { return _currentClient; }
  int clientContentLength() const { return static_cast<int>(requestBody.size()); }
  void setContentLength(size_t len) { contentLength = len; }
  String arg(const char* name) const { return strcmp(name, "plain") == 0 ? requestBody : String(); }
  void send(int code, const char* type = "", const String& body = "") {
    status = code;
    contentType = type;
    response = body;
  }
};
