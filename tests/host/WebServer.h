#pragma once

#include "Arduino.h"
#include <functional>
#include <map>
#include <utility>

enum HTTPMethod { HTTP_GET, HTTP_POST };
enum HTTPUploadStatus { UPLOAD_FILE_START, UPLOAD_FILE_WRITE, UPLOAD_FILE_END, UPLOAD_FILE_ABORTED };
struct HTTPUpload {
  HTTPUploadStatus status;
  const uint8_t* buf;
  size_t currentSize;
};

struct WiFiClient {
  String& body;
  size_t write(const uint8_t* data, size_t len) {
    body.append(reinterpret_cast<const char*>(data), len);
    return len;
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

 public:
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
    response.clear();
    contentType.clear();
  }
  void chunk(HTTPUploadStatus event, const uint8_t* data = nullptr, size_t size = 0) {
    currentUpload = {event, data, size};
    current->chunk();
  }
  void complete() { current->complete(); }

  HTTPUpload& upload() { return currentUpload; }
  HTTPMethod method() const { return requestMethod; }
  WiFiClient client() { return {response}; }
  void setContentLength(size_t len) { contentLength = len; }
  String arg(const char* name) const { return strcmp(name, "plain") == 0 ? requestBody : String(); }
  void send(int code, const char* type = "", const String& body = "") {
    status = code;
    contentType = type;
    response = body;
  }
};
