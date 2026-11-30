#pragma once

#include "WebServer.h"

class WriteBufferingStream {
  WiFiClient& client;
  std::string pending;

 public:
  WriteBufferingStream(WiFiClient& client, size_t) : client(client) {}
  size_t write(const uint8_t* data, size_t len) {
    pending.append(reinterpret_cast<const char*>(data), len);
    return len;
  }
  size_t write(uint8_t byte) { return write(&byte, 1); }
  void flush() {
    client.write(reinterpret_cast<const uint8_t*>(pending.data()), pending.size());
    pending.clear();
  }
};
