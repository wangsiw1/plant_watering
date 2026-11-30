#include "web_http.h"

#include "Settings.h"
#include "Utility.h"
#include <WebServer.h>
#include <cstring>

void sendJsonResponse(WebServer& server, int statusCode, JsonDocument& doc) {
  static String sJsonResponse;
  size_t length = measureJson(doc);
  sJsonResponse.clear();
  if (!sJsonResponse.reserve(length)) {
    server.send(500, "text/plain", "JSON_ALLOC_FAILED");
    return;
  }
  serializeJson(doc, sJsonResponse);
  server.send(statusCode, "application/json", sJsonResponse);
}

const char* uiLanguageCode(UiLanguage language) {
  return language == UiLanguage::SIMPLIFIED_CHINESE ? "zh-CN" : "en";
}

bool isValidWebName(const char* value) {
  if (!value) return false;
  char checked[UTF8_NAME_STORAGE_BYTES];
  copyUtf8Truncated(value, checked, sizeof(checked));
  if (strcmp(value, checked) != 0) return false;
  for (const unsigned char* p = reinterpret_cast<const unsigned char*>(value);
       *p; ++p) {
    if (*p < 0x20 || *p == 0x7f) return false;
    if (*p == 0xc2 && p[1] >= 0x80 && p[1] <= 0x9f) return false;
  }
  return true;
}
