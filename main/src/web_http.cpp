#include "web_http.h"

#include "Settings.h"
#include <WebServer.h>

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
