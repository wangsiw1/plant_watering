#pragma once

#include <ArduinoJson.h>
#include <stdint.h>

class WebServer;
enum class UiLanguage : uint8_t;

void sendJsonResponse(WebServer& server, int statusCode, JsonDocument& doc);
const char* uiLanguageCode(UiLanguage language);
bool isValidWebName(const char* value);
