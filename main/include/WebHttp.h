#pragma once

#include <ArduinoJson.h>
#include <initializer_list>
#include <stdint.h>

class ControllerWebServer;
enum class UiLanguage : uint8_t;

enum class JsonRequestError { Text, TextWithEmpty, Json };
bool readJsonObject(ControllerWebServer& server, JsonDocument& doc,
                    std::initializer_list<const char*> fields,
                    JsonRequestError errors = JsonRequestError::Text);
void formatWebMac(const uint8_t mac[6], char (&out)[13]);
const char* uiLanguageCode(UiLanguage language);
bool isValidWebName(const char* value);
