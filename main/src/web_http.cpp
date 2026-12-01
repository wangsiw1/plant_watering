#include "WebHttp.h"

#include "WebJsonResponse.h"
#include "Settings.h"
#include "Utility.h"
#include <cstdio>
#include <cstring>

namespace {
// Covers a worker edit with both 64-byte name aliases escaped as \uXXXX.
constexpr int maxJsonBodyBytes = 1024;

bool requestError(ControllerWebServer& server, JsonRequestError format,
                  int status, const char* message) {
  if (format == JsonRequestError::Json) {
    WebJsonResponse json(server, status);
    json.beginObject();
    json.field("error", message);
    json.endObject();
    json.finish();
  } else {
    server.send(status, "text/plain", message);
  }
  return false;
}
}  // namespace

bool readJsonObject(ControllerWebServer& server, JsonDocument& doc,
                    std::initializer_list<const char*> fields, JsonRequestError errors) {
  if (server.clientContentLength() > maxJsonBodyBytes)
    return requestError(server, errors, 413, "BODY_TOO_LARGE");
  const String body = server.arg("plain");
  if (body.length() > maxJsonBodyBytes)
    return requestError(server, errors, 413, "BODY_TOO_LARGE");
  if (!body.length() && errors == JsonRequestError::TextWithEmpty)
    return requestError(server, errors, 400, "EMPTY");
  JsonDocument filter;
  for (const char* field : fields) filter[field] = true;
  if (filter.overflowed()) return requestError(server, errors, 500, "JSON_ALLOC_FAILED");
  if (deserializeJson(doc, body, DeserializationOption::Filter(filter)) || !doc.is<JsonObject>())
    return requestError(server, errors, 400, "BAD_JSON");
  return true;
}

void formatWebMac(const uint8_t mac[6], char (&out)[13]) {
  snprintf(out, sizeof(out), "%02X%02X%02X%02X%02X%02X",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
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
