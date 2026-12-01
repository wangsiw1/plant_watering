#include "WebJsonResponse.h"
#include <ArduinoJson.h>
#include <unity.h>

namespace {
ControllerWebServer server;
String value;

void sendString() {
  WebJsonResponse json(server, 200);
  json.beginObject();
  json.field("s", value.c_str());
  json.endObject();
  json.finish();
}

void bufferBoundaryUsesTheCorrectFraming() {
  for (size_t size : {511, 512, 513, 1024}) {
    value.assign(size - 8, 'a');  // {"s":""} takes eight bytes.
    server.beginRequest(HTTP_GET, "/string");
    server.socket.maxWrite = 7;
    server.complete();
    TEST_ASSERT_TRUE(server.completeFraming);
    TEST_ASSERT_EQUAL_INT(size > 512, server.chunkedResponse);
    if (size <= 512) TEST_ASSERT_EQUAL_UINT(size, server.contentLength);
    TEST_ASSERT_EQUAL_UINT(size, server.response.size());
    JsonDocument doc;
    TEST_ASSERT_FALSE(deserializeJson(doc, server.response));
    TEST_ASSERT_EQUAL_STRING(value.c_str(), doc["s"].as<const char*>());
  }
}

void numbersKeepTheirFullRangeAndType() {
  server.beginRequest(HTTP_GET, "/numbers");
  server.complete();
  TEST_ASSERT_TRUE(server.completeFraming);
  TEST_ASSERT_EQUAL_STRING("{\"min\":-9223372036854775808,\"max\":18446744073709551615,"
                           "\"zero\":0,\"flag\":false}", server.response.c_str());
}

void failedHeaderWriteLeavesTheNextResponseUsable() {
  server.beginRequest(HTTP_GET, "/string");
  server.socket.remaining = 5;
  server.complete();
  TEST_ASSERT_FALSE(server.completeFraming);
  TEST_ASSERT_EQUAL_INT(1, server.socket.failedWrites);
  numbersKeepTheirFullRangeAndType();
}
}  // namespace

void setup() {
  server.on("/string", HTTP_GET, sendString);
  server.on("/numbers", HTTP_GET, [] {
    WebJsonResponse json(server, 200);
    json.beginObject();
    json.field("min", INT64_MIN);
    json.field("max", UINT64_MAX);
    json.field("zero", 0);
    json.field("flag", false);
    json.endObject();
    json.finish();
  });
  UNITY_BEGIN();
  RUN_TEST(bufferBoundaryUsesTheCorrectFraming);
  RUN_TEST(numbersKeepTheirFullRangeAndType);
  RUN_TEST(failedHeaderWriteLeavesTheNextResponseUsable);
  UNITY_END();
}
