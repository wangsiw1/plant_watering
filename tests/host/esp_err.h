#pragma once
#include <cstdlib>

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
constexpr esp_err_t ESP_ERR_NO_MEM = 0x101;

#define ESP_ERROR_CHECK(result) do { if ((result) != ESP_OK) std::abort(); } while (0)
