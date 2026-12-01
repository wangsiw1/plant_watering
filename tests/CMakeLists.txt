cmake_minimum_required(VERSION 3.20)
project(firmware_logic_tests LANGUAGES C CXX)
enable_testing()
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)
FetchContent_Declare(unity
  GIT_REPOSITORY https://github.com/ThrowTheSwitch/Unity.git
  GIT_TAG v2.6.1
  GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(unity)
target_compile_definitions(unity PUBLIC UNITY_INCLUDE_64)

FetchContent_Declare(arduinojson
  GIT_REPOSITORY https://github.com/bblanchon/ArduinoJson.git
  GIT_TAG v7.4.3
  GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(arduinojson)

set(bluetooth_src "${CMAKE_CURRENT_SOURCE_DIR}/../shared/WateringBluetooth/src")
add_library(bluetooth_codec STATIC "${bluetooth_src}/bluetooth_tlv.cpp"
                                   "${bluetooth_src}/bluetooth_packet.cpp")
target_include_directories(bluetooth_codec PUBLIC "${bluetooth_src}")
# Host tests exercise the packet layout without a radio or the ESP crypto backend.
target_compile_definitions(bluetooth_codec PRIVATE USE_BT_CRYPTO=0)
add_executable(bluetooth_protocol host_main.cpp bluetooth_protocol.cpp)
target_link_libraries(bluetooth_protocol PRIVATE bluetooth_codec unity)
add_test(NAME bluetooth_protocol COMMAND bluetooth_protocol)

# Use the device crypto implementation too when the host has mbedTLS development files.
find_path(MBEDTLS_INCLUDE_DIR mbedtls/gcm.h)
find_library(MBEDCRYPTO_LIBRARY mbedcrypto)
if(MBEDTLS_INCLUDE_DIR AND MBEDCRYPTO_LIBRARY)
  add_executable(bluetooth_protocol_encrypted host_main.cpp bluetooth_protocol.cpp
    "${bluetooth_src}/bluetooth_tlv.cpp" "${bluetooth_src}/bluetooth_packet.cpp"
    "${bluetooth_src}/bluetooth_crypto.cpp")
  target_include_directories(bluetooth_protocol_encrypted PRIVATE host "${bluetooth_src}" "${MBEDTLS_INCLUDE_DIR}")
  target_compile_definitions(bluetooth_protocol_encrypted PRIVATE USE_BT_CRYPTO=1)
  target_link_libraries(bluetooth_protocol_encrypted PRIVATE unity "${MBEDCRYPTO_LIBRARY}")
  add_test(NAME bluetooth_protocol_encrypted COMMAND bluetooth_protocol_encrypted)
endif()

function(firmware_suite role name)
  set(target ${role}_${name})
  add_executable(${target} host_main.cpp ${ARGN})
  target_include_directories(${target} PRIVATE host ../${role}/include "${bluetooth_src}")
  target_link_libraries(${target} PRIVATE unity)
  add_test(NAME ${target} COMMAND ${target})
  set_tests_properties(${target} PROPERTIES TIMEOUT 10)
endfunction()

foreach(role main worker)
  file(GLOB existing_suites CONFIGURE_DEPENDS ../${role}/test/test_*/test_main.cpp)
  foreach(source IN LISTS existing_suites)
    get_filename_component(directory "${source}" DIRECTORY)
    get_filename_component(name "${directory}" NAME)
    firmware_suite(${role} ${name} "${source}")
  endforeach()
endforeach()

firmware_suite(main watering main_watering.cpp host_pump_task.cpp ../main/src/pump.cpp ../main/src/sensor.cpp ../main/src/worker_schedule.cpp ../main/src/watering_manager.cpp ../main/src/settings.cpp
  ../main/src/automatic_command.cpp ../main/src/utility.cpp
  ../main/src/worker_registry.cpp ../main/src/controller_reset.cpp)
target_compile_definitions(main_watering PRIVATE USE_EXT_ADV=1 HOST_PUMP_TASK HW_TARGET_V2_REV_A)
target_link_libraries(main_watering PRIVATE bluetooth_codec)

firmware_suite(main settings_names settings_names.cpp ../main/src/settings.cpp
  ../main/src/worker_registry.cpp ../main/src/utility.cpp)

firmware_suite(main manual_pump manual_pump.cpp host_pump_task.cpp ../main/src/pump.cpp
  ../main/src/automatic_command.cpp ../main/src/sensor.cpp)
target_compile_definitions(main_manual_pump PRIVATE HOST_PUMP_TASK HW_TARGET_V2_REV_A)
find_package(Threads REQUIRED)
target_link_libraries(main_manual_pump PRIVATE Threads::Threads)

firmware_suite(worker commands worker_commands.cpp ../worker/src/bluetooth_worker.cpp
  ../worker/src/worker_commands.cpp ../worker/src/worker_reports.cpp ../worker/src/utility.cpp)
target_link_libraries(worker_commands PRIVATE bluetooth_codec)
target_compile_definitions(worker_commands PRIVATE USE_EXT_ADV=1 HW_V2_8POT_REV_B FW_VERSION=6)

firmware_suite(worker sensors worker_sensors.cpp ../worker/src/sensor.cpp ../worker/src/battery.cpp
  ../worker/src/valve.cpp ../worker/src/utility.cpp)
target_compile_definitions(worker_sensors PRIVATE HW_V2_8POT_REV_B)

firmware_suite(main ota_header ota_header.cpp ../main/src/firmware_package.cpp)
target_compile_definitions(main_ota_header PRIVATE FW_HARDWARE_TARGET=2)

if(MBEDTLS_INCLUDE_DIR AND MBEDCRYPTO_LIBRARY)
  firmware_suite(main worker_firmware_store worker_firmware_store.cpp ../main/src/firmware_package.cpp
    ../main/src/worker_firmware_store.cpp ../main/src/worker_ota_manager.cpp ../main/src/worker_ota_transfer.cpp)
  target_include_directories(main_worker_firmware_store BEFORE PRIVATE host/worker_ota "${MBEDTLS_INCLUDE_DIR}")
  target_compile_definitions(main_worker_firmware_store PRIVATE FW_HARDWARE_TARGET=2)
  target_link_libraries(main_worker_firmware_store PRIVATE bluetooth_codec "${MBEDCRYPTO_LIBRARY}")
endif()

firmware_suite(main web_json_response web_json_response.cpp ../main/src/web_json_response.cpp)
target_include_directories(main_web_json_response PRIVATE "${arduinojson_SOURCE_DIR}/src")

firmware_suite(main web_ota web_ota.cpp ../main/src/web_ota.cpp ../main/src/web_http.cpp
  ../main/src/web_json_response.cpp ../main/src/utility.cpp)
target_include_directories(main_web_ota PRIVATE "${arduinojson_SOURCE_DIR}/src")

firmware_suite(main web_workers web_workers.cpp ../main/src/web_workers.cpp ../main/src/web_http.cpp
  ../main/src/web_json_response.cpp ../main/src/settings.cpp ../main/src/worker_registry.cpp ../main/src/utility.cpp)
target_include_directories(main_web_workers PRIVATE "${arduinojson_SOURCE_DIR}/src")
