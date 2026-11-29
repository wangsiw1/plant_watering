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

function(firmware_suite role name)
  set(target ${role}_${name})
  add_executable(${target} host_main.cpp ${ARGN})
  target_include_directories(${target} PRIVATE host ../${role}/include)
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
  ../main/src/bluetooth_tlv.cpp ../main/src/utility.cpp
  ../main/src/worker_registry.cpp ../main/src/controller_reset.cpp)
target_compile_definitions(main_watering PRIVATE USE_EXT_ADV=1 HOST_PUMP_TASK HW_TARGET_V2_REV_A)

firmware_suite(main manual_pump manual_pump.cpp host_pump_task.cpp ../main/src/pump.cpp ../main/src/sensor.cpp)
target_compile_definitions(main_manual_pump PRIVATE HOST_PUMP_TASK HW_TARGET_V2_REV_A)

firmware_suite(worker commands worker_commands.cpp ../worker/src/bluetooth_worker.cpp
  ../worker/src/bluetooth_tlv.cpp ../worker/src/utility.cpp)
target_compile_definitions(worker_commands PRIVATE USE_EXT_ADV=1 HW_V2_8POT_REV_B FW_VERSION=6)

firmware_suite(worker sensors worker_sensors.cpp ../worker/src/sensor.cpp ../worker/src/battery.cpp
  ../worker/src/valve.cpp ../worker/src/utility.cpp)
target_compile_definitions(worker_sensors PRIVATE HW_V2_8POT_REV_B)

firmware_suite(main ota_header ota_header.cpp ../main/src/firmware_package.cpp)
target_compile_definitions(main_ota_header PRIVATE FW_HARDWARE_TARGET=2)
