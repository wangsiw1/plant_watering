cmake_minimum_required(VERSION 3.20)
set(source "${CMAKE_CURRENT_LIST_DIR}")
set(build "${source}/../tmp/firmware-tests")
set(options)
if(DEFINED FETCHCONTENT_SOURCE_DIR_UNITY)
  list(APPEND options "-DFETCHCONTENT_SOURCE_DIR_UNITY=${FETCHCONTENT_SOURCE_DIR_UNITY}")
endif()
if(DEFINED FETCHCONTENT_SOURCE_DIR_ARDUINOJSON)
  list(APPEND options "-DFETCHCONTENT_SOURCE_DIR_ARDUINOJSON=${FETCHCONTENT_SOURCE_DIR_ARDUINOJSON}")
endif()
execute_process(COMMAND "${CMAKE_COMMAND}" -S "${source}" -B "${build}" ${options}
                COMMAND_ERROR_IS_FATAL ANY)
execute_process(COMMAND "${CMAKE_COMMAND}" --build "${build}" --config Debug --parallel
                COMMAND_ERROR_IS_FATAL ANY)
execute_process(COMMAND "${CMAKE_CTEST_COMMAND}" --test-dir "${build}" -C Debug --output-on-failure
                COMMAND_ERROR_IS_FATAL ANY)
