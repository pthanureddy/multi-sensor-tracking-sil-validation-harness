cmake_minimum_required(VERSION 3.20)
project(multi_sensor_tracking_sil_validation_harness VERSION 1.0.0 LANGUAGES CXX)

option(MST_BUILD_TESTS "Build GoogleTest and SIL verification" ON)
option(MST_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)
option(MST_ENABLE_CLANG_TIDY "Run clang-tidy during compilation" OFF)
option(MST_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(mst_core
  src/sensor_adapter.cpp
  src/kalman_track.cpp
  src/multi_object_tracker.cpp
)
target_include_directories(mst_core PUBLIC include)

function(mst_apply_quality_flags target)
  if(MSVC)
    target_compile_options(${target} PRIVATE /W4 /permissive-)
    if(MST_WARNINGS_AS_ERRORS)
      target_compile_options(${target} PRIVATE /WX)
    endif()
  else()
    target_compile_options(${target} PRIVATE
      -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow
    )
    if(MST_WARNINGS_AS_ERRORS)
      target_compile_options(${target} PRIVATE -Werror)
    endif()
  endif()

  if(MST_ENABLE_SANITIZERS AND NOT MSVC)
    target_compile_options(${target} PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
    target_link_options(${target} PRIVATE -fsanitize=address,undefined)
  endif()
endfunction()

if(MST_ENABLE_CLANG_TIDY)
  find_program(CLANG_TIDY_EXE NAMES clang-tidy REQUIRED)
  set(CMAKE_CXX_CLANG_TIDY "${CLANG_TIDY_EXE}")
endif()

mst_apply_quality_flags(mst_core)

add_executable(mst_tracker app/tracker_cli.cpp)
target_link_libraries(mst_tracker PRIVATE mst_core)
mst_apply_quality_flags(mst_tracker)

if(MST_BUILD_TESTS)
  include(CTest)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.zip
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  )
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  add_executable(mst_unit_tests tests/test_tracking.cpp)
  target_link_libraries(mst_unit_tests PRIVATE mst_core GTest::gtest_main)
  mst_apply_quality_flags(mst_unit_tests)

  include(GoogleTest)
  gtest_discover_tests(mst_unit_tests)

  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  set(MST_SIL_DIR "${CMAKE_BINARY_DIR}/sil")
  add_test(
    NAME mst_sil_generate
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/generate_sil_scenario.py
      --output-dir ${MST_SIL_DIR}
  )
  add_test(
    NAME mst_sil_run
    COMMAND mst_tracker
      --measurements ${MST_SIL_DIR}/measurements.csv
      --output ${MST_SIL_DIR}/tracks.csv
  )
  set_tests_properties(mst_sil_run PROPERTIES DEPENDS mst_sil_generate)
  add_test(
    NAME mst_sil_evaluate
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tools/evaluate_tracks.py
      --ground-truth ${MST_SIL_DIR}/ground_truth.csv
      --tracks ${MST_SIL_DIR}/tracks.csv
      --metrics ${MST_SIL_DIR}/metrics.json
      --max-rmse 1.0
      --min-recall 0.95
  )
  set_tests_properties(mst_sil_evaluate PROPERTIES DEPENDS mst_sil_run)
endif()

