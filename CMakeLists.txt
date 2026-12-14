cmake_minimum_required(VERSION 3.25)
project(opencr_srf VERSION 0.0.1 LANGUAGES CXX)

# srf::core comes from the parent project, or from a srf-engine checkout (default: next to this repo).
if(NOT TARGET srf::core)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout")
  if(NOT EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "opencr_srf needs srf-engine: clone https://github.com/dooboostore-robotics/srf-engine next to this repo, or pass -DSRF_ENGINE_DIR=/path/to/srf-engine")
  endif()
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
endif()

option(OPENCR_SRF_BUILD_TESTS "Build opencr_srf tests" ${PROJECT_IS_TOP_LEVEL})

# OpenCR device (serial line protocol), the ros2_control-style hardware interface (wheels + arm) and the IMU sensor node.
add_library(opencr_srf STATIC
  src/opencr_protocol.cpp
  src/opencr_serial.cpp
  src/opencr_control.cpp
  src/opencr_imu.cpp
  src/opencr_node.cpp)
add_library(opencr_srf::opencr_srf ALIAS opencr_srf)
target_include_directories(opencr_srf PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(opencr_srf PUBLIC srf::core)

if(OPENCR_SRF_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_core SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(opencr_srf_tests tests/test_opencr.cpp tests/test_opencr_serial.cpp ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(opencr_srf_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(opencr_srf_tests PRIVATE opencr_srf::opencr_srf)
  target_compile_options(opencr_srf_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME opencr_srf_tests COMMAND opencr_srf_tests)
endif()

# Viewer plugins (optional): built only when the srf-viz targets exist (srf-viz added before this driver).
# App viewers built elsewhere add viz/ themselves — see README "Viewer plugins".
add_subdirectory(viz)
