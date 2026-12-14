cmake_minimum_required(VERSION 3.25)
project(opencr_srf VERSION 0.1.0 LANGUAGES CXX)

# srf::core comes from the parent project, or from SRF_DIR when this repo is built on its own.
if(NOT TARGET srf::core)
  set(SRF_DIR "" CACHE PATH "Path to a checkout of https://github.com/dooboostore-robotics/srf")
  if(NOT SRF_DIR)
    message(FATAL_ERROR "opencr_srf needs srf: configure with -DSRF_DIR=/path/to/srf, or add srf/engine before this project")
  endif()
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  set(SRF_BUILD_VIZ OFF)
  set(SRF_BUILD_EXAMPLES OFF)
  add_subdirectory(${SRF_DIR}/engine srf_build)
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
  if(NOT SRF_DIR)
    message(FATAL_ERROR "opencr_srf tests use srf's test framework: configure with -DSRF_DIR=/path/to/srf")
  endif()
  enable_testing()
  add_executable(opencr_srf_tests tests/test_opencr.cpp tests/test_opencr_serial.cpp ${SRF_DIR}/engine/tests/test_main.cpp)
  target_include_directories(opencr_srf_tests PRIVATE ${SRF_DIR}/engine/tests)
  target_link_libraries(opencr_srf_tests PRIVATE opencr_srf::opencr_srf)
  target_compile_options(opencr_srf_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME opencr_srf_tests COMMAND opencr_srf_tests)
endif()
