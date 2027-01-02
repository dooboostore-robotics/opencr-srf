cmake_minimum_required(VERSION 3.25)
project(opencr_srf VERSION 0.0.1 LANGUAGES CXX)

# srf_engine::srf_engine comes from the parent project, a srf-engine checkout (default: next to this repo),
# or — when neither is there — GitHub, fetched once on the first configure (SRF_ENGINE_GIT_TAG).
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
  set(SRF_ENGINE_GIT_TAG "main" CACHE STRING "srf-engine branch or tag to fetch when there is no checkout")
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  if(EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
  else()
    include(FetchContent)
    FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG ${SRF_ENGINE_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_engine)
  endif()
endif()

option(OPENCR_SRF_BUILD_TESTS "Build opencr_srf tests" ${PROJECT_IS_TOP_LEVEL})

# OpenCR device (serial line protocol), the ros2_control-style hardware interface (wheels + arm) and the IMU sensor node.
add_library(opencr_srf STATIC
  src/hardware/opencr_base_hardware.cpp
  src/opencr_protocol.cpp
  src/hardware/opencr_hardware.cpp
  src/devices/control/opencr_control.cpp
  src/devices/sensor/opencr_imu_sensor.cpp
  src/nodes/e_stop_node.cpp
  src/nodes/opencr_node.cpp
  src/nodes/torque_node.cpp)
add_library(opencr_srf::opencr_srf ALIAS opencr_srf)
target_include_directories(opencr_srf PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(opencr_srf PUBLIC srf_engine::srf_engine)

if(OPENCR_SRF_BUILD_TESTS)
  # srf_control::srf_control (the controllers, for the tests): from the parent project, or a srf-control checkout next to this repo.
  if(NOT TARGET srf_control::srf_control)
    set(SRF_CONTROL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-control" CACHE PATH "srf-control checkout (fetched from GitHub when missing)")
    if(EXISTS "${SRF_CONTROL_DIR}/CMakeLists.txt")
      add_subdirectory(${SRF_CONTROL_DIR} srf_control_build)
    else()
      include(FetchContent)
      FetchContent_Declare(srf_control GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-control.git GIT_TAG main GIT_SHALLOW TRUE)
      FetchContent_MakeAvailable(srf_control)
    endif()
  endif()
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(opencr_srf_tests tests/test_opencr.cpp tests/test_opencr_hardware.cpp tests/test_opencr_node.cpp tests/test_e_stop.cpp tests/test_break.cpp ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(opencr_srf_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(opencr_srf_tests PRIVATE opencr_srf::opencr_srf srf_control::srf_control)
  target_compile_definitions(opencr_srf_tests PRIVATE OPENCR_SRF_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")  # test_e_stop.cpp reads the sources
  target_compile_options(opencr_srf_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME opencr_srf_tests COMMAND opencr_srf_tests)
endif()

# Viewer plugins (optional): built only when the srf-viz targets exist (srf-viz added before this driver).
# App viewers built elsewhere add viz/ themselves — see README "Viewer plugins".
add_subdirectory(viz)
