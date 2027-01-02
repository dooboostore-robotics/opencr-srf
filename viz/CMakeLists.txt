# Viewer plugins (core · Qt · web · terminal). Each library is built only where its srf-viz target exists, so this folder
# can be added from the driver's own CMakeLists (after srf-viz) or straight from an app viewer:
#   add_subdirectory(<opencr-srf>/viz ${CMAKE_CURRENT_BINARY_DIR}/opencr_srf_viz)
# Adding it twice is safe (the targets are defined once). See README "Viewer plugins".
#
# core/  — Qt · 터미널이 같이 쓰는 화면과 상관없는 모델 · 글 규칙 (opencr_srf::viz_core)
# qt/    — Qt 패널 (opencr_srf::viz_qt)   web/ — 웹 패널 (opencr_srf::viz_web)   tui/ — 터미널 화면 (opencr_srf::viz_tui)   tests/ — 시험
add_compile_definitions(OPENCR_SRF_LANG="${CMAKE_CURRENT_SOURCE_DIR}/../configs/lang")  # the texts: a plugin gives this folder to host.add_lang

if(TARGET srf_viz::core AND NOT TARGET opencr_srf_viz_core)
  add_library(opencr_srf_viz_core STATIC core/opencr_report.cpp)
  add_library(opencr_srf::viz_core ALIAS opencr_srf_viz_core)
  target_include_directories(opencr_srf_viz_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../include)  # opencr_srf/battery_percent.hpp (header-only)
  target_link_libraries(opencr_srf_viz_core PUBLIC srf_viz::core)
  target_compile_options(opencr_srf_viz_core PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf_viz::qt AND NOT TARGET opencr_srf_viz_qt)
  add_library(opencr_srf_viz_qt STATIC qt/opencr_srf_qt_plugin.cpp)
  add_library(opencr_srf::viz_qt ALIAS opencr_srf_viz_qt)
  set_target_properties(opencr_srf_viz_qt PROPERTIES AUTOMOC ON)
  target_include_directories(opencr_srf_viz_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt ${CMAKE_CURRENT_SOURCE_DIR}/../include)  # opencr_srf/buzzer.hpp (header-only)
  target_link_libraries(opencr_srf_viz_qt PUBLIC srf_viz::qt)
endif()

if(TARGET srf_viz::web AND NOT TARGET opencr_srf_viz_web)
  add_library(opencr_srf_viz_web STATIC web/opencr_srf_web_plugin.cpp)
  add_library(opencr_srf::viz_web ALIAS opencr_srf_viz_web)
  target_include_directories(opencr_srf_viz_web PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/web ${CMAKE_CURRENT_SOURCE_DIR}/../include)  # opencr_srf/buzzer.hpp for the app's buzzer RPC
  target_link_libraries(opencr_srf_viz_web PUBLIC srf_viz::web)
  target_compile_definitions(opencr_srf_viz_web PRIVATE OPENCR_SRF_VIZ_WEB_WWW="${CMAKE_CURRENT_SOURCE_DIR}/../artifacts/viz/web")
  srf_viz_web_library(opencr_srf_viz_web)  # web/front/*.ts → ../artifacts/viz/web/opencr_srf.js
endif()

if(TARGET srf_viz::tui AND TARGET opencr_srf_viz_core AND NOT TARGET opencr_srf_viz_tui)
  add_library(opencr_srf_viz_tui STATIC tui/opencr_page.cpp tui/opencr_plugin.cpp)
  add_library(opencr_srf::viz_tui ALIAS opencr_srf_viz_tui)
  target_link_libraries(opencr_srf_viz_tui PUBLIC opencr_srf::viz_core srf_viz::tui)
  target_compile_options(opencr_srf_viz_tui PRIVATE -Wall -Wextra -Wpedantic)
  if(OPENCR_SRF_VIZ_BUILD_TESTS)
    get_target_property(_opencr_srf_viz_engine_dir srf_engine SOURCE_DIR)  # 엔진 시험 틀 (srf-engine/tests)
    add_executable(opencr_srf_viz_tests tests/test_opencr.cpp ${_opencr_srf_viz_engine_dir}/tests/test_main.cpp)
    target_include_directories(opencr_srf_viz_tests PRIVATE ${_opencr_srf_viz_engine_dir}/tests)
    target_link_libraries(opencr_srf_viz_tests PRIVATE opencr_srf::viz_tui)
    target_compile_options(opencr_srf_viz_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME opencr_srf_viz_tests COMMAND opencr_srf_viz_tests)
  endif()
endif()
