# Viewer plugins (Qt · terminal · web). Each library is built only where its srf-viz target exists, so this folder
# can be added from the driver's own CMakeLists (after srf-viz) or straight from an app viewer:
#   add_subdirectory(<opencr-srf>/viz ${CMAKE_CURRENT_BINARY_DIR}/opencr_srf_viz)
# Adding it twice is safe (the targets are defined once). See README "Viewer plugins".
if(TARGET srf_viz::qt AND NOT TARGET opencr_srf_viz_qt)
  add_library(opencr_srf_viz_qt STATIC qt/opencr_srf_qt_plugin.cpp)
  add_library(opencr_srf::viz_qt ALIAS opencr_srf_viz_qt)
  set_target_properties(opencr_srf_viz_qt PROPERTIES AUTOMOC ON)
  target_include_directories(opencr_srf_viz_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt ${CMAKE_CURRENT_SOURCE_DIR}/../include)  # opencr_srf/buzzer.hpp (header-only)
  target_link_libraries(opencr_srf_viz_qt PUBLIC srf_viz::qt)
endif()

if(TARGET srf_viz::tui AND NOT TARGET opencr_srf_viz_tui)
  add_library(opencr_srf_viz_tui STATIC tui/opencr_srf_tui_plugin.cpp)
  add_library(opencr_srf::viz_tui ALIAS opencr_srf_viz_tui)
  target_include_directories(opencr_srf_viz_tui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/tui)
  target_link_libraries(opencr_srf_viz_tui PUBLIC srf_viz::tui)
endif()

if(TARGET srf_viz::web AND NOT TARGET opencr_srf_viz_web)
  add_library(opencr_srf_viz_web STATIC web/opencr_srf_web_plugin.cpp)
  add_library(opencr_srf::viz_web ALIAS opencr_srf_viz_web)
  target_include_directories(opencr_srf_viz_web PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/web ${CMAKE_CURRENT_SOURCE_DIR}/../include)  # opencr_srf/buzzer.hpp for the app's buzzer RPC
  target_link_libraries(opencr_srf_viz_web PUBLIC srf_viz::web)
  target_compile_definitions(opencr_srf_viz_web PRIVATE OPENCR_SRF_VIZ_WEB_WWW="${CMAKE_CURRENT_SOURCE_DIR}/web/www")
endif()
