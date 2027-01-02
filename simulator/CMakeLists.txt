# Simulator plugins (optional): a simulated OpenCR (wheels, IMU, arm motors) that plugs into srf-simulator and exposes the
# same OpenCrBaseHardware interface as the real board, and a buzzer that plays through the speaker (Qt Multimedia).
# Built only where the srf-simulator target exists, so add this folder after srf-simulator:
#   add_subdirectory(<opencr-srf>/simulator ${CMAKE_CURRENT_BINARY_DIR}/opencr_srf_simulator)
# Adding it twice is safe.
if(TARGET srf_simulator::srf_simulator AND TARGET opencr_srf::opencr_srf AND NOT TARGET opencr_srf_simulator)
  add_library(opencr_srf_simulator STATIC src/hardware/simulated_opencr_hardware.cpp)
  add_library(opencr_srf::simulator ALIAS opencr_srf_simulator)
  target_include_directories(opencr_srf_simulator PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(opencr_srf_simulator PUBLIC opencr_srf::opencr_srf srf_simulator::srf_simulator)
  target_compile_features(opencr_srf_simulator PUBLIC cxx_std_20)
endif()

# The buzzer as sound: Qt Multimedia when available (QAudioSink on the Qt main thread), otherwise silent
if(TARGET opencr_srf_simulator AND TARGET Qt6::Core AND NOT TARGET opencr_srf_simulator_audio)
  add_library(opencr_srf_simulator_audio STATIC src/simulated_buzzer.cpp)
  add_library(opencr_srf::simulator_audio ALIAS opencr_srf_simulator_audio)
  target_include_directories(opencr_srf_simulator_audio PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(opencr_srf_simulator_audio PUBLIC Qt6::Core)
  if(TARGET Qt6::Multimedia)
    target_link_libraries(opencr_srf_simulator_audio PUBLIC Qt6::Multimedia)
    target_compile_definitions(opencr_srf_simulator_audio PRIVATE OPENCR_SRF_SIMULATOR_AUDIO)
  endif()
endif()
