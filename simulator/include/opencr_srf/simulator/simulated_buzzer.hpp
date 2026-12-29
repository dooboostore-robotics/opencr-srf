#pragma once
// Plays the simulated OpenCR buzzer on the computer's speaker. play() may be called from any thread; it is handed to the
// Qt main thread and played with QAudioSink (only when built with Qt Multimedia — otherwise silent).
#include <memory>

namespace opencr_srf::simulator {

class SimulatedBuzzer {
 public:
  SimulatedBuzzer();
  ~SimulatedBuzzer();
  SimulatedBuzzer(const SimulatedBuzzer&) = delete;
  SimulatedBuzzer& operator=(const SimulatedBuzzer&) = delete;

  void play(int frequency_hz, int duration_ms);

 private:
  struct Impl;
  std::shared_ptr<Impl> impl_;
};

}  // namespace opencr_srf::simulator
