#pragma once

#include <memory>
#include <string>

#include "srf_viz/qt/viz_plugin.hpp"

class QDockWidget;
class QLabel;
class QSpinBox;
class QTimer;

namespace opencr_srf::viz {

// OpenCR dock for the Qt viewer: the board's diagnostics status (OpenCrNode) — level, message, battery voltage,
// wheel temperatures/currents, last error, link counters, uptime. Reads the diagnostics topic, so it works from a
// remote viewer. Beep calls the robot's "buzzer" service (BuzzerRequest) when the robot offers one.
// status_name is the node's diagnostics_name ("OpenCR").
class OpenCrQtPlugin final : public srf_viz::qt::VizPlugin {
 public:
  explicit OpenCrQtPlugin(std::string status_name = "OpenCR");
  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  struct State;
  void refresh();
  void beep();

  std::string status_name_;
  std::shared_ptr<State> state_;
  srf_viz::qt::VizHost* host_ = nullptr;
  QDockWidget* dock_ = nullptr;
  QTimer* timer_ = nullptr;
  QLabel* status_ = nullptr;
  QLabel* battery_ = nullptr;
  QLabel* temperature_ = nullptr;
  QLabel* current_ = nullptr;
  QLabel* error_ = nullptr;
  QLabel* link_ = nullptr;
  QLabel* uptime_ = nullptr;
  QSpinBox* frequency_ = nullptr;
  QSpinBox* duration_ = nullptr;
};

// Adds the plugin as "opencr" (select it with --plugins …,opencr).
void register_qt_plugin(srf_viz::qt::VizPluginRegistry& registry, std::string status_name = "OpenCR");

}  // namespace opencr_srf::viz
