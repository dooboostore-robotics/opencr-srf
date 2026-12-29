#pragma once

#include <map>
#include <memory>
#include <string>

#include "srf_engine/node.hpp"
#include "srf_engine/time/timer.hpp"

namespace srf_control {
class ControlManager;
}

namespace opencr_srf {

class OpenCrBaseHardware;
class OpenCrControl;
class OpenCrImuSensor;

// The one thing to create: starts the board link, registers the wheel + arm hardware interface with
// `controls` (srf-control; create it before the node, it must outlive it) and the IMU with context.sensors().
// Hand it the real OpenCrHardware (owned) or any OpenCrBaseHardware, e.g. a simulator stand-in (borrowed).
//
// Parameters (defaults; wheel_radius, wheel_separation, imu_topic and imu_frame are read-only, the rest can be changed at run time through the node's
// parameter services — a period change re-registers the control / IMU without reopening the device):
//   wheel_radius 0.033 m, wheel_separation 0.287 m (TurtleBot3 Waffle Pi),
//   control_read_period 0.02 s, control_write_period 0.02 s,
//   imu_topic "imu", imu_frame "imu_link", imu_period 0.02 s
//   diagnostics_period 1.0 s, data_timeout 2.0 s, diagnostics_name "OpenCR", hardware_id "" (= the serial port)
// Registered as "<name>/control" and "<name>/imu". Publishes its health on `diagnostics`
// (connected, port, bad lines, errors, last error, status age, battery, wheel temperatures/currents, uptime).
class OpenCrNode final : public srf_engine::Node {
 public:
  OpenCrNode(srf_engine::Context& context, srf_control::ControlManager& controls, std::unique_ptr<OpenCrBaseHardware> device, std::string name = "opencr",
             std::map<std::string, srf_engine::ParamValue> parameters = {});
  OpenCrNode(srf_engine::Context& context, srf_control::ControlManager& controls, OpenCrBaseHardware& device, std::string name = "opencr",
             std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~OpenCrNode() override;

  [[nodiscard]] OpenCrBaseHardware& device() { return device_; }
  [[nodiscard]] OpenCrControl& control() { return *control_; }

 private:
  void publish_diagnostics();

  srf_control::ControlManager& controls_;
  std::unique_ptr<OpenCrBaseHardware> owned_;
  OpenCrBaseHardware& device_;
  std::unique_ptr<OpenCrControl> control_;
  std::unique_ptr<OpenCrImuSensor> imu_;
  srf_engine::Parameter<double> read_period_;
  srf_engine::Parameter<double> write_period_;
  srf_engine::Parameter<double> data_timeout_;
  srf_engine::Parameter<std::string> diagnostics_name_;
  srf_engine::Parameter<std::string> hardware_id_;
  srf_engine::Timer diagnostics_timer_;
};

}  // namespace opencr_srf
