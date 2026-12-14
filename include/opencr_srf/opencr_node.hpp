#pragma once

#include <map>
#include <memory>
#include <string>

#include "srf/node.hpp"

namespace opencr_srf {

class OpenCrDevice;
class OpenCrControl;
class OpenCrImu;

// The one thing to create: starts the board link, registers the wheel + arm hardware interface with
// context.controls() and the IMU with context.sensors().
// Hand it the real OpenCrSerial (owned) or any OpenCrDevice, e.g. a simulator stand-in (borrowed).
//
// Parameters (defaults):
//   wheel_radius 0.033 m, wheel_separation 0.287 m (TurtleBot3 Waffle Pi),
//   control_read_period 0.02 s, control_write_period 0.02 s,
//   imu_topic "imu", imu_frame "imu_link", imu_period 0.02 s
// Registered as "<name>/control" and "<name>/imu".
class OpenCrNode final : public srf::Node {
 public:
  OpenCrNode(srf::Context& context, std::unique_ptr<OpenCrDevice> device, std::string name = "opencr",
             std::map<std::string, srf::ParamValue> parameters = {});
  OpenCrNode(srf::Context& context, OpenCrDevice& device, std::string name = "opencr",
             std::map<std::string, srf::ParamValue> parameters = {});
  ~OpenCrNode() override;

  [[nodiscard]] OpenCrDevice& device() { return device_; }
  [[nodiscard]] OpenCrControl& control() { return *control_; }

 private:
  std::unique_ptr<OpenCrDevice> owned_;
  OpenCrDevice& device_;
  std::unique_ptr<OpenCrControl> control_;
  std::unique_ptr<OpenCrImu> imu_;
};

}  // namespace opencr_srf
