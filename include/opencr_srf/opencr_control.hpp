#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/control/control.hpp"

#include "opencr_srf/opencr_device.hpp"

namespace opencr_srf {

// Control logic layer for OpenCR.
//   Reads wheel/arm state from the physical device (OpenCrSerial) and turns command interfaces into commands.
//   HardwareManager sets the read/write period; OpenCrSerial::tick() at the end of write does the actual send.
class OpenCrControl final : public srf_engine::control::Control {
 public:
  OpenCrControl(OpenCrDevice& opencr, double wheel_radius, double wheel_separation);

  bool read(double time, double period) override;
  bool write(double time, double period) override;

  bool on_init(const srf_engine::control::ControlInfo& info) override;
  std::vector<std::shared_ptr<srf_engine::control::StateInterface>> export_state_interfaces() override;
  std::vector<std::shared_ptr<srf_engine::control::CommandInterface>> export_command_interfaces() override;

 private:
  OpenCrDevice& opencr_;
  const double wheel_radius_;
  const double wheel_separation_;
  std::map<std::string, std::shared_ptr<srf_engine::control::StateInterface>> states_;
  std::map<std::string, std::shared_ptr<srf_engine::control::CommandInterface>> commands_;
  double last_write_time_ = -1e18;
  bool arm_ready_ = false;
};

}  // namespace opencr_srf
