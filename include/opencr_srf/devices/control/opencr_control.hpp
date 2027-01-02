#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/device/control.hpp"

#include "opencr_srf/hardware/opencr_base_hardware.hpp"

namespace opencr_srf {

// Control logic layer for OpenCR.
//   Reads wheel/arm state from the physical device (OpenCrHardware) and turns command interfaces into commands.
//   DeviceManager runs it at the read and write period; OpenCrHardware::tick() at the end of write does the actual send.
class OpenCrControl final : public srf_engine::device::Control {
 public:
  OpenCrControl(OpenCrBaseHardware& opencr, double wheel_radius, double wheel_separation);

  bool start() override;
  bool read(double time, double period) override;
  bool write(double time, double period) override;

  std::vector<std::shared_ptr<srf_engine::device::StateInterface>> export_state_interfaces() override;
  std::vector<std::shared_ptr<srf_engine::device::CommandInterface>> export_command_interfaces() override;

 private:
  OpenCrBaseHardware& opencr_;
  const double wheel_radius_;
  const double wheel_separation_;
  std::map<std::string, std::shared_ptr<srf_engine::device::StateInterface>> states_;
  std::map<std::string, std::shared_ptr<srf_engine::device::CommandInterface>> commands_;
  double last_write_time_ = -1e18;
  bool arm_ready_ = false;
};

}  // namespace opencr_srf
