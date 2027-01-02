#pragma once

#include <string>

#include "srf_engine/context.hpp"
#include "srf_engine/device/sensor.hpp"

namespace opencr_srf {

class OpenCrBaseHardware;

// Sensor logic layer for OpenCR (IMU).
// OpenCrControl owns the physical device (OpenCrHardware) lifecycle; this only reads and publishes the latest IMU.
class OpenCrImuSensor final : public srf_engine::device::Sensor {
 public:
  // node: the node that owns the topic's on/off switch (Node::switch_topic)
  OpenCrImuSensor(srf_engine::Context& context, OpenCrBaseHardware& opencr, std::string topic = "imu",
            std::string frame_id = "imu_link", std::string node = {});

  [[nodiscard]] bool is_connected() const override;
  bool read(double time, double period) override;

 private:
  OpenCrBaseHardware& opencr_;
  std::string topic_;
  std::string frame_id_;
  std::string node_;
};

}  // namespace opencr_srf
