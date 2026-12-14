#pragma once

#include <string>

#include "srf_engine/context.hpp"
#include "srf_engine/sensor/sensor.hpp"

namespace opencr_srf {

class OpenCrDevice;

// Sensor logic layer for OpenCR (IMU).
// OpenCrControl owns the physical device (OpenCrSerial) lifecycle; this only reads and publishes the latest IMU.
class OpenCrImu final : public srf_engine::sensor::Sensor {
 public:
  OpenCrImu(srf_engine::Context& context, OpenCrDevice& opencr, std::string topic = "imu",
            std::string frame_id = "imu_link");

  [[nodiscard]] bool is_connected() const override;
  bool read(double time, double period) override;

 private:
  OpenCrDevice& opencr_;
  std::string topic_;
  std::string frame_id_;
};

}  // namespace opencr_srf
