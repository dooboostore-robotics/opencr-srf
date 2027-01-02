#include "opencr_srf/devices/sensor/opencr_imu_sensor.hpp"

#include <utility>

#include "opencr_srf/hardware/opencr_base_hardware.hpp"
#include "srf_engine/qos.hpp"

namespace opencr_srf {

OpenCrImuSensor::OpenCrImuSensor(srf_engine::Context& context, OpenCrBaseHardware& opencr, std::string topic,
                     std::string frame_id, std::string node)
    : srf_engine::device::Sensor(context), opencr_(opencr), topic_(std::move(topic)),
      frame_id_(std::move(frame_id)), node_(std::move(node)) {}

bool OpenCrImuSensor::is_connected() const { return opencr_.is_connected(); }

bool OpenCrImuSensor::read(double time, double period) {
  (void)time;
  (void)period;
  if (auto imu = opencr_.consume_imu()) {
    imu->header.stamp = now();
    imu->header.frame_id = frame_id_;
    if (!topic_.empty()) {
      context().topics().publish<srf_engine::msgs::Imu>(topic_, std::move(*imu), srf_engine::QOS_SENSOR_DATA, node_);
    }
  }
  return opencr_.is_connected();
}

}  // namespace opencr_srf
