#include "opencr_srf/opencr_node.hpp"

#include <utility>

#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_device.hpp"
#include "opencr_srf/opencr_imu.hpp"
#include "srf/control/control_manager.hpp"
#include "srf/sensor/sensor_manager.hpp"

namespace opencr_srf {

namespace {
bool positive(double value) { return value > 0.0; }
}  // namespace

OpenCrNode::OpenCrNode(srf::Context& context, std::unique_ptr<OpenCrDevice> device, std::string name,
                       std::map<std::string, srf::ParamValue> parameters)
    : OpenCrNode(context, *device, std::move(name), std::move(parameters)) {
  owned_ = std::move(device);
}

OpenCrNode::OpenCrNode(srf::Context& context, OpenCrDevice& device, std::string name,
                       std::map<std::string, srf::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)), device_(device) {
  const double wheel_radius = declare_parameter<double>("wheel_radius", 0.033, positive);
  const double wheel_separation = declare_parameter<double>("wheel_separation", 0.287, positive);
  const double read_period = declare_parameter<double>("control_read_period", 0.02, positive);
  const double write_period = declare_parameter<double>("control_write_period", 0.02, positive);
  const std::string imu_topic = declare_parameter<std::string>("imu_topic", "imu");
  const std::string imu_frame = declare_parameter<std::string>("imu_frame", "imu_link");
  const double imu_period = declare_parameter<double>("imu_period", 0.02, positive);
  device_.start();
  control_ = std::make_unique<OpenCrControl>(device_, wheel_radius, wheel_separation);
  imu_ = std::make_unique<OpenCrImu>(context, device_, imu_topic, imu_frame);
  if (!context.controls().add(*control_, this->name() + "/control", read_period, write_period)) {
    logger().warn("OpenCrNode: could not register control '%s/control'", this->name().c_str());
  }
  if (!context.sensors().add(*imu_, this->name() + "/imu", imu_period)) {
    logger().warn("OpenCrNode: could not register sensor '%s/imu'", this->name().c_str());
  }
}

OpenCrNode::~OpenCrNode() {
  context().sensors().remove(name() + "/imu");
  context().controls().remove(name() + "/control");
  device_.stop();
}

}  // namespace opencr_srf
