#include "opencr_srf/nodes/opencr_node.hpp"

#include <utility>

#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_device.hpp"
#include "opencr_srf/opencr_imu.hpp"
#include "srf_engine/control/control_manager.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/util/strings.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"

namespace opencr_srf {

namespace {
bool positive(double value) { return value > 0.0; }
void add_value(srf_engine::msgs::DiagnosticStatus& status, std::string key, std::string value) {
  status.values.push_back(srf_engine::msgs::KeyValue{std::move(key), std::move(value)});
}
}  // namespace

OpenCrNode::OpenCrNode(srf_engine::Context& context, std::unique_ptr<OpenCrDevice> device, std::string name,
                       std::map<std::string, srf_engine::ParamValue> parameters)
    : OpenCrNode(context, *device, std::move(name), std::move(parameters)) {
  owned_ = std::move(device);
}

OpenCrNode::OpenCrNode(srf_engine::Context& context, OpenCrDevice& device, std::string name,
                       std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)), device_(device) {
  const double wheel_radius = declare_parameter<double>("wheel_radius", 0.033, positive);
  const double wheel_separation = declare_parameter<double>("wheel_separation", 0.287, positive);
  const double read_period = declare_parameter<double>("control_read_period", 0.02, positive);
  const double write_period = declare_parameter<double>("control_write_period", 0.02, positive);
  const std::string imu_topic = declare_parameter<std::string>("imu_topic", "imu");
  const std::string imu_frame = declare_parameter<std::string>("imu_frame", "imu_link");
  const double imu_period = declare_parameter<double>("imu_period", 0.02, positive);
  const double diagnostics_period = declare_parameter<double>("diagnostics_period", 1.0, positive);
  data_timeout_ = declare_parameter<double>("data_timeout", 2.0, positive);
  diagnostics_name_ = declare_parameter<std::string>("diagnostics_name", "OpenCR");
  hardware_id_ = declare_parameter<std::string>("hardware_id", "");
  device_.start();
  control_ = std::make_unique<OpenCrControl>(device_, wheel_radius, wheel_separation);
  imu_ = std::make_unique<OpenCrImu>(context, device_, imu_topic, imu_frame);
  if (!context.controls().add(*control_, this->name() + "/control", read_period, write_period)) {
    logger().warn("OpenCrNode: could not register control '%s/control'", this->name().c_str());
  }
  if (!context.sensors().add(*imu_, this->name() + "/imu", imu_period)) {
    logger().warn("OpenCrNode: could not register sensor '%s/imu'", this->name().c_str());
  }
  diagnostics_timer_ = create_timer(diagnostics_period, [this] { publish_diagnostics(); });
}

OpenCrNode::~OpenCrNode() {
  diagnostics_timer_.cancel();
  context().sensors().remove(name() + "/imu");
  context().controls().remove(name() + "/control");
  device_.stop();
}

void OpenCrNode::publish_diagnostics() {
  srf_engine::msgs::DiagnosticStatus status;
  status.name = diagnostics_name_.value();
  status.hardware_id = hardware_id_.value().empty() ? device_.port() : hardware_id_.value();
  const double status_age = device_.status_age();
  const auto board = device_.status();
  if (!device_.is_connected()) {
    status.level = 2;
    status.message = "not connected";
  } else if (!board || status_age > data_timeout_.value()) {
    status.level = 1;
    status.message = board ? "board status is stale" : "no board status yet";
  } else {
    status.level = 0;
    status.message = "ok";
  }
  add_value(status, "connected", device_.is_connected() ? "true" : "false");
  add_value(status, "port", device_.port());
  add_value(status, "bad_lines", std::to_string(device_.bad_lines()));
  add_value(status, "errors", std::to_string(device_.error_count()));
  add_value(status, "last_error", device_.last_error().empty() ? "-" : device_.last_error());
  add_value(status, "status_age", srf_engine::strings::fixed(status_age));
  if (board) {
    add_value(status, "battery", srf_engine::strings::fixed(board->battery_voltage));
    add_value(status, "left_temperature", srf_engine::strings::fixed(board->left_temperature));
    add_value(status, "right_temperature", srf_engine::strings::fixed(board->right_temperature));
    add_value(status, "left_current", srf_engine::strings::fixed(board->left_current));
    add_value(status, "right_current", srf_engine::strings::fixed(board->right_current));
    add_value(status, "uptime_ms", srf_engine::strings::fixed(board->uptime_ms));
  }
  srf_engine::msgs::DiagnosticArray array;
  array.header.stamp = now();
  array.status.push_back(std::move(status));
  publish("diagnostics", std::move(array));
}

}  // namespace opencr_srf
