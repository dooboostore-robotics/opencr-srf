#include "opencr_srf/nodes/opencr_node.hpp"

#include <utility>

#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_base_hardware.hpp"
#include "opencr_srf/opencr_imu_sensor.hpp"
#include "srf_control/control_manager.hpp"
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

OpenCrNode::OpenCrNode(srf_engine::Context& context, srf_control::ControlManager& controls, std::unique_ptr<OpenCrBaseHardware> device, std::string name,
                       std::map<std::string, srf_engine::ParamValue> parameters)
    : OpenCrNode(context, controls, *device, std::move(name), std::move(parameters)) {
  owned_ = std::move(device);
}

OpenCrNode::OpenCrNode(srf_engine::Context& context, srf_control::ControlManager& controls, OpenCrBaseHardware& device, std::string name,
                       std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)), controls_(controls), device_(device) {
  // 주기는 바꾸면 control/imu 를 그 주기로 다시 등록한다 — 둘 다 start/stop 이 없어 시리얼 장치는 다시 열지 않는다.
  // 바퀴 반지름 · 간격은 읽기 전용: 시리얼 장치 (OpenCrHardware) 가 켤 때 받은 자기 값으로 바퀴 명령을 내서, 노드 값만 바꾸면
  // 실제 바퀴 속도와 오도메트리가 조용히 어긋난다 — 보정은 다시 켜서. IMU 토픽 · 프레임도 켤 때 박혀 읽기 전용
  const double wheel_radius = declare_parameter<double>("wheel_radius", 0.033, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}, positive);
  const double wheel_separation = declare_parameter<double>("wheel_separation", 0.287, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}, positive);
  const auto reregister_control = [this](const double&) {
    if (!control_) return;
    const std::string control_name = this->name() + "/control";
    controls_.remove(control_name);
    if (!controls_.add(*control_, control_name, read_period_.value(), write_period_.value())) {
      logger().warn("OpenCrNode: could not re-register control '%s'", control_name.c_str());
    }
  };
  read_period_ = declare_parameter<double>("control_read_period", 0.02, positive, reregister_control);
  write_period_ = declare_parameter<double>("control_write_period", 0.02, positive, reregister_control);
  const srf_engine::msgs::rcl_interfaces::ParameterDescriptor read_only{.read_only = true};
  const std::string imu_topic = declare_parameter<std::string>("imu_topic", "imu", read_only);
  const std::string imu_frame = declare_parameter<std::string>("imu_frame", "imu_link", read_only);
  const double imu_period = declare_parameter<double>("imu_period", 0.02, positive, [this](const double& value) {
    if (!imu_) return;
    const std::string imu_name = this->name() + "/imu";
    this->context().sensors().remove(imu_name);
    if (!this->context().sensors().add(*imu_, imu_name, value)) {
      logger().warn("OpenCrNode: could not re-register sensor '%s'", imu_name.c_str());
    }
  });
  const double diagnostics_period = declare_parameter<double>("diagnostics_period", 1.0, positive, [this](const double& value) {
    diagnostics_timer_.cancel();
    diagnostics_timer_ = create_timer(value, [this] { publish_diagnostics(); });
  });
  data_timeout_ = declare_parameter<double>("data_timeout", 2.0, positive);
  diagnostics_name_ = declare_parameter<std::string>("diagnostics_name", "OpenCR");
  hardware_id_ = declare_parameter<std::string>("hardware_id", "");
  switch_topic(imu_topic, {.parameter = "enable_imu", .warning = "EKF · SLAM 이 자세를 못 받는다"});
  device_.start();
  control_ = std::make_unique<OpenCrControl>(device_, wheel_radius, wheel_separation);
  imu_ = std::make_unique<OpenCrImuSensor>(context, device_, resolve_name(imu_topic), imu_frame, this->name());  // 센서는 Context 로 바로 발행한다: 이름 바꾸기 (remappings) 를 여기서 푼다
  if (!controls_.add(*control_, this->name() + "/control", read_period_.value(), write_period_.value())) {
    logger().warn("OpenCrNode: could not register control '%s/control'", this->name().c_str());
  }
  if (!context.sensors().add(*imu_, this->name() + "/imu", imu_period)) {
    logger().warn("OpenCrNode: could not register sensor '%s/imu'", this->name().c_str());
  }
  diagnostics_timer_ = create_timer(diagnostics_period, [this] { publish_diagnostics(); });
}

OpenCrNode::~OpenCrNode() {
  shutdown();  // 구독 · 타이머 콜백이 아래에서 지우는 멤버를 더 만지지 못하게 (Node::~Node 는 멤버가 사라진 뒤에야 끊는다)
  diagnostics_timer_.cancel();
  context().sensors().remove(name() + "/imu");
  controls_.remove(name() + "/control");
  device_.stop();
}

void OpenCrNode::publish_diagnostics() {
  if (!publishes("diagnostics")) return;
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
