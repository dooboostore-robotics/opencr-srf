// OpenCrNode parameters (ROS 2 rule): wheel calibration and periods take effect at run time without reopening the
// device; the IMU topic is read-only.
#include <atomic>
#include <cmath>
#include <memory>
#include <string>

#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_device.hpp"
#include "srf_engine/control/control_manager.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"
#include "srf_engine/time/time.hpp"
#include "test_framework.hpp"

namespace {

class FakeOpenCr final : public opencr_srf::OpenCrDevice {
 public:
  std::atomic<int> starts{0}, stops{0}, ticks{0}, imu_reads{0};
  std::atomic<double> linear_x{0.0};
  void start() override { ++starts; }
  void stop() override { ++stops; }
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  void write(const srf_engine::msgs::Twist& command) override { linear_x = command.linear.x; }
  void write_arm(const std::array<double, 5>&) override {}
  void set_arm_torque(bool) override {}
  void buzzer(int, int) override {}
  void reboot_arm(const std::array<bool, 5>&) override {}
  void tick() override { ++ticks; }
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override {
    ++imu_reads;
    return std::nullopt;
  }
  [[nodiscard]] opencr_srf::ArmStatus arm_status() const override { return {}; }
  [[nodiscard]] double left_position() const override { return 0.0; }
  [[nodiscard]] double right_position() const override { return 0.0; }
  [[nodiscard]] double left_velocity() const override { return 0.0; }
  [[nodiscard]] double right_velocity() const override { return 0.0; }
  [[nodiscard]] std::optional<opencr_srf::BoardStatus> status() const override { return std::nullopt; }
  [[nodiscard]] double status_age() const override { return 0.0; }
  [[nodiscard]] std::uint64_t error_count() const override { return 0; }
  [[nodiscard]] std::uint64_t bad_lines() const override { return 0; }
  [[nodiscard]] std::string last_error() const override { return {}; }
  [[nodiscard]] const std::string& port() const override { return port_; }

 private:
  std::string port_ = "fake";
};

namespace rcl = srf_engine::msgs::rcl_interfaces;
rcl::Parameter double_parameter(const char* name, double value) {
  rcl::Parameter p;
  p.name = name;
  p.value.type = static_cast<std::uint8_t>(rcl::ParameterType::Double);
  p.value.double_value = value;
  return p;
}

}  // namespace

SRF_TEST(opencr_node_calibration_and_periods_live_imu_topic_read_only) {
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  FakeOpenCr board;
  opencr_srf::OpenCrNode node(context, board);
  srf_engine::Node client(context, "opencr_param_client");
  for (const auto& command : node.control().export_command_interfaces())
    if (command->name() == "wheel_left_joint/velocity" || command->name() == "wheel_right_joint/velocity") command->set(10.0);
  CHECK(context.sensors().start());
  CHECK(context.controls().start());
  const auto run_one_second = [&] {
    board.ticks = 0, board.imu_reads = 0;
    for (int i = 0; i < 200; ++i) time->advance(0.005);
  };
  run_one_second();  // defaults: write and IMU at 50 Hz, wheel radius 0.033
  CHECK(board.ticks.load() <= 52);
  CHECK(board.imu_reads.load() <= 52);
  CHECK_NEAR(10.0 * 0.033, board.linear_x.load(), 1e-9);

  rcl::SetParametersRequest request;
  request.parameters = {double_parameter("control_write_period", 0.01), double_parameter("imu_period", 0.01),
                        double_parameter("diagnostics_period", 0.25), double_parameter("wheel_radius", 0.05)};
  rcl::Parameter topic;
  topic.name = "imu_topic";
  topic.value.type = static_cast<std::uint8_t>(rcl::ParameterType::String);
  topic.value.string_value = "other";
  request.parameters.push_back(topic);
  const auto response = client.call_service<rcl::SetParametersRequest, rcl::SetParametersResponse>("opencr/set_parameters", request);
  CHECK_EQ(5U, response.results.size());
  if (response.results.size() == 5) {
    for (int i = 0; i < 3; ++i) CHECK(response.results[i].successful);
    CHECK(!response.results[3].successful);  // wheel_radius: read-only (the serial device keeps its own copy)
    CHECK(!response.results[4].successful);  // imu_topic: read-only
  }
  run_one_second();  // 100 Hz now
  CHECK(board.ticks.load() >= 90);
  CHECK(board.imu_reads.load() >= 90);
  CHECK_NEAR(10.0 * 0.033, board.linear_x.load(), 1e-9);  // wheel radius unchanged
  bool found = false;
  for (const auto& timer : context.timers().stats())
    if (std::abs(timer.period - 0.25) < 1e-9) found = true;
  CHECK(found);
  CHECK_EQ(1, board.starts.load());  // the device was never reopened
  CHECK_EQ(0, board.stops.load());
  context.controls().stop();
  context.sensors().stop();
  context.shutdown();
}
