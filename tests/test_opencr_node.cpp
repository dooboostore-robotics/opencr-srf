// OpenCrNode parameters (ROS 2 rule): wheel calibration and periods take effect at run time without reopening the
// device; the IMU topic is read-only.
#include <atomic>
#include <cmath>
#include <memory>
#include <string>

#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/nodes/torque_node.hpp"
#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_base_hardware.hpp"
#include "srf_control/control_manager.hpp"
#include "srf_engine/sensor/sensor_manager.hpp"
#include "srf_engine/time/time.hpp"
#include "test_framework.hpp"

namespace {

class FakeOpenCr final : public opencr_srf::OpenCrBaseHardware {
 public:
  std::atomic<int> starts{0}, stops{0}, ticks{0}, imu_reads{0};
  std::atomic<double> linear_x{0.0};
  std::optional<srf_engine::msgs::Imu> imu;  // what every IMU read returns
  void start() override { ++starts; }
  void stop() override { ++stops; }
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return true; }
  void send_wheels(const srf_engine::msgs::Twist& command) override { linear_x = command.linear.x; }
  void send_arm(const std::array<double, 5>&) override {}
  std::optional<bool> arm, wheel;  // torque as last sent
  double age = 0.0;                // s since the last board status
  void send_arm_torque(bool on) override { arm = on; }
  void send_wheel_torque(bool) override {}  // a board that does not obey
  [[nodiscard]] std::optional<bool> arm_torque() const override { return arm; }
  [[nodiscard]] std::optional<bool> wheel_torque() const override { return wheel; }
  void buzzer(int, int) override {}
  void send_arm_reboot(const std::array<bool, 5>&) override {}
  void tick() override { ++ticks; }
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override {
    ++imu_reads;
    return imu;
  }
  [[nodiscard]] opencr_srf::ArmStatus arm_status() const override { return {}; }
  [[nodiscard]] double left_position() const override { return 0.0; }
  [[nodiscard]] double right_position() const override { return 0.0; }
  [[nodiscard]] double left_velocity() const override { return 0.0; }
  [[nodiscard]] double right_velocity() const override { return 0.0; }
  [[nodiscard]] std::optional<opencr_srf::BoardStatus> status() const override { return std::nullopt; }
  [[nodiscard]] double status_age() const override { return age; }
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
  srf_control::ControlManager controls(context);
  opencr_srf::OpenCrNode node(context, controls, board);
  srf_engine::Node client(context, "opencr_param_client");
  for (const auto& command : node.control().export_command_interfaces())
    if (command->name() == "wheel_left_joint/velocity" || command->name() == "wheel_right_joint/velocity") command->set(10.0);
  CHECK(context.sensors().start());
  CHECK(controls.start());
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
  controls.stop();
  context.sensors().stop();
  context.shutdown();
}

SRF_TEST(opencr_node_imu_topic_can_be_remapped) {
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  options.remappings = {{"imu", "imu_base"}};
  srf_engine::Context context(options);
  FakeOpenCr board;
  board.imu.emplace();
  std::atomic<int> received{0};
  auto subscription = context.topics().subscribe<srf_engine::msgs::Imu>("imu_base", [&](const srf_engine::msgs::Imu&) { ++received; });
  srf_control::ControlManager controls(context);
  opencr_srf::OpenCrNode node(context, controls, board);
  CHECK(context.sensors().start());
  for (int i = 0; i < 20; ++i) time->advance(0.01);
  CHECK(received.load() >= 5);
  context.sensors().stop();
  context.shutdown();
}

// The IMU topic can be switched off and on while the board keeps running (the sensor publishes through Context)
SRF_TEST(opencr_node_imu_can_be_switched_off) {
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  FakeOpenCr board;
  board.imu.emplace();
  std::atomic<int> received{0};
  auto subscription = context.topics().subscribe<srf_engine::msgs::Imu>("imu", [&](const srf_engine::msgs::Imu&) { ++received; });
  srf_control::ControlManager controls(context);
  opencr_srf::OpenCrNode node(context, controls, board);
  CHECK(context.sensors().start());
  const auto run = [&] { for (int i = 0; i < 20; ++i) time->advance(0.01); return received.exchange(0); };
  CHECK(run() >= 5);
  node.set_parameter("enable_imu", false);
  const int reads = board.imu_reads.load();
  CHECK_EQ(0, run());
  CHECK(board.imu_reads.load() > reads);  // the board is still read
  node.set_parameter("enable_imu", true);
  CHECK(run() >= 5);
  context.sensors().stop();
  context.shutdown();
}

SRF_TEST(torque_node_switches_and_reports_unknown_when_the_board_is_silent) {
  auto time = std::make_shared<srf_engine::SimulatedTimeSource>();
  srf_engine::Context::Options options;
  options.time_source = time;
  srf_engine::Context context(options);
  FakeOpenCr board;
  std::string arm, wheel;
  auto arm_state = context.topics().subscribe<srf_engine::msgs::String>("arm/torque_state", [&](const srf_engine::msgs::String& m) { arm = m.data; });
  auto wheel_state = context.topics().subscribe<srf_engine::msgs::String>("wheel/torque_state", [&](const srf_engine::msgs::String& m) { wheel = m.data; });
  opencr_srf::TorqueNode node(context, board);
  const auto run = [&] { for (int i = 0; i < 10; ++i) time->advance(0.01); };
  const auto set = [&](const char* service, bool on) {
    return context.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(service, {on}).success;
  };
  run();
  CHECK_EQ(std::string("unknown"), arm);  // nothing sent yet
  CHECK(set("arm/set_torque", false));
  run();
  CHECK_EQ(std::string("off"), arm);
  CHECK(set("arm/set_torque", true));
  run();
  CHECK_EQ(std::string("on"), arm);
  CHECK(!set("wheel/set_torque", false));  // the board did not take it
  CHECK_EQ(std::string("unknown"), wheel);
  board.age = 0.2;  // older than data_timeout: the last value no longer counts
  run();
  CHECK_EQ(std::string("unknown"), arm);
  context.shutdown();
}
