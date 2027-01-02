// The E-STOP: once pressed nothing moves a motor, whichever way the command comes; after the reset only new commands do.
// ReleaseTorque takes all torque away, HoldTorque holds.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <limits>
#include <mutex>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "opencr_srf/nodes/e_stop_node.hpp"
#include "opencr_srf/nodes/torque_node.hpp"
#include "opencr_srf/hardware/opencr_base_hardware.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "e_stop_reset.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
using srf_engine::hardware::EStop;
using srf_engine::msgs::String;
using srf_engine::msgs::TriggerResponse;
using srf_engine::msgs::Twist;

namespace {
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
using Joints = std::array<double, 5>;

// A board that writes down what reaches its motors
class Board final : public opencr_srf::OpenCrBaseHardware {
 public:
  std::atomic<double> speed{0.0};
  std::atomic<int> reboots{0};
  std::atomic<bool> connected{true};
  std::string torque_lines;
  std::array<int, 5> torque{1, 1, 1, 1, 1};  // a test may set it; the functions below too
  std::atomic<int> wheels{1};
  opencr_srf::ArmStatus arm;
  Joints told() const {  // the last target of every joint, as the motors keep it
    std::lock_guard<std::mutex> lock(mutex_);
    return told_;
  }
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return connected; }
  [[nodiscard]] std::optional<bool> arm_torque() const override { return true; }
  [[nodiscard]] std::optional<bool> wheel_torque() const override { return wheels < 0 ? std::nullopt : std::optional<bool>(wheels > 0); }
  [[nodiscard]] std::array<int, 5> arm_torque_joints() const override { return torque; }
  void buzzer(int, int) override {}
  void tick() override {}
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override { return std::nullopt; }
  [[nodiscard]] opencr_srf::ArmStatus arm_status() const override { return arm; }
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

 protected:
  void send_wheels(const Twist& command) override { speed = std::abs(command.linear.x) + std::abs(command.angular.z); }
  void send_arm(const Joints& position) override {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < 5; ++i)
      if (std::isfinite(position[i])) told_[i] = position[i];
  }
  void send_arm_reboot(const std::array<bool, 5>&) override { ++reboots; }
  void send_arm_torque(bool on) override { torque_lines += on ? "A1 " : "A0 ", torque.fill(on ? 1 : 0); }
  void send_arm_torque_joints(const std::array<int, 5>& on) override {
    torque_lines += "J";
    for (std::size_t i = 0; i < on.size(); ++i) {
      torque_lines += on[i] < 0 ? "-" : on[i] > 0 ? "1" : "0";
      if (on[i] >= 0) torque[i] = on[i];
    }
    torque_lines += " ";
  }
  void send_wheel_torque(bool on) override { torque_lines += on ? "W1 " : "W0 ", wheels = on ? 1 : 0; }

 private:
  mutable std::mutex mutex_;
  Joints told_{kNaN, kNaN, kNaN, kNaN, kNaN};
  std::string port_ = "board";
};

Twist forward(double speed) {
  Twist twist;
  twist.linear.x = speed;
  return twist;
}

bool wait_for(const std::function<bool()>& done) {
  for (int i = 0; i < 500; ++i) {
    if (done()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

TriggerResponse call(srf_engine::Context& context, const char* service, const srf_engine::net::AppFilter& to = {}, const std::string& level = "") {
  return context.services().call<String, TriggerResponse>(service, String{level}, to);
}

std::string read_file(const std::string& name) {
  std::ifstream in(std::string(OPENCR_SRF_SOURCE_DIR) + "/" + name);
  std::ostringstream text;
  text << in.rdbuf();
  return text.str();
}
}  // namespace

SRF_TEST(e_stop_hold_stays_until_the_reset) {
  Board board;
  board.arm.present = true;
  board.arm.position = {0.1, 0.2, 0.3, 0.4, 0.012};  // the fingers are stopped by an object: told to close further
  board.write(forward(0.2));
  board.write_arm({1.0, 1.0, 1.0, 1.0, -0.01});
  board.e_stop(EStop::HoldTorque);
  const Joints held{0.1, 0.2, 0.3, 0.4, -0.01};  // the pose of the press, and the grip as it was
  CHECK(board.speed.load() == 0.0);
  CHECK(board.told() == held);
  board.arm.position = {0.15, 0.25, 0.35, 0.45, 0.012};
  board.e_stop(EStop::HoldTorque);  // pressed again
  for (int i = 0; i < 20; ++i) {
    board.write(forward(0.2));
    board.write_arm({1.0 + i * 0.1, 1.0, 1.0, 1.0, 0.02});
    CHECK(!board.reboot_arm({true, true, true, true, true}));
    CHECK(board.speed.load() == 0.0);
    CHECK(board.told() == held);
  }
  CHECK_EQ(0, board.reboots.load());

  board.e_stop_reset();
  for (int i = 0; i < 40; ++i) board.write_arm({2.9 - i * 0.05, 1.0, 1.0, 1.0, 0.02});  // an arm target that still streams is not a new one
  CHECK(board.told() == held);
  for (int i = 0; i < 12; ++i) board.write_arm({2.9, 1.0, 1.0, 1.0, 0.02});  // the controller goes on repeating its last command
  CHECK(board.told() == held);
  board.write_arm({0.5, 1.0, 1.0, 1.0, 0.02});  // a new command, for one joint
  CHECK(board.told() == (Joints{0.5, 0.2, 0.3, 0.4, -0.01}));
  for (const double speed : {0.2, 0.21, 0.15, -0.1, 0.2}) {  // a stick that was never let go trembles, a drive that still runs changes its speed
    board.write(forward(speed));
    CHECK(board.speed.load() == 0.0);
  }
  board.write(forward(0.0));
  board.write(forward(0.2));
  CHECK_NEAR(0.2, board.speed.load(), 1e-9);
  CHECK(board.reboot_arm({true, false, false, false, false}));
}

SRF_TEST(e_stop_hold_without_an_arm_pose_sends_the_arm_nothing) {
  Board board;  // no M line yet: the pose reads 0
  board.write_arm({1.0, 1.0, 1.0, 1.0, 0.0});
  board.e_stop(EStop::HoldTorque);
  board.write_arm({2.0, 2.0, 2.0, 2.0, 0.0});
  CHECK(board.told() == (Joints{1.0, 1.0, 1.0, 1.0, 0.0}));
}

// Several threads write while the button is pressed: no command may slip out after e_stop() has returned
// A zero that came while it was on is enough: the first command of a new drive passes. A stick pushed again before the reset does not
SRF_TEST(e_stop_reset_waits_for_one_zero_wheel_command) {
  Board board;
  board.write(forward(0.2));
  board.e_stop();
  board.write(forward(0.2));
  board.write(forward(0.0));  // the canceled drive ends, or the controller has not heard a cmd_vel for 0.5 s
  board.e_stop_reset();
  board.write(forward(0.1));
  CHECK_NEAR(0.1, board.speed.load(), 1e-9);

  board.e_stop();
  board.write(forward(0.0));
  board.write(forward(0.1));
  CHECK(board.speed.load() == 0.0);
  board.e_stop_reset();
  board.write(forward(0.12));
  CHECK(board.speed.load() == 0.0);
}

SRF_TEST(e_stop_lets_no_command_slip_out) {
  Board board;
  std::atomic<bool> done{false};
  std::vector<std::thread> writers;
  for (int i = 0; i < 3; ++i)
    writers.emplace_back([&] {
      for (int n = 0; !done; ++n) board.write(forward(n % 2 == 0 ? 0.2 : 0.0));  // with zeros, as nothing passes after a reset before one
    });
  for (int i = 0; i < 200; ++i) {
    CHECK(wait_for([&] { return board.speed.load() > 0.0; }));
    board.e_stop();
    for (int look = 0; look < 20; ++look) CHECK(board.speed.load() == 0.0);
    board.e_stop_reset();
  }
  done = true;
  for (auto& writer : writers) writer.join();
}

SRF_TEST(e_stop_node_ends_goals_and_none_comes_back) {
  srf_engine::Context context;
  Board board;
  srf_engine::Node robot(context, "robot");
  std::atomic<int> running{0}, finished{0}, stops{0};
  std::atomic<bool> told_on{false};
  srf_engine::ActionServer<String, String, String> server(context, "drive", [&](srf_engine::ServerGoalHandle<String, String>& handle) {
    ++running;
    for (int i = 0; i < 1000 && !handle.is_cancel_requested(); ++i) {
      board.write(forward(0.2));
      std::this_thread::sleep_for(5ms);
    }
    --running;
    ++finished;
    return String{};
  });
  robot.subscribe<String>("trajectory_execution_event", [&](const String& event) { stops += event.data == "stop"; });
  opencr_srf::EStopNode e_stop(context, board);
  robot.subscribe<srf_engine::msgs::Bool>("hardware/e_stop", [&](const srf_engine::msgs::Bool& on) { told_on = on.data; }, srf_engine::QOS_LATCHED);
  srf_engine::ActionClient<String, String, String> client(context, "drive");

  CHECK(!board.e_stop_level());  // a robot starts with the E-STOP off
  auto first = client.send_goal(String{});
  CHECK(wait_for([&] { return board.speed.load() > 0.0; }));
  CHECK(call(context, "hardware/e_stop_trigger").success);
  CHECK(board.speed.load() == 0.0);
  CHECK(wait_for([&] { return running == 0 && told_on && stops > 0; }));

  auto second = client.send_goal(String{});  // started while the E-STOP is on: ends by itself, and is not there after the reset
  CHECK(wait_for([&] { return finished == 2; }));
  CHECK(board.speed.load() == 0.0);
  auto third = client.send_goal(String{});
  CHECK(wait_for([&] { return reset(context).success; }));  // refused until the third has ended
  CHECK(wait_for([&] { return running == 0 && !told_on; }));
  board.write(Twist{});
  std::this_thread::sleep_for(700ms);
  CHECK(board.speed.load() == 0.0);
  CHECK(!board.e_stop_level());
  auto fourth = client.send_goal(String{});  // a new goal of a person drives
  CHECK(wait_for([&] { return board.speed.load() > 0.0; }));
  context.shutdown();
}

SRF_TEST(e_stop_topic_does_not_press_or_reset) {
  srf_engine::Context context;
  Board board;
  opencr_srf::EStopNode e_stop(context, board);
  srf_engine::Node replay(context, "replay");
  replay.publish("hardware/e_stop", srf_engine::msgs::Bool{true}, srf_engine::QOS_LATCHED);
  std::this_thread::sleep_for(100ms);
  CHECK(!board.e_stop_level());
  CHECK(call(context, "hardware/e_stop_trigger").success);
  replay.publish("hardware/e_stop", srf_engine::msgs::Bool{false}, srf_engine::QOS_LATCHED);
  std::this_thread::sleep_for(100ms);
  CHECK(board.e_stop_level().has_value());
  context.shutdown();
}

// A button or a node that only sends. Anything but "1" takes the torque away
SRF_TEST(e_stop_signal_topic_presses) {
  srf_engine::Context context;
  Board board;
  opencr_srf::EStopNode e_stop(context, board);
  for (const auto& [sent, level] : std::vector<std::pair<std::string, EStop>>{{"1", EStop::HoldTorque}, {"", EStop::ReleaseTorque}, {"0", EStop::ReleaseTorque}, {"7", EStop::ReleaseTorque}, {"x", EStop::ReleaseTorque}}) {
    context.topics().publish(opencr_srf::E_STOP_SIGNAL_TOPIC_NAME, String{sent}, srf_engine::QOS_DEFAULT);
    CHECK(wait_for([&, level = level] { return board.e_stop_level() == level; }));
    CHECK(wait_for([&] { return reset(context).success; }) && !board.e_stop_level());
  }
  context.shutdown();
}

SRF_TEST(e_stop_pressed_during_a_reset_stays_on) {
  srf_engine::Context context;
  Board board;
  opencr_srf::EStopNode e_stop(context, board);
  std::atomic<bool> press{false};
  std::this_thread::sleep_for(50ms);
  auto slow = context.services().create_service<srf_engine::CancelGoalRequest, srf_engine::CancelGoalResponse>("slow/cancel_goal", [&](const srf_engine::CancelGoalRequest&) {
    if (press.exchange(false)) (void)call(context, "hardware/e_stop_trigger");
    return srf_engine::CancelGoalResponse{false};
  });
  CHECK(call(context, "hardware/e_stop_trigger").success);
  std::this_thread::sleep_for(250ms);
  press = true;
  // The 0.5 s timer may take the press: then it came before the reset and the reset is right to go through
  const auto answer = reset(context);
  CHECK_EQ(!answer.success, board.e_stop_level().has_value());
  CHECK(!answer.success);
  slow.destroy();
  context.shutdown();
}

// A service that takes long (a map save) and a goal that is slow to cancel hold up no press
SRF_TEST(e_stop_press_does_not_wait) {
  srf_engine::Context::Options o;
  o.name = o.network.name = "robot", o.network.host = "127.0.0.1", o.network.port = 0, o.network.announce = false, o.network.security = false;
  srf_engine::Context robot(o);
  o.name = o.network.name = "viz", o.network.add_server("127.0.0.1", robot.peer_network()->port());
  srf_engine::Context viz(o);
  o.name = o.network.name = "other";
  srf_engine::Context other(o);
  Board board;
  opencr_srf::EStopNode e_stop(robot, board);
  std::atomic<bool> go{false}, saving{false};
  auto save = robot.services().create_service<String, String>("map/save", [&](const String& in) {
    saving = true;
    while (!go) std::this_thread::sleep_for(5ms);
    return in;
  });
  std::atomic<int> cancels{0};
  auto cancel = robot.services().create_service<srf_engine::CancelGoalRequest, srf_engine::CancelGoalResponse>("slow/cancel_goal", [&](const srf_engine::CancelGoalRequest&) {
    ++cancels;
    while (!go) std::this_thread::sleep_for(5ms);
    return srf_engine::CancelGoalResponse{false};
  });
  CHECK(wait_for([&] { return viz.services().owners("hardware/e_stop_trigger").size() == 1 && other.services().owners("map/save").size() == 1; }));
  std::thread busy([&] {
    try {
      (void)other.services().call<String, String>("map/save", {});
    } catch (const std::exception&) {
    }
  });
  CHECK(wait_for([&] { return saving.load(); }));
  CHECK(call(viz, "hardware/e_stop_trigger").success);
  CHECK(wait_for([&] { return cancels == 1; }));  // the node itself
  std::atomic<bool> went_through{false};
  std::thread stuck([&, press = heard_press(robot)] { went_through = reset(robot, press).success; });
  CHECK(wait_for([&] { return cancels == 2; }));  // the reset is stuck there too, and now a press comes
  double worst = 0.0;
  for (int i = 0; i < 10; ++i) {  // the first one ends the goals: the next ones come while that is stuck
    board.e_stop_reset();
    const auto start = std::chrono::steady_clock::now();
    CHECK(call(viz, "hardware/e_stop_trigger").success);
    worst = std::max(worst, std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
    CHECK(board.e_stop_level().has_value());
    std::this_thread::sleep_for(50ms);
  }
  std::printf("  press answered after %.1f ms at worst\n", worst * 1000.0);
  CHECK(worst < 0.1);
  go = true;
  busy.join(), stuck.join();
  CHECK(!went_through && board.e_stop_level().has_value());
}

// The app ends while the node still cancels goals: the node waits for that, or it would run on in a node that is gone
SRF_TEST(e_stop_node_waits_for_its_own_work_when_it_goes) {
  srf_engine::Context context;
  Board board;
  std::atomic<bool> canceling{false}, done{false};
  auto cancel = context.services().create_service<srf_engine::CancelGoalRequest, srf_engine::CancelGoalResponse>("slow/cancel_goal", [&](const srf_engine::CancelGoalRequest&) {
    canceling = true;
    std::this_thread::sleep_for(300ms);
    done = true;
    return srf_engine::CancelGoalResponse{false};
  });
  {
    opencr_srf::EStopNode e_stop(context, board);
    CHECK(call(context, "hardware/e_stop_trigger").success);
    CHECK(wait_for([&] { return canceling.load(); }));
    done = false;
  }
  CHECK(done);
}

// A canceled goal that has not ended would drive on after the reset
SRF_TEST(e_stop_reset_waits_for_the_goals_to_end) {
  srf_engine::Context context;
  Board board;
  opencr_srf::EStopNode e_stop(context, board);
  std::atomic<bool> end{false};
  srf_engine::ActionServer<String, String, String> server(context, "drive", [&](srf_engine::ServerGoalHandle<String, String>&) {
    while (!end) board.write(forward(0.2)), std::this_thread::sleep_for(5ms);
    return String{};
  });
  srf_engine::ActionClient<String, String, String> client(context, "drive");
  auto goal = client.send_goal(String{});
  CHECK(wait_for([&] { return board.speed.load() > 0.0; }));
  CHECK(call(context, "hardware/e_stop_trigger").success);
  const auto refused = reset(context);
  CHECK(!refused.success);
  CHECK_EQ(std::string("still ending: drive"), refused.message);
  CHECK(board.e_stop_level().has_value());
  end = true;
  CHECK(wait_for([&] { return reset(context).success; }));
  context.shutdown();
}

// Pressed while it is on already: a reset that was sent before that does not count any more, and one that names no press never does
SRF_TEST(e_stop_reset_is_for_one_press) {
  srf_engine::Context context;
  Board board;
  opencr_srf::EStopNode e_stop(context, board);
  CHECK(call(context, "hardware/e_stop_trigger").success);
  const std::string first = heard_press(context);
  CHECK(call(context, "hardware/e_stop_trigger").success);
  const std::string second = heard_press(context);
  CHECK(!first.empty() && first != second);
  CHECK(!reset(context, first).success && !reset(context, "").success && board.e_stop_level().has_value());
  CHECK_EQ(std::string("E-STOP was pressed again"), reset(context, first).message);
  CHECK(reset(context, second).success && !board.e_stop_level());
  CHECK(call(context, "hardware/e_stop_trigger").success);
  CHECK(!reset(context, second).success && board.e_stop_level().has_value());
  context.shutdown();
}

// The app starts again and is pressed again: a reset from before the restart does not fit by chance
SRF_TEST(e_stop_reset_from_before_a_restart_does_not_count) {
  Board board;
  std::string old;
  for (const bool restarted : {false, true}) {
    srf_engine::Context context;
    opencr_srf::EStopNode e_stop(context, board);
    CHECK(call(context, "hardware/e_stop_trigger").success);
    if (restarted) CHECK(!reset(context, old).success && board.e_stop_level().has_value());
    old = heard_press(context);
    context.shutdown();
  }
}

// Press and reset at the same moment: whatever the order, a press that was answered holds
SRF_TEST(e_stop_no_press_slips_in_between_the_check_and_the_reset) {
  srf_engine::Context context;
  Board board;
  opencr_srf::EStopNode e_stop(context, board);
  int off = 0, went_through = 0;
  for (int i = 0; i < 2000; ++i) {
    (void)call(context, "hardware/e_stop_trigger");
    const std::string press = heard_press(context);
    std::atomic<bool> go{false};
    std::thread other([&] {
      while (!go) std::this_thread::yield();
      went_through += reset(context, press).success ? 1 : 0;
    });
    go = true;
    for (int k = 0; k < i % 40; ++k) std::this_thread::yield();
    (void)call(context, "hardware/e_stop_trigger");
    other.join();
    off += board.e_stop_level() ? 0 : 1;
  }
  std::printf("  %d of 2000 resets came first, ended off %d\n", went_through, off);
  CHECK_EQ(0, off);
  context.shutdown();
}

// Without torque the arm falls and the robot rolls
SRF_TEST(e_stop_hold_refuses_to_switch_the_torque_off) {
  srf_engine::Context context;
  Board board;
  opencr_srf::EStopNode e_stop(context, board);
  opencr_srf::TorqueNode torque(context, board);
  board.e_stop(EStop::HoldTorque);
  for (const char* service : {"arm/set_torque", "wheel/set_torque"}) {
    const auto answer = context.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(service, {false});
    CHECK(!answer.success && answer.message == opencr_srf::TORQUE_REFUSED);
  }
  CHECK(!board.set_arm_torque_joints({-1, 1, 0, -1, -1}));
  CHECK_EQ(std::string(), board.torque_lines);
  // Switching on: a joint that is on is left alone (the gripper would lose its grip), one that may be on is refused
  CHECK(board.set_arm_torque(true) && board.set_arm_torque_joints({-1, 1, -1, -1, 1}));
  CHECK_EQ(std::string(), board.torque_lines);
  board.torque = {-1, 1, 0, 0, -1};
  CHECK(!board.set_arm_torque(true) && !board.set_arm_torque_joints({-1, -1, 1, -1, 1}));
  CHECK_EQ(std::string(), board.torque_lines);
  board.torque = {1, 0, 0, 1, 1};
  CHECK(board.set_arm_torque(true));
  board.torque = {0, 0, 0, 0, 0};
  CHECK(board.set_arm_torque(true) && board.set_wheel_torque(true));
  board.e_stop_reset();
  CHECK(board.set_arm_torque(false) && board.set_wheel_torque(false) && board.set_arm_torque_joints({0, -1, -1, -1, -1}));
  CHECK_EQ(std::string("J-11-- A1 W1 A0 W0 J0---- "), board.torque_lines);
  context.shutdown();
}

SRF_TEST(e_stop_lets_everything_go_and_the_reset_gives_it_back) {
  srf_engine::Context context;
  Board board;
  opencr_srf::EStopNode e_stop(context, board);
  opencr_srf::TorqueNode torque(context, board);
  board.arm.present = true;
  board.write(forward(0.2));
  board.write_arm({1.0, 1.0, 1.0, 1.0, -0.01});
  CHECK(call(context, "hardware/e_stop_trigger").success);
  CHECK(board.speed.load() == 0.0);
  CHECK_EQ(std::string("W0 A0 "), board.torque_lines);
  for (const char* service : {"arm/set_torque", "wheel/set_torque"}) {
    const auto on = context.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(service, {true});
    CHECK(!on.success && on.message == opencr_srf::TORQUE_REFUSED);
  }
  CHECK(!board.set_arm_torque_joints({-1, 1, -1, -1, -1}) && !board.reboot_arm({true, true, true, true, true}));
  for (int i = 0; i < 20; ++i) board.write(forward(0.2)), board.write_arm({2.0 + i * 0.1, 1.0, 1.0, 1.0, 0.0});
  CHECK(board.speed.load() == 0.0 && board.told()[0] == 1.0);
  CHECK_EQ(std::string("W0 A0 "), board.torque_lines);  // not at every write

  std::this_thread::sleep_for(std::chrono::milliseconds(550));  // but again every 0.5 s: a motor may have missed it, a board that was plugged in again has its torque on
  board.write(forward(0.2)), board.write(forward(0.2));
  CHECK_EQ(std::string("W0 A0 W0 A0 "), board.torque_lines);

  board.torque_lines.clear();
  CHECK(reset(context).success);
  CHECK_EQ(std::string("W1 A1 "), board.torque_lines);
  board.write(forward(0.2)), board.write_arm({3.9, 1.0, 1.0, 1.0, 0.0});  // what still streams moves nothing
  CHECK(board.speed.load() == 0.0 && board.told()[0] == 1.0);
  context.shutdown();
}

// A leader arm that a person holds, a wheel that is pushed by hand: what had no torque does not get it from the reset
SRF_TEST(e_stop_reset_leaves_off_what_was_off) {
  Board board;
  board.arm.present = true;
  board.torque = {0, 0, 1, 1, 1}, board.wheels = 0;
  board.e_stop();
  CHECK(board.set_arm_torque_joints({-1, -1, 0, -1, -1}));  // switched off while it is on: stays off
  board.torque_lines.clear();
  board.e_stop_reset();
  CHECK_EQ(std::string("J---11 "), board.torque_lines);
  board.e_stop();
  CHECK(board.set_arm_torque(false) && board.set_wheel_torque(false));
  board.torque_lines.clear();
  board.e_stop_reset();
  CHECK_EQ(std::string(), board.torque_lines);
}

SRF_TEST(e_stop_release_goes_over_hold_and_not_back) {
  srf_engine::Context context;
  Board board;
  opencr_srf::EStopNode e_stop(context, board);
  board.arm.present = true;
  board.arm.position = {0.1, 0.2, 0.3, 0.4, 0.012};
  CHECK(call(context, "hardware/e_stop_trigger", {}, "1").success && board.e_stop_level() == EStop::HoldTorque);
  CHECK(board.told()[0] == 0.1 && board.torque_lines.empty());
  CHECK(call(context, "hardware/e_stop_trigger").success && board.e_stop_level() == EStop::ReleaseTorque);
  CHECK_EQ(std::string("W0 A0 "), board.torque_lines);
  CHECK(call(context, "hardware/e_stop_trigger", {}, "1").success && board.e_stop_level() == EStop::ReleaseTorque);
  CHECK_EQ(std::string("W0 A0 "), board.torque_lines);
  board.arm.position = {0.5, 0.6, 0.7, 0.8, 0.0};  // it has fallen
  CHECK(reset(context).success && !board.e_stop_level());
  CHECK_EQ(std::string("W0 A0 W1 A1 "), board.torque_lines);
  context.shutdown();
}

SRF_TEST(e_stop_of_the_device_itself_is_a_press_with_its_own_name) {
  struct Guarded final : srf_engine::hardware::Hardware {
    void start() override {}
    void stop() override {}
    void connect() override {}
    void disconnect() override {}
    bool is_connected() const override { return true; }
    void e_stop(srf_engine::hardware::EStop level) override { std::lock_guard<std::mutex> lock(mutex); on = level; }
    void e_stop_reset() override { std::lock_guard<std::mutex> lock(mutex); on.reset(); }
    std::optional<srf_engine::hardware::EStop> e_stop_level() const override { std::lock_guard<std::mutex> lock(mutex); return on; }
    mutable std::mutex mutex;
    std::optional<srf_engine::hardware::EStop> on;
  } device;
  srf_engine::Context context;
  opencr_srf::EStopNode node(context, device);
  device.e_stop(srf_engine::hardware::EStop::HoldTorque);  // a person
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  const auto first = heard_press(context);
  CHECK(!first.empty());
  CHECK(reset(context, first).success);
  device.e_stop(srf_engine::hardware::EStop::HoldTorque);  // the guard, a moment later
  CHECK(!reset(context, first).success);  // the reset of the screen that has not seen it
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  const auto second = heard_press(context);
  CHECK(second != first);
  CHECK(reset(context, second).success);
  CHECK(!device.e_stop_level());
}

// A lidar has nothing to stop, and says so
SRF_TEST(e_stop_of_a_device_without_one) {
  struct Lidar final : srf_engine::hardware::Hardware {
    void start() override {}
    void stop() override {}
    void connect() override {}
    void disconnect() override {}
    [[nodiscard]] bool is_connected() const override { return true; }
  } lidar;
  srf_engine::Context context;
  opencr_srf::EStopNode e_stop(context, lidar);
  CHECK(!call(context, "hardware/e_stop_trigger").success);
  context.shutdown();
}

SRF_TEST(e_stop_says_when_there_is_no_board) {
  srf_engine::Context context;
  Board board;
  board.connected = false;
  opencr_srf::EStopNode e_stop(context, board);
  const auto answer = call(context, "hardware/e_stop_trigger");
  CHECK(!answer.success && answer.message == "E-STOP is on, but the board is not connected");
  CHECK(!reset(context).success && board.e_stop_level().has_value());  // its torque could not come back
  context.shutdown();
}

// Two robots behind one viewer that relays: only the chosen one stops
SRF_TEST(e_stop_stays_in_its_own_robot) {
  const auto options = [](const std::string& name) {
    srf_engine::Context::Options o;
    o.name = name, o.network.name = name, o.network.host = "127.0.0.1", o.network.port = 0, o.network.announce = false, o.network.security = false;
    return o;
  };
  srf_engine::Context a(options("a")), b(options("b"));
  auto with_relay = options("viz");
  with_relay.network.relay.enabled = true, with_relay.network.add_server("127.0.0.1", a.peer_network()->port()), with_relay.network.add_server("127.0.0.1", b.peer_network()->port());
  srf_engine::Context viz(with_relay);
  Board board_a, board_b;
  opencr_srf::EStopNode stop_a(a, board_a), stop_b(b, board_b);
  std::atomic<int> cancels_b{0}, stops_b{0}, pings_a{0}, pings_b{0};
  srf_engine::Node node_a(a, "node"), node_b(b, "node");
  auto cancel_b = b.services().create_service<srf_engine::CancelGoalRequest, srf_engine::CancelGoalResponse>("arm/cancel_goal", [&](const srf_engine::CancelGoalRequest&) {
    ++cancels_b;
    return srf_engine::CancelGoalResponse{};
  });
  node_b.subscribe<String>("trajectory_execution_event", [&](const String& event) { event.data == "stop" ? ++stops_b : ++pings_b; });
  node_a.subscribe<String>("trajectory_execution_event", [&](const String& event) { pings_a += event.data == "ping"; });
  CHECK(wait_for([&] {
    viz.topics().publish("trajectory_execution_event", String{"ping"});
    return pings_a > 0 && pings_b > 0;
  }));
  CHECK(call(viz, "hardware/e_stop_trigger", srf_engine::net::app_named("a")).success);
  std::this_thread::sleep_for(1200ms);
  CHECK(board_a.e_stop_level().has_value());
  CHECK(!board_b.e_stop_level());
  CHECK_EQ(0, cancels_b.load());
  CHECK_EQ(0, stops_b.load());
}

// A slider, a stick or a "topic pub" that goes on while the E-STOP is on would move the robot again as soon as it is off
SRF_TEST(e_stop_reset_is_refused_while_a_motion_is_commanded) {
  srf_engine::Context context;
  Board board;
  opencr_srf::EStopNode e_stop(context, board);
  srf_engine::msgs::JointState arm;
  arm.name = {"joint1"}, arm.position = {0.5};
  const auto send = [&](const std::string& topic, double speed = 0.2) {
    if (topic == "arm_joint_command") context.topics().publish(topic, arm, srf_engine::QOS_COMMAND);
    else context.topics().publish(topic, forward(speed), srf_engine::QOS_CMD_VEL);
  };
  for (const std::string topic : {"arm_joint_command", "cmd_vel", "cmd_vel_teleop"}) {
    CHECK(call(context, "hardware/e_stop_trigger").success);
    for (int i = 0; i < 3; ++i) {  // once a second, always the same
      send(topic);
      std::this_thread::sleep_for(950ms);
      const auto refused = reset(context);
      CHECK(!refused.success && board.e_stop_level().has_value());
      CHECK_EQ("still commanded: " + topic, refused.message);
    }
    std::this_thread::sleep_for(1200ms);  // 2.15 s after the last one
    CHECK(reset(context).success && !board.e_stop_level());
  }
  // A mux, a smoother or the end of a drive that goes on with 0 does not hold up the reset
  CHECK(call(context, "hardware/e_stop_trigger").success);
  std::atomic<bool> stop{false};
  std::thread zeros([&] {
    for (; !stop; std::this_thread::sleep_for(20ms)) send("cmd_vel", 0.0), send("cmd_vel_teleop", 0.0);
  });
  std::this_thread::sleep_for(300ms);
  CHECK(reset(context).success && !board.e_stop_level());
  stop = true;
  zeros.join();
  context.shutdown();
}

// The commands of one robot do not hold up the reset of the other, with a viewer between them that relays
SRF_TEST(e_stop_reset_does_not_look_at_the_commands_of_another_robot) {
  const auto options = [](const std::string& name) {
    srf_engine::Context::Options o;
    o.name = name, o.network.name = name, o.network.host = "127.0.0.1", o.network.port = 0, o.network.announce = false, o.network.security = false;
    return o;
  };
  srf_engine::Context a(options("a")), b(options("b"));
  auto between = options("viz");
  between.network.add_server("127.0.0.1", a.peer_network()->port()), between.network.add_server("127.0.0.1", b.peer_network()->port());
  srf_engine::Context viz(between);
  Board board_a, board_b;
  opencr_srf::EStopNode stop_a(a, board_a), stop_b(b, board_b);
  CHECK(wait_for([&] { return viz.services().owners("hardware/e_stop_trigger").size() == 2; }));
  for (const char* name : {"a", "b"}) CHECK(call(viz, "hardware/e_stop_trigger", srf_engine::net::app_named(name)).success);
  std::atomic<bool> stop{false};
  std::thread driven([&] {  // b: by its own nodes and by the viewer
    for (; !stop; std::this_thread::sleep_for(20ms)) b.topics().publish("cmd_vel", forward(0.2), srf_engine::QOS_CMD_VEL), viz.topics().publish("cmd_vel_teleop", forward(0.2), srf_engine::QOS_CMD_VEL, srf_engine::net::app_named("b"));
  });
  std::this_thread::sleep_for(300ms);  // both have arrived
  CHECK(wait_for([&] { return reset(b).message == "still commanded: cmd_vel, cmd_vel_teleop"; }));
  CHECK(reset(a).success && !board_a.e_stop_level() && board_b.e_stop_level().has_value());
  stop = true;
  driven.join();
}

// Fails when OpenCrBaseHardware or OpenCrHardware gets a new function that sends something to the board: decide there whether the E-STOP must hold it back.
// It moves a motor: public and not virtual, through e_stop_mutex_, then a protected send_*. It does not: add it here.
SRF_TEST(e_stop_knows_every_way_to_the_board) {
  const std::string device = read_file("include/opencr_srf/hardware/opencr_base_hardware.hpp");
  const std::string open_part = device.substr(0, device.find(" protected:"));
  std::set<std::string> found;
  const std::regex function("virtual void (\\w+)\\(");
  for (std::sregex_iterator it(open_part.begin(), open_part.end(), function), end; it != end; ++it) found.insert((*it)[1]);
  CHECK(found == (std::set<std::string>{"buzzer", "tick"}));

  // The first word of every line OpenCrHardware builds: A · AR (send_arm, send_arm_reboot), AT · T (torque), B (buzzer), C (format_command)
  const std::string serial = read_file("src/hardware/opencr_hardware.cpp");
  std::set<std::string> words;
  const std::regex word("\"([A-Z]{1,2})[,\"]");
  for (std::sregex_iterator it(serial.begin(), serial.end(), word), end; it != end; ++it) words.insert((*it)[1]);
  for (const char* parsed : {"S", "I", "M", "F", "E"}) words.erase(parsed);  // lines the board sends
  CHECK(words == (std::set<std::string>{"A", "AR", "AT", "T", "B"}));
}
