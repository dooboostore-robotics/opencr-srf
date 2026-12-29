// OpenCrHardware over a pseudo-terminal: parses S/I lines, sends C lines, and disconnect() keeps the link closed until connect().
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#ifdef __APPLE__
#include <util.h>
#else
#include <pty.h>
#endif

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_hardware.hpp"
#include "srf_control/control_manager.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"
#include "srf_engine/action.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs/control_msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"

#include "test_framework.hpp"

using namespace std::chrono_literals;

using srf_engine::hardware::EStop;
namespace {
bool write_all_fd(int fd, const std::string& data) {
  std::size_t offset = 0;
  while (offset < data.size()) {
    const ssize_t sent = ::write(fd, data.data() + offset, data.size() - offset);
    if (sent <= 0) {
      return false;
    }
    offset += static_cast<std::size_t>(sent);
  }
  return true;
}

std::string read_available(int fd, int timeout_ms) {
  std::string result;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    pollfd descriptor{fd, POLLIN, 0};
    const int ready = ::poll(&descriptor, 1, 20);
    if (ready > 0) {
      char buffer[256];
      const ssize_t count = ::read(fd, buffer, sizeof(buffer));
      if (count > 0) {
        result.append(buffer, static_cast<std::size_t>(count));
      }
    }
  }
  return result;
}

// A cable to a pretended board: every plug_in() is a new pty behind the same port name, as udev does it
struct Cable {
  char folder[32] = "/tmp/opencr_srf_test_XXXXXX";
  std::string port;
  int master = -1;
  Cable() {
    if (::mkdtemp(folder) != nullptr) port = std::string(folder) + "/port";
  }
  ~Cable() {
    pull_out();
    (void)::unlink(port.c_str());
    (void)::rmdir(folder);
  }
  bool plug_in() {
    int slave = -1;
    char name[256] = {};
    if (port.empty() || ::openpty(&master, &slave, name, nullptr, nullptr) != 0) return false;
    (void)::fcntl(master, F_SETFL, ::fcntl(master, F_GETFL, 0) | O_NONBLOCK);
    ::close(slave);
    (void)::unlink(port.c_str());
    return ::symlink(name, port.c_str()) == 0;
  }
  void pull_out() {
    if (master >= 0) ::close(master);
    master = -1;
  }
};

template <class Done>
bool wait_for(const Done& done) {
  for (int i = 0; i < 300; ++i) {
    if (done()) return true;  // once: done() may read the lines away
    std::this_thread::sleep_for(10ms);
  }
  return false;
}
}  // namespace

SRF_TEST(opencr_serial_pty_roundtrip) {
  int master = -1;
  int slave = -1;
  char name[256] = {};
  if (::openpty(&master, &slave, name, nullptr, nullptr) != 0) {
    return;  // skip if the platform cannot create a PTY
  }
  const int flags = ::fcntl(master, F_GETFL, 0);
  (void)::fcntl(master, F_SETFL, flags | O_NONBLOCK);
  ::close(slave);

  opencr_srf::OpenCrHardware opencr(0.033, 0.287, name, 115200, 0.05, 0.5, -1.0, -1.0, 7.8);
  opencr.start();

  const auto connected_deadline = std::chrono::steady_clock::now() + 2s;
  while (!opencr.is_connected() && std::chrono::steady_clock::now() < connected_deadline) {
    std::this_thread::sleep_for(10ms);
  }
  CHECK(opencr.is_connected());

  CHECK(write_all_fd(master, "S,1.0,0.5,2.0,0.25,1000,0.1,0.2,30,31,12.0\n"));
  CHECK(write_all_fd(master, "I,0.1,0.2,0.3,0.0,0.0,9.81,1.0,0.0,0.0,0.0\n"));
  const auto status_deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < status_deadline) {
    if (opencr.left_position() != 0.0 || opencr.status().has_value()) {
      break;
    }
    std::this_thread::sleep_for(10ms);
  }
  CHECK_NEAR(-1.0, opencr.left_position(), 1e-6);
  CHECK_NEAR(-2.0, opencr.right_position(), 1e-6);
  const auto status = opencr.status();
  CHECK(status.has_value());
  if (status) {
    CHECK_NEAR(12.0, status->battery_voltage, 1e-6);
  }
  std::optional<srf_engine::msgs::Imu> imu;
  CHECK(wait_for([&] {  // the I line is read after the S line
    imu = opencr.consume_imu();
    return imu.has_value();
  }));
  if (imu) {
    CHECK_NEAR(0.1, imu->angular_velocity.x, 1e-9);
    CHECK_NEAR(1.0, imu->orientation.w, 1e-9);
  }

  opencr.write(srf_engine::msgs::Twist{{0.1, 0.0, 0.0}, {0.0, 0.0, 0.5}});
  std::string commands;
  for (int i = 0; i < 20 && commands.find("C,") == std::string::npos; ++i) {
    opencr.tick();
    commands += read_available(master, 20);
  }
  CHECK(commands.find("C,") != std::string::npos);

  // disconnect() closes only the link; the reader loop must not reopen it on its own.
  opencr.disconnect();
  CHECK(!opencr.is_connected());
  std::this_thread::sleep_for(300ms);
  CHECK(!opencr.is_connected());
  opencr.connect();
  const auto reconnect_deadline = std::chrono::steady_clock::now() + 2s;
  while (!opencr.is_connected() && std::chrono::steady_clock::now() < reconnect_deadline) {
    std::this_thread::sleep_for(10ms);
  }
  CHECK(opencr.is_connected());

  opencr.stop();
  ::close(master);
}

// Torque is only known after it was sent on this connection: unknown before, after a reconnect and after a motor reboot
SRF_TEST(opencr_serial_torque_state) {
  int master = -1, slave = -1;
  char name[256] = {};
  if (::openpty(&master, &slave, name, nullptr, nullptr) != 0) return;
  (void)::fcntl(master, F_SETFL, ::fcntl(master, F_GETFL, 0) | O_NONBLOCK);
  ::close(slave);
  opencr_srf::OpenCrHardware opencr(0.033, 0.287, name);
  const auto wait = [](const auto& done) {
    for (int i = 0; i < 300 && !done(); ++i) std::this_thread::sleep_for(10ms);
    return done();
  };

  opencr.set_wheel_torque(false);  // not connected: the line is lost
  CHECK(!opencr.wheel_torque().has_value());
  opencr.start();
  CHECK(wait([&] { return opencr.is_connected(); }));
  CHECK(!opencr.wheel_torque().has_value());
  CHECK(!opencr.arm_torque().has_value());

  opencr.set_wheel_torque(false);
  CHECK(opencr.wheel_torque() == std::optional<bool>(false));
  opencr.set_arm_torque(false);  // no M line yet: the firmware ignores AT without an arm
  CHECK(!opencr.arm_torque().has_value());
  CHECK(write_all_fd(master, "M,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,30,30,30,30,30\n"));
  CHECK(wait([&] { return opencr.arm_status().present; }));
  opencr.set_arm_torque(false);
  CHECK(opencr.arm_torque() == std::optional<bool>(false));
  for (int i = 0; i < 5; ++i) {  // velocity commands keep coming while the torque is off: no T,1 among them
    opencr.write({});
    opencr.tick();
    std::this_thread::sleep_for(25ms);
  }
  const std::string lines = read_available(master, 100);
  CHECK(lines.find("T,0\n") != std::string::npos);
  CHECK(lines.find("AT,0\n") != std::string::npos);
  CHECK(lines.find("C,") != std::string::npos);
  CHECK(lines.find("T,1") == std::string::npos);
  CHECK(opencr.wheel_torque() == std::optional<bool>(false));

  opencr.set_arm_torque_joints({-1, 1, -1, -1, -1});
  CHECK(opencr.arm_torque() == std::optional<bool>(true));
  opencr.set_arm_torque_joints({-1, 0, -1, -1, -1});
  CHECK(opencr.arm_torque() == std::optional<bool>(false));
  opencr.reboot_arm({false, false, true, false, false});  // comes back switched on
  CHECK(opencr.arm_torque() == std::optional<bool>(true));

  opencr.disconnect();
  opencr.connect();
  CHECK(wait([&] { return opencr.is_connected(); }));
  CHECK(!opencr.wheel_torque().has_value());
  CHECK(!opencr.arm_torque().has_value());
  opencr.stop();
  ::close(master);
}

// The cable comes out while the controller holds target A, the arm moves to B, the cable goes back in:
// nothing old may go out (arm target, wheel speed, torque) until there is a new command
SRF_TEST(opencr_serial_reopened_link_sends_no_old_command) {
  Cable cable;
  if (!cable.plug_in()) return;

  opencr_srf::OpenCrHardware opencr(0.033, 0.287, cable.port);
  opencr_srf::OpenCrControl control(opencr, 0.033, 0.287);
  const auto command = [&control](const std::string& name, double value) {
    for (const auto& c : control.export_command_interfaces())
      if (c->name() == name) c->set(value);
  };
  double time = 0.0;
  const auto run = [&](int milliseconds) {  // the control loop: writes in every cycle, also when no command changed
    std::string lines;
    for (int i = 0; i < milliseconds / 20; ++i) {
      control.read(time, 0.02);
      control.write(time, 0.02);
      time += 0.02;
      lines += read_available(cable.master, 20);
    }
    return lines;
  };

  opencr.start();
  CHECK(wait_for([&] { return opencr.is_connected(); }));
  CHECK(write_all_fd(cable.master, "M,0.5,0,0,0.5,0,0,0.5,0,0,0.5,0,0,0.01,0,0\n"));
  CHECK(wait_for([&] { return opencr.arm_status().present; }));
  opencr.set_arm_torque(true);
  opencr.set_wheel_torque(true);
  for (const char* joint : {"joint1", "joint2", "joint3", "joint4"}) command(joint + std::string("/position"), 0.5);
  command("gripper_left_joint/position", 0.01);
  command("wheel_left_joint/velocity", 2.0);
  command("wheel_right_joint/velocity", 2.0);
  const std::string before = run(100);
  CHECK(before.find("A,0.50000,0.50000,0.50000,0.50000,0.01000\n") != std::string::npos);
  CHECK(before.find("C,2.0000,2.0000\n") != std::string::npos);

  cable.pull_out();
  CHECK(wait_for([&] { return !opencr.is_connected(); }));
  std::this_thread::sleep_for(600ms);  // longer than command_timeout and the arm resend period
  CHECK(cable.plug_in());
  CHECK(wait_for([&] { return opencr.is_connected(); }));
  CHECK(write_all_fd(cable.master, "M,-0.3,0,0,-0.3,0,0,-0.3,0,0,-0.3,0,0,0.0,0,0\n"));
  CHECK(wait_for([&] { return opencr.arm_status().position[0] < 0.0; }));

  std::string after;
  for (int i = 0; i < 20; ++i) {  // the driver on its own: no controller writes
    opencr.tick();
    after += read_available(cable.master, 20);
  }
  CHECK(after.find("C,0.0000,0.0000\n") != std::string::npos);
  CHECK(after.find("C,2.0000") == std::string::npos);
  CHECK(after.find('A') == std::string::npos);
  command("wheel_left_joint/velocity", 0.0);  // what diff_drive_controller does after its cmd_vel_timeout
  command("wheel_right_joint/velocity", 0.0);
  after = run(500);  // the controller still repeats A
  CHECK(after.find("C,0.0000,0.0000\n") != std::string::npos);
  CHECK(after.find('A') == std::string::npos);  // neither an arm target nor AT
  CHECK(after.find('T') == std::string::npos);

  command("joint1/position", 0.2);  // a new command goes out, the joints without one stay where they are
  after = run(500);
  CHECK(after.find("A,0.20000,,,,\n") != std::string::npos);
  CHECK(after.find("0.50000") == std::string::npos);

  opencr.stop();
}

// The cable comes out in the middle of a trajectory: the goal ends as canceled and is not resumed when the cable is back.
// The wheels need no help: the next cmd_vel drives them.
// by_topic: the trajectory goes through a topic and a forward controller, as in an app with several arm sources
namespace {
void unplug_in_a_trajectory(bool by_topic) {
  using Goal = srf_engine::msgs::control::FollowJointTrajectoryGoal;
  using Result = srf_engine::msgs::control::FollowJointTrajectoryResult;
  Cable cable;
  if (!cable.plug_in()) return;
  srf_engine::Context context;
  opencr_srf::OpenCrHardware opencr(0.033, 0.287, cable.port);
  opencr_srf::OpenCrControl control(opencr, 0.033, 0.287);
  srf_control::ControlManager controls(context);
  CHECK(controls.add(control, "opencr", 0.02, 0.02));
  opencr.start();
  CHECK(wait_for([&] { return opencr.is_connected(); }));
  CHECK(write_all_fd(cable.master, "M,0.5,0,0,0.5,0,0,0.5,0,0,0.5,0,0,0.01,0,0\n"));
  CHECK(wait_for([&] { return opencr.arm_status().present; }));
  CHECK(control.read(0.0, 0.02));
  const std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4"};
  srf_control::ControllerManagerNode manager(
      context, "controller_manager",
      {{"controller_plugins", std::vector<std::string>{"arm_controller", "diff_drive_controller", "arm_command_controller"}},
       {"arm_controller.command_topic", std::string(by_topic ? "arm_joint_command" : "")},
       {"arm_command_controller.type", std::string("forward_command_controller/ForwardCommandController")},
       {"arm_command_controller.joints", joints},
       {"arm_command_controller.auto_activate", by_topic},
       {"arm_controller.type", std::string("joint_trajectory_controller/JointTrajectoryController")},
       {"arm_controller.joints", joints},
       {"diff_drive_controller.type", std::string("diff_drive_controller/DiffDriveController")},
       {"diff_drive_controller.wheel_separation", 0.287},
       {"diff_drive_controller.wheel_radius", 0.033}},
      control);
  controls.set_control_hook([&manager](double time, double period) { manager.update(time, period); }, 0.01);
  CHECK(controls.start());

  srf_engine::ActionClient<Goal, srf_engine::msgs::control::FollowJointTrajectoryFeedback, Result> client(
      context, "arm_controller/follow_joint_trajectory");
  Goal goal;
  goal.trajectory.joint_names = joints;
  goal.trajectory.points.resize(2);
  goal.trajectory.points[0].positions = {0.5, 0.5, 0.5, 0.5};
  goal.trajectory.points[1].positions = {1.5, 1.5, 1.5, 1.5};
  goal.trajectory.points[1].time_from_start = 6.0;  // still running long after the cable is back
  CHECK(wait_for([&] { return read_available(cable.master, 20).find("C,") != std::string::npos; }));  // the loop has run once: goals are refused until the pose is known
  const auto handle = client.send_goal(goal);
  CHECK(read_available(cable.master, 300).find("A,0.5") != std::string::npos);

  cable.pull_out();
  const auto result = handle->result(1.0);
  CHECK(result.status == srf_engine::GoalStatus::Canceled);
  CHECK(result.result.has_value());
  if (result.result.has_value()) CHECK_EQ(Result::INVALID_GOAL, std::any_cast<Result>(result.result).error_code);

  CHECK(cable.plug_in());
  CHECK(wait_for([&] { return opencr.is_connected(); }));
  CHECK(read_available(cable.master, 200).find("A,") == std::string::npos);  // the arm has not reported yet: nothing to hold
  CHECK(client.send_goal(goal)->result(0.5).status == srf_engine::GoalStatus::Rejected);  // and no goal may start from the old pose
  CHECK(write_all_fd(cable.master, "M,-0.3,0,0,-0.3,0,0,-0.3,0,0,-0.3,0,0,0.0,0,0\n"));
  std::string after = read_available(cable.master, 600);
  // The controller holds the pose the arm has now; through a topic it sends nothing and the firmware holds it
  CHECK((after.find("A,-0.30000,-0.30000,-0.30000,-0.30000,\n") != std::string::npos) == !by_topic);
  for (std::size_t at = after.find("A,"); at != std::string::npos; at = after.find("A,", at + 1))
    CHECK(after.compare(at, 11, "A,-0.30000,") == 0);  // and nothing else

  srf_engine::Node driver(context, "driver");
  srf_engine::msgs::Twist forward;
  forward.linear.x = 0.066;  // 2 rad/s
  driver.publish("cmd_vel", forward, srf_engine::QOS_COMMAND);
  CHECK(read_available(cable.master, 200).find("C,2.0000,2.0000\n") != std::string::npos);
  goal.trajectory.points[0].positions = {-0.3, -0.3, -0.3, -0.3};
  goal.trajectory.points[1].positions = {-0.2, -0.2, -0.2, -0.2};
  goal.trajectory.points[1].time_from_start = 0.2;
  CHECK(client.send_goal(goal)->result(3.0).status == srf_engine::GoalStatus::Succeeded);
  CHECK(read_available(cable.master, 500).find("A,-0.20") != std::string::npos);  // within the 0.001 rad the driver takes as the same target

  controls.stop();
  opencr.stop();
}
}  // namespace

// Switched on before the arm has reported its pose: the trajectory controller must not take the unknown pose for 0 and pull the arm there.
// The second hook period leaves writes between the first M line and the controller's next update
SRF_TEST(opencr_serial_arm_is_not_pulled_to_zero_at_start) {
  for (const double hook_period : {0.01, 0.07}) {
    Cable cable;
    if (!cable.plug_in()) return;
    srf_engine::Context context;
    opencr_srf::OpenCrHardware opencr(0.033, 0.287, cable.port);
    opencr_srf::OpenCrControl control(opencr, 0.033, 0.287);
    srf_control::ControlManager controls(context);
    CHECK(controls.add(control, "opencr", 0.02, 0.02));
    srf_control::ControllerManagerNode manager(
        context, "controller_manager",
        {{"controller_plugins", std::vector<std::string>{"arm_controller"}},
         {"arm_controller.type", std::string("joint_trajectory_controller/JointTrajectoryController")},
         {"arm_controller.joints", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}}},
        control);
    controls.set_control_hook([&manager](double time, double period) { manager.update(time, period); }, hook_period);
    CHECK(controls.start());
    opencr.start();
    CHECK(wait_for([&] { return opencr.is_connected(); }));
    CHECK(read_available(cable.master, 300).find("A,") == std::string::npos);
    CHECK(write_all_fd(cable.master, "M,0.5,0,0,nan,0,0,0.5,0,0,0.5,0,0,0.01,0,0\n"));  // one motor has not answered yet
    CHECK(wait_for([&] { return opencr.arm_status().present; }));
    CHECK(read_available(cable.master, 300).find("A,") == std::string::npos);
    CHECK(write_all_fd(cable.master, "M,0.5,0,0,0.5,0,0,0.5,0,0,0.5,0,0,0.01,0,0\n"));
    const std::string lines = read_available(cable.master, 600);
    CHECK(lines.find("A,0.50000,0.50000,0.50000,0.50000,\n") != std::string::npos);
    CHECK(lines.find("0.00000") == std::string::npos);  // C lines have four digits
    controls.stop();
    opencr.stop();
  }
}

SRF_TEST(opencr_serial_unplugged_trajectory_is_canceled_and_wheels_come_back) { unplug_in_a_trajectory(false); }
SRF_TEST(opencr_serial_unplugged_trajectory_through_a_topic_is_canceled_too) { unplug_in_a_trajectory(true); }

// The cable comes out while the E-STOP is on, or it is pressed while the cable is out: still on when the cable is back, and the arm is not pulled to the pose of the press
SRF_TEST(opencr_serial_e_stop_stays_on_through_an_unplug) {
  for (const bool pressed_unplugged : {false, true}) {
    Cable cable;
    if (!cable.plug_in()) return;
    opencr_srf::OpenCrHardware opencr(0.033, 0.287, cable.port);
    opencr.start();
    CHECK(wait_for([&] { return opencr.is_connected(); }));
    CHECK(write_all_fd(cable.master, "M,0.1,0,0,0.2,0,0,0.3,0,0,0.4,0,0,0.012,0,0\n"));
    CHECK(wait_for([&] { return opencr.arm_status().present; }));
    const auto run = [&] {  // 1 s of a controller that goes on writing
      std::string lines;
      for (int i = 0; i < 50; ++i) {
        opencr.write(srf_engine::msgs::Twist{{0.1, 0.0, 0.0}, {}});
        opencr.write_arm({1.0, 1.0, 1.0, 1.0, 0.0});
        opencr.tick();
        lines += read_available(cable.master, 20);
      }
      return lines;
    };
    CHECK(run().find("C,3") != std::string::npos);
    if (!pressed_unplugged) opencr.e_stop();
    cable.pull_out();
    CHECK(wait_for([&] { return !opencr.is_connected(); }));
    if (pressed_unplugged) opencr.e_stop();
    CHECK(cable.plug_in());
    CHECK(wait_for([&] { return opencr.is_connected(); }));
    CHECK(opencr.e_stop_level().has_value());
    std::string lines = run();
    CHECK(write_all_fd(cable.master, "M,-0.3,0,0,-0.3,0,0,-0.3,0,0,-0.3,0,0,0.0,0,0\n"));  // the arm sagged meanwhile
    CHECK(wait_for([&] { return opencr.arm_status().present; }));
    lines += run();
    CHECK(opencr.e_stop_level().has_value());
    CHECK(lines.find("C,0.0000,0.0000\n") != std::string::npos);
    CHECK(lines.find("C,3") == std::string::npos);
    CHECK(lines.find("A,") == std::string::npos);  // no jump: the firmware holds the pose the arm has
    CHECK(!opencr.reboot_arm({true, false, false, false, false}));
    opencr.stop();
  }
}

// What the board hears during EStop::HoldTorque: C with 0, A with the pose of the press and an empty gripper field (the firmware keeps its goal), no AR.
// The E-STOP: T,0 and AT,0 once, no A
SRF_TEST(opencr_serial_stops_on_the_wire) {
  Cable cable;
  if (!cable.plug_in()) return;
  opencr_srf::OpenCrHardware opencr(0.033, 0.287, cable.port);
  opencr.start();
  CHECK(wait_for([&] { return opencr.is_connected(); }));
  CHECK(write_all_fd(cable.master, "M,0.1,0,0,0.2,0,0,0.3,0,0,0.4,0,0,0.012,0,0\n"));
  CHECK(wait_for([&] { return opencr.arm_status().present; }));
  const auto run = [&](double target, double speed = 0.1) {  // 0.7 s of a controller that writes everything
    std::string lines;
    for (int i = 0; i < 35; ++i) {
      opencr.write(srf_engine::msgs::Twist{{speed, 0.0, 0.0}, {}});
      opencr.write_arm({target, target, target, target, 0.0});
      opencr.tick();
      lines += read_available(cable.master, 20);
    }
    return lines;
  };
  CHECK(run(1.0).find("A,1.00000,1.00000,1.00000,1.00000,0.00000\n") != std::string::npos);
  opencr.e_stop(EStop::HoldTorque);
  (void)read_available(cable.master, 50);
  opencr.reboot_arm_all();
  std::string lines = run(1.5);
  CHECK(lines.find("C,0.0000,0.0000\n") != std::string::npos);
  CHECK(lines.find("A,0.10000,0.20000,0.30000,0.40000,\n") != std::string::npos);  // again and again: the firmware lets the arm sag 1.5 s after the last A
  CHECK(lines.find("A,1") == std::string::npos);
  CHECK(lines.find("AR") == std::string::npos);
  CHECK(lines.find("C,3") == std::string::npos);

  CHECK(!opencr.set_arm_torque(false));  // the arm would fall
  CHECK(!opencr.set_arm_torque(true));  // unknown: the gripper may hold something, and the firmware would aim it at the place where it is
  lines = run(1.5);
  CHECK(lines.find("AT") == std::string::npos);
  CHECK(lines.find("A,0.10000,0.20000,0.30000,0.40000,\n") != std::string::npos);

  opencr.e_stop_reset();
  lines = run(1.5);  // the controller goes on repeating the target it had
  CHECK(lines.find("A,1") == std::string::npos);
  CHECK(lines.find("C,3") == std::string::npos);  // and the speed it had
  CHECK(run(1.5, 0.05).find("C,1") == std::string::npos);  // another speed is not enough
  (void)run(1.5, 0.0);
  lines = run(0.7, 0.05);  // new commands
  CHECK(lines.find("C,1.5152,1.5152\n") != std::string::npos);
  CHECK(lines.find("A,0.70000,0.70000,0.70000,0.70000,\n") != std::string::npos);

  opencr.e_stop();
  lines = run(0.9);
  const auto first = lines.find("T,0\nAT,0\n");
  CHECK(first != std::string::npos);
  lines.erase(0, first == std::string::npos ? 0 : first + 9);
  CHECK(lines.find("T,0\nAT,0\n") != std::string::npos);  // again every 0.5 s: a motor may have missed the first
  CHECK(lines.find("T,1") == std::string::npos && lines.find("A,") == std::string::npos && lines.find("C,3") == std::string::npos);
  opencr.e_stop_reset();
  lines = run(0.9);
  CHECK(lines.find("T,1\nAT,1\n") != std::string::npos);  // the firmware aims every joint at the place where it is
  CHECK(lines.find("A,") == std::string::npos && lines.find("C,3") == std::string::npos);
  opencr.stop();
}
