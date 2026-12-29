#include "opencr_srf/opencr_control.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace opencr_srf {

namespace {
const std::vector<std::string>& arm_joints() {
  static const std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4",
                                               "gripper_left_joint"};
  return joints;
}
}  // namespace

OpenCrControl::OpenCrControl(OpenCrBaseHardware& opencr, double wheel_radius, double wheel_separation)
    : opencr_(opencr), wheel_radius_(wheel_radius), wheel_separation_(wheel_separation) {
  for (const auto& name :
       {"wheel_left_joint", "wheel_right_joint", "joint1", "joint2", "joint3", "joint4",
        "gripper_left_joint", "gripper_right_joint"}) {
    states_[name] = std::make_shared<srf_control::StateInterface>(std::string(name) + "/position");
  }
  states_["wheel_left_joint/velocity"] =
      std::make_shared<srf_control::StateInterface>("wheel_left_joint/velocity");
  states_["wheel_right_joint/velocity"] =
      std::make_shared<srf_control::StateInterface>("wheel_right_joint/velocity");
  // Arm joint velocity/current (current as effort in A, like the ROS 2 Dynamixel hardware) → joint_states velocity/effort
  for (const auto& name : arm_joints()) {
    states_[name + "/velocity"] = std::make_shared<srf_control::StateInterface>(name + "/velocity");
    states_[name + "/effort"] = std::make_shared<srf_control::StateInterface>(name + "/effort");
  }
  for (const auto& name : arm_joints()) {
    // Don't send 0 to the arm until the controller writes a real target.
    // Keeps the real arm from snapping to the zero pose right after boot; the sim keeps its initial pose.
    commands_[name] = std::make_shared<srf_control::CommandInterface>(
        name + "/position", std::numeric_limits<double>::quiet_NaN());
  }
  commands_["wheel_left_joint/velocity"] =
      std::make_shared<srf_control::CommandInterface>("wheel_left_joint/velocity");
  commands_["wheel_right_joint/velocity"] =
      std::make_shared<srf_control::CommandInterface>("wheel_right_joint/velocity");
}

bool OpenCrControl::on_init(const srf_control::ControlInfo& info) {
  if (!srf_control::Control::on_init(info)) {
    return false;
  }
  last_write_time_ = -1e18;
  return true;
}

std::vector<std::shared_ptr<srf_control::StateInterface>>
OpenCrControl::export_state_interfaces() {
  std::vector<std::shared_ptr<srf_control::StateInterface>> result;
  result.reserve(states_.size());
  for (const auto& [name, state] : states_) {
    (void)name;
    result.push_back(state);
  }
  return result;
}

std::vector<std::shared_ptr<srf_control::CommandInterface>>
OpenCrControl::export_command_interfaces() {
  std::vector<std::shared_ptr<srf_control::CommandInterface>> result;
  result.reserve(commands_.size());
  for (const auto& [name, command] : commands_) {
    (void)name;
    result.push_back(command);
  }
  return result;
}

bool OpenCrControl::read(double time, double period) {
  (void)time;
  (void)period;
  const bool connected = opencr_.is_connected();  // before arm_status(): a link reopened in between must not vouch for the old pose
  states_["wheel_left_joint/velocity"]->set(opencr_.left_velocity());
  states_["wheel_right_joint/velocity"]->set(opencr_.right_velocity());
  states_["wheel_left_joint"]->set(opencr_.left_position());
  states_["wheel_right_joint"]->set(opencr_.right_position());

  const ArmStatus arm = opencr_.arm_status();
  if (arm.present) {
    for (std::size_t i = 0; i < 4; ++i) {
      if (!std::isfinite(arm.position[i])) {
        continue;
      }
      const auto found = states_.find("joint" + std::to_string(i + 1));
      if (found != states_.end()) {
        found->second->set(arm.position[i]);
      }
      arm_ready_ = true;
    }
    for (std::size_t i = 0; i < 5; ++i) {
      states_[arm_joints()[i] + "/velocity"]->set(arm.velocity[i]);
      states_[arm_joints()[i] + "/effort"]->set(arm.current[i]);
    }
    if (std::isfinite(arm.position[4])) {
      states_["gripper_left_joint"]->set(arm.position[4]);
      states_["gripper_right_joint"]->set(arm.position[4]);
    }
  }
  // false: unplugged, or not every arm joint has reported its pose since (never, without an arm). Arm trajectories stop and wait; the wheels do not look at it
  return connected && arm.present && std::all_of(arm.position.begin(), arm.position.begin() + 4, [](double p) { return std::isfinite(p); });
}

bool OpenCrControl::write(double time, double period) {
  (void)period;
  const auto left_velocity = commands_.find("wheel_left_joint/velocity");
  const auto right_velocity = commands_.find("wheel_right_joint/velocity");
  if (left_velocity != commands_.end() && right_velocity != commands_.end()) {
    srf_engine::msgs::Twist twist;
    twist.linear.x =
        (right_velocity->second->get() + left_velocity->second->get()) * wheel_radius_ / 2.0;
    twist.angular.z = (right_velocity->second->get() - left_velocity->second->get()) *
                      wheel_radius_ / wheel_separation_;
    opencr_.write(twist);
  }
  if (arm_ready_ && time - last_write_time_ >= 0.05) {
    last_write_time_ = time;
    std::array<double, 5> target{std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::quiet_NaN()};
    bool any = false;
    for (std::size_t index = 0; index < arm_joints().size(); ++index) {
      const auto found = commands_.find(arm_joints()[index]);
      if (found == commands_.end()) {
        continue;
      }
      const double value = found->second->get();
      if (std::isfinite(value)) {
        target[index] = value;
        any = true;
      }
    }
    if (any) {
      opencr_.write_arm(target);
    }
  }
  // Wheel C command / arm keepalive is sent only here, once.
  opencr_.tick();
  return true;
}

}  // namespace opencr_srf
