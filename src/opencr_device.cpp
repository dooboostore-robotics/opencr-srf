#include "opencr_srf/opencr_device.hpp"

#include <algorithm>
#include <limits>

namespace opencr_srf {

void OpenCrDevice::write(const srf_engine::msgs::Twist& command) {
  std::lock_guard<std::mutex> lock(e_stop_mutex_);
  const bool zero = command.linear.x == 0.0 && command.angular.z == 0.0;
  wheels_refused_ = !zero && (e_stop_ || wheels_refused_);
  send_wheels(wheels_refused_ ? srf_engine::msgs::Twist{} : command);
}

void OpenCrDevice::write_arm(const std::array<double, 5>& position) {
  std::lock_guard<std::mutex> lock(e_stop_mutex_);
  const auto wanted = refused_.filter(position);
  send_arm(e_stop_ ? held_ : wanted);
}

bool OpenCrDevice::reboot_arm(const std::array<bool, 5>& joints) {
  std::lock_guard<std::mutex> lock(e_stop_mutex_);
  if (e_stop_) return false;
  send_arm_reboot(joints);
  return true;
}

bool OpenCrDevice::set_arm_torque(bool enabled) {
  std::lock_guard<std::mutex> lock(e_stop_mutex_);
  if (!e_stop_) return send_arm_torque(enabled), true;
  const auto now = arm_torque_joints();
  if (enabled && std::all_of(now.begin(), now.end(), [](int on) { return on == 0; })) return send_arm_torque(true), true;
  const int on = enabled ? 1 : 0;
  return set_held_arm_torque({on, on, on, on, on});
}

bool OpenCrDevice::set_arm_torque_joints(const std::array<int, 5>& on) {
  std::lock_guard<std::mutex> lock(e_stop_mutex_);
  if (e_stop_) return set_held_arm_torque(on);
  send_arm_torque_joints(on);
  return true;
}

// Switching a joint on makes the firmware aim it at the place where it is: a gripper that holds something would lose its force. So only joints that are off are switched on
bool OpenCrDevice::set_held_arm_torque(std::array<int, 5> on) {
  const auto now = arm_torque_joints();
  for (std::size_t i = 0; i < on.size(); ++i) {
    if (on[i] == 0 || (on[i] > 0 && now[i] < 0)) return false;  // off, or on for a joint that may hold something
    if (now[i] > 0) on[i] = -1;
  }
  if (std::any_of(on.begin(), on.end(), [](int one) { return one > 0; })) send_arm_torque_joints(on);
  return true;
}

std::array<int, 5> OpenCrDevice::arm_torque_joints() const {
  const auto torque = arm_torque();
  const int on = torque ? static_cast<int>(*torque) : -1;
  return {on, on, on, on, on};
}

bool OpenCrDevice::set_wheel_torque(bool enabled) {
  std::lock_guard<std::mutex> lock(e_stop_mutex_);
  if (e_stop_ && !enabled) return false;
  send_wheel_torque(enabled);
  return true;
}

void OpenCrDevice::set_e_stop(bool on) {
  std::lock_guard<std::mutex> lock(e_stop_mutex_);
  if (on == e_stop_) return;  // pressed again: keep the pose of the first press
  e_stop_ = on;
  if (!on) {
    for (std::size_t i = 0; i < refused_.last.size(); ++i) refused_.mark(i);
    return;
  }
  const ArmStatus arm = arm_status();
  held_.fill(std::numeric_limits<double>::quiet_NaN());
  if (arm.present) std::copy_n(arm.position.begin(), 4, held_.begin());  // not the gripper: its measured width would loosen the grip
  wheels_refused_ = true;
  send_wheels({});
  send_arm(held_);
}

bool OpenCrDevice::e_stop() const {
  std::lock_guard<std::mutex> lock(e_stop_mutex_);
  return e_stop_;
}

}  // namespace opencr_srf
