#include "opencr_srf/opencr_device.hpp"

#include <algorithm>
#include <limits>

namespace opencr_srf {

void OpenCrDevice::write(const srf_engine::msgs::Twist& command) {
  std::lock_guard<std::mutex> lock(stop_mutex_);
  if (e_stop_) let_go();  // the control loop comes here every 20 ms: a board that was plugged in again or restarted may have its torque on
  const bool zero = command.linear.x == 0.0 && command.angular.z == 0.0;
  wheels_refused_ = !zero && (e_stop_ || e_pause_ || wheels_refused_);
  send_wheels(wheels_refused_ ? srf_engine::msgs::Twist{} : command);
}

void OpenCrDevice::write_arm(const std::array<double, 5>& position) {
  std::lock_guard<std::mutex> lock(stop_mutex_);
  const auto wanted = refused_.filter(position);
  if (!e_stop_) send_arm(e_pause_ ? held_ : wanted);
}

bool OpenCrDevice::reboot_arm(const std::array<bool, 5>& joints) {
  std::lock_guard<std::mutex> lock(stop_mutex_);
  if (e_stop_ || e_pause_) return false;
  send_arm_reboot(joints);
  return true;
}

bool OpenCrDevice::set_arm_torque(bool enabled) {
  std::lock_guard<std::mutex> lock(stop_mutex_);
  if (!e_stop_ && !e_pause_) return send_arm_torque(enabled), true;
  const auto now = arm_torque_joints();
  if (!e_stop_ && enabled && std::all_of(now.begin(), now.end(), [](int on) { return on == 0; })) return send_arm_torque(true), true;
  const int on = enabled ? 1 : 0;
  return set_stopped_arm_torque({on, on, on, on, on});
}

bool OpenCrDevice::set_arm_torque_joints(const std::array<int, 5>& on) {
  std::lock_guard<std::mutex> lock(stop_mutex_);
  if (e_stop_ || e_pause_) return set_stopped_arm_torque(on);
  send_arm_torque_joints(on);
  return true;
}

bool OpenCrDevice::set_stopped_arm_torque(std::array<int, 5> on) {
  if (e_stop_) {
    if (std::any_of(on.begin(), on.end(), [](int one) { return one > 0; })) return false;
    for (std::size_t i = 0; i < on.size(); ++i)
      if (on[i] == 0) arm_had_torque_[i] = false;
    return true;
  }
  // Switching a joint on makes the firmware aim it at the place where it is: a gripper that holds something would lose its force. So only joints that are off are switched on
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
  std::lock_guard<std::mutex> lock(stop_mutex_);
  if (e_stop_) {
    if (!enabled) wheels_had_torque_ = false;
    return !enabled;
  }
  if (e_pause_ && !enabled) return false;
  send_wheel_torque(enabled);
  return true;
}

// Every 0.5 s, not only while the torque is not known to be off: the board does not tell when a motor did not hear it, and switches a gripper on that it finds late
void OpenCrDevice::let_go() {
  const auto now = std::chrono::steady_clock::now();
  if (now - let_go_at_ < std::chrono::milliseconds(500)) return;
  let_go_at_ = now;
  send_wheel_torque(false);
  if (arm_status().present) send_arm_torque(false);
}

void OpenCrDevice::hold() {
  const ArmStatus arm = arm_status();
  held_.fill(std::numeric_limits<double>::quiet_NaN());
  if (arm.present) std::copy_n(arm.position.begin(), 4, held_.begin());  // not the gripper: its measured width would loosen the grip
  wheels_refused_ = true;
  send_wheels({});
  send_arm(held_);
}

void OpenCrDevice::wait_for_new_arm_targets() {
  for (std::size_t i = 0; i < refused_.last.size(); ++i) refused_.mark(i);
}

void OpenCrDevice::set_e_stop(bool on) {
  std::lock_guard<std::mutex> lock(stop_mutex_);
  if (on == e_stop_) return;  // pressed again: what had torque is known from the first press
  e_stop_ = on;
  if (on) {
    wheels_refused_ = true;
    send_wheels({});
    const auto arm = arm_torque_joints();
    for (std::size_t i = 0; i < arm.size(); ++i) arm_had_torque_[i] = arm[i] != 0;
    wheels_had_torque_ = wheel_torque() != std::optional<bool>(false);
    send_wheel_torque(false);
    send_arm_torque(false);
    let_go_at_ = std::chrono::steady_clock::now();
    return;
  }
  if (wheels_had_torque_) send_wheel_torque(true);
  if (std::all_of(arm_had_torque_.begin(), arm_had_torque_.end(), [](bool had) { return had; })) {
    send_arm_torque(true);
  } else if (std::any_of(arm_had_torque_.begin(), arm_had_torque_.end(), [](bool had) { return had; })) {
    std::array<int, 5> back{};
    for (std::size_t i = 0; i < back.size(); ++i) back[i] = arm_had_torque_[i] ? 1 : -1;
    send_arm_torque_joints(back);
  }
  wait_for_new_arm_targets();
  if (e_pause_) hold();
}

void OpenCrDevice::set_e_pause(bool on) {
  std::lock_guard<std::mutex> lock(stop_mutex_);
  if (on == e_pause_) return;  // pressed again: keep the pose of the first press
  e_pause_ = on;
  if (e_stop_) return;  // its reset looks at e_pause_
  if (on) hold();
  else wait_for_new_arm_targets();
}

bool OpenCrDevice::e_stop() const {
  std::lock_guard<std::mutex> lock(stop_mutex_);
  return e_stop_;
}

bool OpenCrDevice::e_pause() const {
  std::lock_guard<std::mutex> lock(stop_mutex_);
  return e_pause_;
}

}  // namespace opencr_srf
