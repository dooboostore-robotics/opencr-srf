#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <string>

#include "srf_engine/hardware/hardware.hpp"
#include "srf_engine/msgs.hpp"

#include "opencr_srf/stale_arm_command.hpp"

namespace opencr_srf {

struct ArmStatus {
  std::array<double, 5> position{};
  std::array<double, 5> velocity{};
  std::array<double, 5> current{};
  std::array<double, 5> temperature{};
  std::array<int, 5> error{-1, -1, -1, -1, -1};
  bool present = false;
};

struct BoardStatus {
  double left_position = std::numeric_limits<double>::quiet_NaN();
  double left_velocity = std::numeric_limits<double>::quiet_NaN();
  double right_position = std::numeric_limits<double>::quiet_NaN();
  double right_velocity = std::numeric_limits<double>::quiet_NaN();
  double uptime_ms = std::numeric_limits<double>::quiet_NaN();
  double left_current = std::numeric_limits<double>::quiet_NaN();
  double right_current = std::numeric_limits<double>::quiet_NaN();
  double left_temperature = std::numeric_limits<double>::quiet_NaN();
  double right_temperature = std::numeric_limits<double>::quiet_NaN();
  double battery_voltage = std::numeric_limits<double>::quiet_NaN();
};

// The answer of the services that switch the torque off while the E-STOP is on (the viewers translate it)
inline constexpr const char* TORQUE_REFUSED = "Not while the E-STOP is on: reset it first. Without torque the arm falls and the wheels roll freely";

// Device interface shared by the real OpenCrSerial and the simulator OpenCR.
// Everything that moves a motor or lets one go (write, write_arm, reboot_arm, set_*_torque) passes the E-STOP lock here and only then reaches the board (the send_* functions).
// A new function that moves a motor goes the same way: public here, send_* below (tests/test_e_stop.cpp fails otherwise).
class OpenCrDevice : public srf_engine::hardware::Hardware {
 public:
  void write(const srf_engine::msgs::Twist& command);
  void write_arm(const std::array<double, 5>& position);  // NaN = hold that joint
  bool reboot_arm(const std::array<bool, 5>& joints);     // false: refused, the E-STOP is on (a rebooted joint moves back by itself)
  // On: wheels 0, the arm holds the pose it has now and the gripper keeps its grip, whatever is written. Off: the wheels take commands after one zero command (also one written while it was on), the arm takes a target that changes after it had stayed the same for 0.5 s
  void set_e_stop(bool on);
  [[nodiscard]] bool e_stop() const;

  // false: refused, the E-STOP is on: switching off (the arm would fall, the robot would roll), or switching on an arm joint whose torque is unknown.
  // Switching on reaches only the arm joints that are off then: one that holds keeps its target
  bool set_arm_torque(bool enabled);
  bool set_arm_torque_joints(const std::array<int, 5>& on);  // per joint (joint1~4, gripper: 1 on, 0 off, -1 unchanged) — ignored by the sim
  bool set_wheel_torque(bool enabled);  // both wheels. Off = they roll freely by hand; velocity commands do not switch it back on
  // Torque as last sent on this connection — the firmware does not report it. nullopt = unknown: nothing sent yet, the send failed,
  // the link was reopened (the board may have restarted, which switches everything on) or a motor was rebooted
  [[nodiscard]] virtual std::optional<bool> arm_torque() const = 0;    // true = at least one joint on, false = all five off
  [[nodiscard]] virtual std::optional<bool> wheel_torque() const = 0;
  [[nodiscard]] virtual std::array<int, 5> arm_torque_joints() const;  // 1 on, 0 off, -1 unknown. Default: arm_torque() for all five
  virtual void buzzer(int frequency_hz, int duration_ms) = 0;
  virtual void tick() = 0;

  [[nodiscard]] virtual std::optional<srf_engine::msgs::Imu> consume_imu() = 0;
  [[nodiscard]] virtual ArmStatus arm_status() const = 0;

  [[nodiscard]] virtual double left_position() const = 0;
  [[nodiscard]] virtual double right_position() const = 0;
  [[nodiscard]] virtual double left_velocity() const = 0;
  [[nodiscard]] virtual double right_velocity() const = 0;

  [[nodiscard]] virtual std::optional<BoardStatus> status() const = 0;
  [[nodiscard]] virtual double status_age() const = 0;
  [[nodiscard]] virtual std::uint64_t error_count() const = 0;
  [[nodiscard]] virtual std::uint64_t bad_lines() const = 0;
  [[nodiscard]] virtual std::string last_error() const = 0;
  [[nodiscard]] virtual const std::string& port() const = 0;

 protected:
  virtual void send_wheels(const srf_engine::msgs::Twist& command) = 0;
  virtual void send_arm(const std::array<double, 5>& position) = 0;
  virtual void send_arm_torque(bool enabled) = 0;
  virtual void send_arm_torque_joints(const std::array<int, 5>& on) { (void)on; }
  virtual void send_wheel_torque(bool enabled) = 0;
  virtual void send_arm_reboot(const std::array<bool, 5>& joints) = 0;

 private:
  bool set_held_arm_torque(std::array<int, 5> on);  // e_stop_mutex_ held, the E-STOP is on

  mutable std::mutex e_stop_mutex_;  // held while a command is sent, so none slips out after set_e_stop(true) returned
  bool e_stop_ = false;
  std::array<double, 5> held_{};    // what the arm is told while the E-STOP is on
  bool wheels_refused_ = false;     // from the press on, until a zero command: a stick that is held or a drive that still runs does not start the wheels at the reset. The controller writes 0 by itself 0.5 s after the last cmd_vel
  StaleArmCommand refused_{.quiet = 10};  // after the reset a joint waits for a target that changes after 0.5 s without a change (OpenCrControl writes every 50 ms)
};

}  // namespace opencr_srf
