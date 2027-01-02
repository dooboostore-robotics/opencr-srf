#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "srf_engine/msgs.hpp"

#include "opencr_srf/hardware/opencr_base_hardware.hpp"

#include "opencr_srf/opencr_protocol.hpp"

namespace opencr_srf {

// Driver for ROBOTIS OpenCR 1.0 + turtlebot_opencr firmware over USB serial.
// - write(Twist): computes wheel target speeds by inverse kinematics; tick() sends C lines at 50Hz.
// - Reader thread: parses S (position/velocity/battery), I (IMU), E (wheel errors).
// - No write for 0.5 s drops the last command and sends 0 (in the app too, apart from the firmware watchdog).
class OpenCrHardware final : public OpenCrBaseHardware {
 public:
  OpenCrHardware(double wheel_radius, double wheel_separation, std::string port, int baud = 115200,
               double command_period = 0.02, double command_timeout = 0.5, double left_dir = 1.0,
               double right_dir = 1.0, double max_wheel = 8.0);
  ~OpenCrHardware();

  OpenCrHardware(const OpenCrHardware&) = delete;
  OpenCrHardware& operator=(const OpenCrHardware&) = delete;

  void start() override;
  void stop() override;
  void connect() override;
  void disconnect() override;

  [[nodiscard]] std::optional<bool> arm_torque() const override;
  [[nodiscard]] std::optional<bool> wheel_torque() const override;
  [[nodiscard]] std::array<int, 5> arm_torque_joints() const override;
  void buzzer(int frequency_hz, int duration_ms) override;  // B,<Hz>,<ms>
  void reboot_arm_all();
  void tick() override;

  [[nodiscard]] bool is_connected() const override { return connected_.load(); }
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override;
  [[nodiscard]] ArmStatus arm_status() const override;

  [[nodiscard]] double left_position() const override;
  [[nodiscard]] double right_position() const override;
  [[nodiscard]] double left_velocity() const override;
  [[nodiscard]] double right_velocity() const override;
  [[nodiscard]] std::optional<BoardStatus> status() const override;
  [[nodiscard]] double status_age() const override;
  [[nodiscard]] std::uint64_t error_count() const override { return error_count_.load(); }
  [[nodiscard]] std::uint64_t bad_lines() const override { return bad_lines_.load(); }
  [[nodiscard]] std::string last_error() const override;
  [[nodiscard]] const std::string& port() const override { return port_; }

 protected:
  void send_wheels(const srf_engine::msgs::Twist& command) override;
  void send_arm(const std::array<double, 5>& position) override;
  void send_arm_torque(bool enabled) override;
  void send_arm_torque_joints(const std::array<int, 5>& on) override;
  void send_wheel_torque(bool enabled) override;  // T,1 / T,0
  void send_arm_reboot(const std::array<bool, 5>& joints) override;  // AR: clears the Hardware Error of the selected DYNAMIXELs. true = joint1..4/gripper

 private:
  void reader_loop();
  void on_line(const std::string& line);
  void close_fd();
  bool write_command(const std::string& line);
  void send_torque_line(const std::string& line, const std::array<int, 5>& on);  // sends an AT / AR line and notes the torque it leaves
  void send_arm_line(const std::array<double, 5>& position);
  void arm_keepalive(std::chrono::steady_clock::time_point now);
  void drop_arm_target();  // the arm stays where it is until a new command comes; arm_command_mutex_ held

  const double wheel_radius_;
  const double wheel_separation_;
  const std::string port_;
  const int baud_;
  const double command_period_;
  const double command_timeout_;
  const double left_dir_;
  const double right_dir_;
  const double max_wheel_;

  std::atomic<bool> stop_{false};
  std::atomic<bool> connected_{false};
  std::atomic<bool> auto_connect_{true};
  std::atomic<std::uint64_t> error_count_{0};
  std::atomic<std::uint64_t> bad_lines_{0};
  std::thread reader_thread_;

  mutable std::mutex fd_mutex_;
  int fd_ = -1;

  mutable std::mutex state_mutex_;
  double left_position_ = 0.0;
  double right_position_ = 0.0;
  double left_velocity_ = 0.0;
  double right_velocity_ = 0.0;
  std::optional<BoardStatus> status_;
  std::chrono::steady_clock::time_point status_time_{};

  std::mutex imu_mutex_;
  std::optional<srf_engine::msgs::Imu> pending_imu_;
  GyroBias gyro_bias_;  // imu_mutex_

  mutable std::mutex arm_mutex_;
  ArmStatus arm_status_;
  // A resend period. Must be shorter than the firmware's ARM_CMD_TIMEOUT_MS (500ms).
  static constexpr int kArmKeepaliveMs = 300;
  std::mutex arm_command_mutex_;  // held while the A line is sent, so an old target cannot slip out after a reconnect
  std::array<double, 5> last_arm_target_{};
  bool has_arm_target_ = false;
  StaleArmCommand stale_arm_;  // filters stale commands the controller rewrites after a torque change or a reconnect (arm_command_mutex_)
  std::chrono::steady_clock::time_point last_arm_write_{};

  mutable std::mutex torque_mutex_;  // held while the line is sent, so a reconnect cannot slip in between
  std::array<int, 5> arm_torque_{-1, -1, -1, -1, -1};  // 1 on, 0 off, -1 unknown
  int wheel_torque_ = -1;

  std::mutex command_mutex_;
  double target_left_ = 0.0;
  double target_right_ = 0.0;
  std::chrono::steady_clock::time_point last_write_{};
  std::chrono::steady_clock::time_point last_send_{};
  bool send_failed_ = false;

  mutable std::mutex error_mutex_;
  std::string last_error_;
  std::pair<int, int> previous_errors_{0, 0};
};

}  // namespace opencr_srf
