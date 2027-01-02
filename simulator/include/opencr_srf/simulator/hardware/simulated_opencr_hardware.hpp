#pragma once
// A simulated OpenCR: the same OpenCrBaseHardware interface as the real board, fed by srf-simulator.
//   As a simulator plugin it finds the robot's DriveMount (wheels + IMU) and, if present, ArmMount (Dynamixel arm);
//   a tool can attach() them directly. It adds what the real board does on top of the robot's true values:
//   4096-tick encoder quantisation, gyro/accel noise with a random-walk bias (and the yaw error it integrates),
//   board status (motor current, temperature, battery), XM430 motor current from joint effort, and the gripper as the
//   real OpenCR reads it (current pinned at its limit while gripping, a closed gripper reads 0).
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <random>
#include <string>

#include "opencr_srf/hardware/opencr_base_hardware.hpp"
#include "opencr_srf/opencr_protocol.hpp"
#include "srf_simulator/mounts/arm_mount.hpp"
#include "srf_simulator/mounts/drive_mount.hpp"
#include "srf_simulator/sim_plugin.hpp"

namespace opencr_srf::simulator {

struct SimulatedOpenCrOptions {
  bool noisy = true;
  std::uint32_t seed = 42;
  std::function<void(int frequency_hz, int duration_ms)> buzzer;  // e.g. SimulatedBuzzer::play (empty: only printed)
};

class SimulatedOpenCrHardware final : public opencr_srf::OpenCrBaseHardware, public srf_simulator::SimPlugin {
 public:
  explicit SimulatedOpenCrHardware(SimulatedOpenCrOptions options = {});
  ~SimulatedOpenCrHardware() override;

  // srf_simulator::SimPlugin: needs the robot's DriveMount, uses its ArmMount when it has one
  void initialize(srf_simulator::SimHost& host, srf_simulator::RobotSlot& robot) override;  // attaches to that robot's mount
  void shutdown() override { detach(); }
  void attach(srf_simulator::mounts::DriveMount& drive, srf_simulator::mounts::ArmMount* arm);
  void detach();

  // opencr_srf::OpenCrBaseHardware
  void start() override { connected_.store(true); }
  void stop() override { connected_.store(false); }
  void connect() override { connected_.store(true); }
  void disconnect() override { connected_.store(false); }
  [[nodiscard]] bool is_connected() const override { return connected_.load(); }
  [[nodiscard]] std::optional<bool> arm_torque() const override;
  [[nodiscard]] std::optional<bool> wheel_torque() const override;
  void buzzer(int frequency_hz, int duration_ms) override;
  void tick() override {}
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override;
  [[nodiscard]] opencr_srf::ArmStatus arm_status() const override;
  [[nodiscard]] double left_position() const override;
  [[nodiscard]] double right_position() const override;
  [[nodiscard]] double left_velocity() const override;
  [[nodiscard]] double right_velocity() const override;
  [[nodiscard]] std::optional<opencr_srf::BoardStatus> status() const override;
  [[nodiscard]] double status_age() const override { return 0.0; }
  [[nodiscard]] std::uint64_t error_count() const override { return 0; }
  [[nodiscard]] std::uint64_t bad_lines() const override { return 0; }
  [[nodiscard]] std::string last_error() const override { return {}; }
  [[nodiscard]] const std::string& port() const override { return port_; }
  [[nodiscard]] std::string noise_summary() const;

 protected:
  void send_wheels(const srf_engine::msgs::Twist& command) override;
  void send_arm(const std::array<double, 5>& position) override;
  void send_arm_torque(bool enabled) override;  // off: the arm goes limp (robots with physics), like the real board
  void send_wheel_torque(bool enabled) override;
  void send_arm_reboot(const std::array<bool, 5>& joints) override;

 private:
  struct Noise {
    double sigma = 0.0, bias = 0.0, scale = 0.0;
    [[nodiscard]] double apply(double value, std::mt19937& rng) const {
      std::normal_distribution<double> normal(0.0, 1.0);
      return value * (1.0 + scale) + bias + normal(rng) * sigma;
    }
  };

  SimulatedOpenCrOptions options_;
  srf_simulator::mounts::DriveMount* drive_ = nullptr;
  srf_simulator::mounts::ArmMount* arm_ = nullptr;
  std::atomic<bool> connected_{true};
  std::mt19937 rng_;
  Noise gyro_{0.002, 0.0015, 0.0};
  Noise accel_{0.03, 0.01, 0.0};
  double gyro_bias_walk_ = 2e-5;
  double bias_walk_ = 0.0;
  double yaw_error_ = 0.0;
  double integrated_time_ = 0.0;
  double last_imu_stamp_ = -1.0;
  std::string port_ = "sim";
  std::chrono::steady_clock::time_point started_{std::chrono::steady_clock::now()};
  std::atomic<bool> arm_torque_{true}, wheel_torque_{true};  // the firmware switches both on at boot
  std::mutex arm_command_mutex_;
  opencr_srf::StaleArmCommand stale_arm_;  // arm_command_mutex_ — as OpenCrHardware: the controller's old command must not pull a re-enabled arm back
  mutable std::mutex imu_mutex_;
  std::optional<srf_engine::msgs::Imu> imu_;
};

}  // namespace opencr_srf::simulator
