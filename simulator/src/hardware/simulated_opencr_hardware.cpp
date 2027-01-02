#include "opencr_srf/simulator/hardware/simulated_opencr_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "srf_engine/math.hpp"

namespace opencr_srf::simulator {

namespace {
constexpr int kEncoderTicks = 4096;
double quantize_encoder(double angle) {
  const double step = 2.0 * 3.14159265358979323846 / static_cast<double>(kEncoderTicks);
  return std::round(angle / step) * step;
}
}  // namespace

SimulatedOpenCrHardware::SimulatedOpenCrHardware(SimulatedOpenCrOptions options)
    : srf_simulator::SimPlugin({"opencr_srf.opencr", "OpenCR (sim)", "1.0", {"DriveMount", "ArmMount"}}), options_(std::move(options)), rng_(options_.seed) {}

SimulatedOpenCrHardware::~SimulatedOpenCrHardware() { detach(); }

void SimulatedOpenCrHardware::initialize(srf_simulator::SimHost& /*host*/, srf_simulator::RobotSlot& robot) {
  auto* drive = robot.mount<srf_simulator::mounts::DriveMount>();
  if (drive == nullptr) {
    std::fprintf(stderr, "[opencr_srf::simulator] the robot has no DriveMount — the board is idle\n");
    return;
  }
  attach(*drive, robot.mount<srf_simulator::mounts::ArmMount>());
}

void SimulatedOpenCrHardware::attach(srf_simulator::mounts::DriveMount& drive, srf_simulator::mounts::ArmMount* arm) {
  drive_ = &drive;
  arm_ = arm;
  drive.set_imu_callback([this](const srf_engine::msgs::Imu& imu) {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_ = imu;
  });
}

void SimulatedOpenCrHardware::detach() {
  if (drive_ != nullptr) drive_->set_imu_callback({});
  drive_ = nullptr;
  arm_ = nullptr;
}

void SimulatedOpenCrHardware::send_wheels(const srf_engine::msgs::Twist& command) {
  if (drive_ != nullptr) drive_->set_command(command);
}

void SimulatedOpenCrHardware::send_arm(const std::array<double, 5>& position) {
  if (arm_ == nullptr) return;
  std::array<double, 5> fresh;
  {
    std::lock_guard<std::mutex> lock(arm_command_mutex_);
    fresh = stale_arm_.filter(position);
  }
  arm_->set_arm_command(std::vector<double>(fresh.begin(), fresh.end()));
}

void SimulatedOpenCrHardware::send_arm_torque(bool enabled) {
  if (arm_ == nullptr) return;
  {
    std::lock_guard<std::mutex> lock(arm_command_mutex_);
    for (std::size_t i = 0; i < 5; ++i) stale_arm_.mark(i);
  }
  arm_->set_arm_torque(enabled);
  arm_torque_.store(enabled);
}

void SimulatedOpenCrHardware::send_wheel_torque(bool enabled) {
  if (drive_ == nullptr) return;
  drive_->set_wheel_torque(enabled);
  wheel_torque_.store(enabled);
}

std::optional<bool> SimulatedOpenCrHardware::arm_torque() const { return arm_ != nullptr ? std::optional<bool>(arm_torque_.load()) : std::nullopt; }
std::optional<bool> SimulatedOpenCrHardware::wheel_torque() const { return drive_ != nullptr ? std::optional<bool>(wheel_torque_.load()) : std::nullopt; }
void SimulatedOpenCrHardware::send_arm_reboot(const std::array<bool, 5>&) {}

void SimulatedOpenCrHardware::buzzer(int frequency_hz, int duration_ms) {
  std::printf("[opencr_srf::simulator] buzzer %d Hz %d ms\n", frequency_hz, duration_ms);
  std::fflush(stdout);
  if (options_.buzzer) options_.buzzer(frequency_hz, duration_ms);
}

std::optional<srf_engine::msgs::Imu> SimulatedOpenCrHardware::consume_imu() {
  std::lock_guard<std::mutex> lock(imu_mutex_);
  auto imu = std::move(imu_);
  imu_.reset();
  if (!imu || !options_.noisy) return imu;
  const double dt = last_imu_stamp_ < 0.0 ? 0.01 : std::max(0.0, imu->header.stamp - last_imu_stamp_);
  last_imu_stamp_ = imu->header.stamp;
  integrated_time_ += dt;
  std::normal_distribution<double> walk(0.0, 1.0);
  bias_walk_ += walk(rng_) * gyro_bias_walk_ * std::sqrt(std::max(dt, 1e-6));
  const double true_angular = imu->angular_velocity.z;
  // SRF_SIM_GYRO_SCALE: gyro scale error (1.03 = reads 3 % more turn than made, 11° per turn) — odom drifting while turning, for SLAM tests
  static const double gyro_scale = std::getenv("SRF_SIM_GYRO_SCALE") ? std::atof(std::getenv("SRF_SIM_GYRO_SCALE")) : 1.0;
  const double measured_angular = gyro_.apply(true_angular * gyro_scale, rng_) + bias_walk_;
  yaw_error_ += (measured_angular - true_angular) * dt;
  imu->orientation = srf_engine::math::from_yaw(srf_engine::math::yaw_of(imu->orientation) + yaw_error_);
  imu->angular_velocity.z = measured_angular;
  imu->linear_acceleration.x = accel_.apply(imu->linear_acceleration.x, rng_);
  imu->linear_acceleration.y = accel_.apply(imu->linear_acceleration.y, rng_);
  imu->linear_acceleration.z = accel_.apply(imu->linear_acceleration.z, rng_);
  const double yaw_sigma = std::abs(gyro_.bias) * integrated_time_ + gyro_.sigma * std::sqrt(integrated_time_);
  imu->orientation_covariance[8] = yaw_sigma * yaw_sigma;
  const double gyro_variance = gyro_.sigma * gyro_.sigma + gyro_.bias * gyro_.bias;
  imu->angular_velocity_covariance[0] = gyro_variance;
  imu->angular_velocity_covariance[4] = gyro_variance;
  imu->angular_velocity_covariance[8] = gyro_variance;
  const double accel_variance = accel_.sigma * accel_.sigma + accel_.bias * accel_.bias;
  imu->linear_acceleration_covariance[0] = accel_variance;
  imu->linear_acceleration_covariance[4] = accel_variance;
  imu->linear_acceleration_covariance[8] = accel_variance;
  return imu;
}

opencr_srf::ArmStatus SimulatedOpenCrHardware::arm_status() const {
  opencr_srf::ArmStatus status;
  if (arm_ == nullptr) return status;
  const srf_simulator::mounts::ArmState arm = arm_->arm_state();
  for (std::size_t i = 0; i < 5 && i < arm.position.size(); ++i) {
    status.position[i] = arm.position[i];
    if (i < arm.velocity.size()) status.velocity[i] = arm.velocity[i];
  }
  // Current (A) of the XM430 joints: effort / torque constant (about 1.8 N·m/A) + idle current
  for (std::size_t i = 0; i < 4 && i < arm.effort.size(); ++i) status.current[i] = 0.05 + std::abs(arm.effort[i]) / 1.8;
  // Gripper as the real board reads it (2026-12-08, 13 grasps): pressing an object pins the current at its ~0.598 A limit;
  //   closed on nothing it reads 0 A at position 0 (the real OpenCR reads a closed gripper as 0.0000, never below)
  status.position[4] = std::max(0.0, status.position[4]);
  //   Both fingers on the same object counts as pressing even when a thin soft object lets the joint hit its limit and the
  //   motor effort drops near 0 — the real board still reads the current limit while it holds
  const double grip_effort = arm.effort.size() > 4 ? std::abs(arm.effort[4]) : 0.0;
  status.current[4] = (arm.gripping || (arm.grip_force_limit > 0.0 && grip_effort >= 0.5 * arm.grip_force_limit)) ? 0.598 : 0.0;
  status.present = true;
  return status;
}

double SimulatedOpenCrHardware::left_position() const {
  if (drive_ == nullptr) return 0.0;
  return options_.noisy ? quantize_encoder(drive_->left_position()) : drive_->left_position();
}
double SimulatedOpenCrHardware::right_position() const {
  if (drive_ == nullptr) return 0.0;
  return options_.noisy ? quantize_encoder(drive_->right_position()) : drive_->right_position();
}
double SimulatedOpenCrHardware::left_velocity() const { return drive_ != nullptr ? drive_->left_velocity() : 0.0; }
double SimulatedOpenCrHardware::right_velocity() const { return drive_ != nullptr ? drive_->right_velocity() : 0.0; }

std::optional<opencr_srf::BoardStatus> SimulatedOpenCrHardware::status() const {
  if (drive_ == nullptr) return std::nullopt;
  opencr_srf::BoardStatus board;
  const double left = drive_->left_velocity(), right = drive_->right_velocity();
  const double load = std::abs(left) + std::abs(right);
  board.left_position = drive_->left_position();
  board.right_position = drive_->right_position();
  board.left_velocity = left;
  board.right_velocity = right;
  board.left_current = 0.18 + std::abs(left) * 0.55;
  board.right_current = 0.18 + std::abs(right) * 0.55;
  board.left_temperature = 29.0 + load * 4.0;
  board.right_temperature = 29.0 + load * 4.0;
  board.battery_voltage = std::clamp(12.4 - load * 0.01, 10.5, 12.6);
  board.uptime_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started_).count();
  return board;
}

std::string SimulatedOpenCrHardware::noise_summary() const {
  if (!options_.noisy) return "off";
  char buffer[192];
  std::snprintf(buffer, sizeof(buffer), "encoder=%d ticks gyro sigma=%.4f rad/s bias=%.4f accel sigma=%.3f m/s^2 bias=%.3f", kEncoderTicks, gyro_.sigma,
                gyro_.bias, accel_.sigma, accel_.bias);
  return buffer;
}

}  // namespace opencr_srf::simulator
