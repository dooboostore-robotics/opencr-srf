#include "opencr_srf/hardware/opencr_hardware.hpp"

#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <thread>
#include <utility>

#include "srf_engine/util/serial.hpp"

namespace opencr_srf {

namespace {

std::pair<double, double> wheel_speeds(const srf_engine::msgs::Twist& command, double wheel_radius,
                                       double wheel_separation, double max_wheel) {
  const double half = wheel_separation / 2.0;
  double left = (command.linear.x - command.angular.z * half) / wheel_radius;
  double right = (command.linear.x + command.angular.z * half) / wheel_radius;
  const double peak = std::max(std::abs(left), std::abs(right));
  if (max_wheel > 0.0 && peak > max_wheel) {
    left = left * max_wheel / peak;
    right = right * max_wheel / peak;
  }
  return {left, right};
}
}  // namespace

OpenCrHardware::OpenCrHardware(double wheel_radius, double wheel_separation, std::string port, int baud,
                           double command_period, double command_timeout, double left_dir, double right_dir,
                           double max_wheel)
    : wheel_radius_(wheel_radius),
      wheel_separation_(wheel_separation),
      port_(std::move(port)),
      baud_(baud),
      command_period_(command_period),
      command_timeout_(command_timeout),
      left_dir_(left_dir),
      right_dir_(right_dir),
      max_wheel_(max_wheel),
      last_write_(std::chrono::steady_clock::now()),
      last_send_(std::chrono::steady_clock::now()) {}

OpenCrHardware::~OpenCrHardware() { stop(); }

void OpenCrHardware::start() {
  if (reader_thread_.joinable()) {
    return;
  }
  stop_.store(false);
  auto_connect_.store(true);
  reader_thread_ = std::thread([this] { reader_loop(); });
}

void OpenCrHardware::stop() {
  if (stop_.exchange(true)) {
    return;
  }
  auto_connect_.store(false);
  if (connected_.load()) {
    (void)write_command(format_command(0.0, 0.0));
  }
  // 읽기 스레드를 먼저 끝낸다 (poll 100 ms 뒤 stop_ 을 본다): 읽는 중에 닫으면 그 fd 번호를 다른 스레드가 새로 열어, 남의 fd 를 읽는다
  if (reader_thread_.joinable() && reader_thread_.get_id() != std::this_thread::get_id()) {
    reader_thread_.join();
  }
  close_fd();
}

void OpenCrHardware::connect() {
  if (is_connected()) {
    return;
  }
  auto_connect_.store(true);
  if (!reader_thread_.joinable()) {
    start();
  }
}

void OpenCrHardware::disconnect() {
  auto_connect_.store(false);
  if (connected_.load()) {
    (void)write_command(format_command(0.0, 0.0));
  }
  close_fd();
}

void OpenCrHardware::send_arm(const std::array<double, 5>& command) {
  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(arm_command_mutex_);
  const std::array<double, 5> position = stale_arm_.filter(command);
  if (std::none_of(position.begin(), position.end(), [](double v) { return std::isfinite(v); })) return;  // only stale commands — the firmware holds the current pose
  bool same = has_arm_target_;
  for (std::size_t i = 0; i < position.size() && same; ++i) {
    if (!std::isfinite(position[i])) {
      continue;  // NaN = hold, not compared
    }
    same = std::isfinite(last_arm_target_[i]) &&
           std::abs(position[i] - last_arm_target_[i]) <= (i == 4 ? 0.0005 : 0.001);
  }
  // Resend every 300ms even for the same target. Without A for 500ms, OpenCR
  // overwrites the target with the current position ("hold current pose"), so if left alone
  // the gravity-sagged position becomes the new target and the arm keeps sinking.
  if (same && now - last_arm_write_ < std::chrono::milliseconds(kArmKeepaliveMs)) {
    return;
  }
  last_arm_target_ = position;
  has_arm_target_ = true;
  last_arm_write_ = now;
  send_arm_line(position);
}

// Keep holding the target even if the command source drops (UI reload, node restart).
// Without this, 500ms after A stops the firmware takes the current (sagged) pose as the new target.
void OpenCrHardware::arm_keepalive(std::chrono::steady_clock::time_point now) {
  std::lock_guard<std::mutex> lock(arm_command_mutex_);
  if (!has_arm_target_ || now - last_arm_write_ < std::chrono::milliseconds(kArmKeepaliveMs)) {
    return;
  }
  last_arm_write_ = now;
  send_arm_line(last_arm_target_);
}

void OpenCrHardware::drop_arm_target() {
  has_arm_target_ = false;
  last_arm_target_.fill(std::numeric_limits<double>::quiet_NaN());
  for (std::size_t i = 0; i < 5; ++i) stale_arm_.mark(i);
}

void OpenCrHardware::send_arm_line(const std::array<double, 5>& position) {
  std::string line = "A";
  char buffer[32];
  for (double value : position) {
    line += ",";
    if (std::isfinite(value)) {
      std::snprintf(buffer, sizeof(buffer), "%.5f", value);
      line += buffer;
    }
  }
  (void)write_command(line);
}

void OpenCrHardware::buzzer(int frequency_hz, int duration_ms) {
  const int frequency = std::clamp(frequency_hz, 100, 8000);
  const int duration = std::clamp(duration_ms, 10, 2000);
  (void)write_command("B," + std::to_string(frequency) + "," + std::to_string(duration));
}

void OpenCrHardware::send_arm_torque(bool enabled) {
  {
    // On torque on/off drop the hold target and the controller's stale command — torque on holds the current pose (the firmware targets it)
    std::lock_guard<std::mutex> lock(arm_command_mutex_);
    drop_arm_target();
  }
  const int on = enabled ? 1 : 0;
  send_torque_line(enabled ? "AT,1" : "AT,0", {on, on, on, on, on});
}

void OpenCrHardware::send_arm_torque_joints(const std::array<int, 5>& on) {
  std::string line = "AT";
  {
    // Changed joints drop their hold target — so re-enabling after moving by hand doesn't jump back (the firmware targets the current pose on enable)
    std::lock_guard<std::mutex> lock(arm_command_mutex_);
    for (std::size_t i = 0; i < on.size(); ++i) {
      line += on[i] < 0 ? "," : on[i] ? ",1" : ",0";
      if (on[i] >= 0) last_arm_target_[i] = std::numeric_limits<double>::quiet_NaN(), stale_arm_.mark(i);
    }
    has_arm_target_ = std::any_of(last_arm_target_.begin(), last_arm_target_.end(), [](double v) { return std::isfinite(v); });
  }
  send_torque_line(line, on);
}

void OpenCrHardware::send_torque_line(const std::string& line, const std::array<int, 5>& on) {
  const bool present = arm_status().present;  // the firmware ignores AT until it has found the arm (no M lines before that)
  std::lock_guard<std::mutex> lock(torque_mutex_);
  const bool sent = write_command(line) && present;
  for (std::size_t i = 0; i < on.size(); ++i) {
    if (on[i] >= 0) arm_torque_[i] = sent ? on[i] : -1;
  }
}

void OpenCrHardware::send_wheel_torque(bool enabled) {
  std::lock_guard<std::mutex> lock(torque_mutex_);
  wheel_torque_ = write_command(enabled ? "T,1" : "T,0") ? (enabled ? 1 : 0) : -1;
}

std::optional<bool> OpenCrHardware::arm_torque() const {
  std::lock_guard<std::mutex> lock(torque_mutex_);
  if (std::any_of(arm_torque_.begin(), arm_torque_.end(), [](int on) { return on > 0; })) return true;
  if (std::any_of(arm_torque_.begin(), arm_torque_.end(), [](int on) { return on < 0; })) return std::nullopt;
  return false;
}

std::array<int, 5> OpenCrHardware::arm_torque_joints() const {
  std::lock_guard<std::mutex> lock(torque_mutex_);
  return arm_torque_;
}

std::optional<bool> OpenCrHardware::wheel_torque() const {
  std::lock_guard<std::mutex> lock(torque_mutex_);
  return wheel_torque_ < 0 ? std::nullopt : std::optional<bool>(wheel_torque_ > 0);
}

void OpenCrHardware::send_arm_reboot(const std::array<bool, 5>& joints) {
  {
    // The controller's command is not marked stale, on purpose: a person asks for the reboot, and the firmware returns the joint slowly
    std::lock_guard<std::mutex> lock(arm_command_mutex_);
    last_arm_target_.fill(std::numeric_limits<double>::quiet_NaN());
    has_arm_target_ = false;
  }
  std::string line = "AR";
  std::array<int, 5> on{};
  for (std::size_t i = 0; i < joints.size(); ++i) {
    line += joints[i] ? ",1" : ",0";
    on[i] = joints[i] ? 1 : -1;  // the firmware switches a rebooted joint's torque on
  }
  send_torque_line(line, on);
}

void OpenCrHardware::reboot_arm_all() {
  reboot_arm({true, true, true, true, true});
}

ArmStatus OpenCrHardware::arm_status() const {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  return arm_status_;
}

void OpenCrHardware::send_wheels(const srf_engine::msgs::Twist& command) {
  const auto [left, right] = wheel_speeds(command, wheel_radius_, wheel_separation_, max_wheel_);
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    target_left_ = left * left_dir_;
    target_right_ = right * right_dir_;
    last_write_ = std::chrono::steady_clock::now();
  }
}

void OpenCrHardware::tick() {
  const auto now = std::chrono::steady_clock::now();
  // Arm target hold — handled first, independent of the wheel command period.
  arm_keepalive(now);
  double left = 0.0;
  double right = 0.0;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (now - last_write_ > std::chrono::duration<double>(command_timeout_)) {
      target_left_ = 0.0;
      target_right_ = 0.0;
      last_write_ = now;
    }
    if (now - last_send_ < std::chrono::duration<double>(command_period_)) {
      return;
    }
    last_send_ = now;
    left = target_left_;
    right = target_right_;
  }
  const bool sent = write_command(format_command(left, right));
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (!sent && !send_failed_) {
      send_failed_ = true;
    } else if (sent) {
      send_failed_ = false;
    }
  }
}

bool OpenCrHardware::write_command(const std::string& line) {
  std::lock_guard<std::mutex> lock(fd_mutex_);
  if (fd_ < 0) {
    return false;
  }
  if (!srf_engine::serial::write_line(fd_, line)) {
    std::lock_guard<std::mutex> error_lock(error_mutex_);
    last_error_ = "OpenCR write failed";
    error_count_.fetch_add(1);
    return false;
  }
  return true;
}

void OpenCrHardware::close_fd() {
  std::lock_guard<std::mutex> lock(fd_mutex_);
  if (fd_ >= 0) {
    srf_engine::serial::close_serial(fd_);
    fd_ = -1;
  }
  connected_.store(false);
}

void OpenCrHardware::reader_loop() {
  std::string buffer;
  while (!stop_.load()) {
    int fd = -1;
    {
      std::lock_guard<std::mutex> lock(fd_mutex_);
      fd = fd_;
    }
    if (fd < 0) {
      if (!auto_connect_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        continue;
      }
      const int opened = srf_engine::serial::open_serial(port_, baud_);
      if (opened < 0) {
        for (int i = 0; i < 10 && !stop_.load(); ++i) {
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(torque_mutex_);
        arm_torque_.fill(-1), wheel_torque_ = -1;  // a restarted board has everything on, a replugged cable has not
      }
      {
        std::lock_guard<std::mutex> arm_lock(arm_command_mutex_);  // before fd_mutex_, as send_arm() does
        std::lock_guard<std::mutex> lock(fd_mutex_);
        if (stop_.load()) {
          srf_engine::serial::close_serial(opened);
          return;
        }
        if (!auto_connect_.load()) {
          srf_engine::serial::close_serial(opened);
          continue;
        }
        drop_arm_target();  // the arm may have sagged or been moved by hand while the link was down: no jump back to the old target
        fd_ = opened;
      }
      {
        std::lock_guard<std::mutex> lock(arm_mutex_);
        arm_status_.present = false;  // the pose is from before: wait for the first M line
      }
      connected_.store(true);
      buffer.clear();
      std::fprintf(stderr, "[opencr_srf] OpenCR connected: %s (%d baud)\n", port_.c_str(), baud_);
      std::fflush(stderr);
    }
    {
      std::lock_guard<std::mutex> lock(fd_mutex_);
      fd = fd_;
    }
    if (fd < 0) {
      continue;
    }
    pollfd descriptor{fd, POLLIN, 0};
    const int ready = ::poll(&descriptor, 1, 100);
    if (ready <= 0) {
      continue;
    }
    if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
      close_fd();
      continue;
    }
    char data[4096];
    const ssize_t count = ::read(fd, data, sizeof(data));
    if (count <= 0) {
      if (count < 0 && (errno == EINTR || errno == EAGAIN)) {
        continue;
      }
      close_fd();
      continue;
    }
    buffer.append(data, static_cast<std::size_t>(count));
    std::size_t newline = 0;
    while ((newline = buffer.find('\n')) != std::string::npos) {
      std::string line = buffer.substr(0, newline);
      buffer.erase(0, newline + 1);
      if (!line.empty() && line.back() == '\r') {
        line.pop_back();
      }
      if (!line.empty()) {
        on_line(line);
      }
    }
    if (buffer.size() > 4096) {
      buffer.clear();
    }
  }
  close_fd();
}

void OpenCrHardware::on_line(const std::string& line) {
  const auto parsed = split_line(line);
  if (!parsed) {
    bad_lines_.fetch_add(1);
    return;
  }
  const auto& [kind, values] = *parsed;
  if (kind == "S") {
    const auto status_value = parse_status(values);
    if (!status_value) {
      bad_lines_.fetch_add(1);
      return;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    status_ = *status_value;
    status_time_ = std::chrono::steady_clock::now();
    left_position_ = status_value->left_position * left_dir_;
    right_position_ = status_value->right_position * right_dir_;
    left_velocity_ = status_value->left_velocity * left_dir_;
    right_velocity_ = status_value->right_velocity * right_dir_;
  } else if (kind == "I") {
    const auto imu = parse_imu(values);
    if (!imu) {
      bad_lines_.fetch_add(1);
      return;
    }
    bool still = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      still = std::abs(left_velocity_) < 0.02 && std::abs(right_velocity_) < 0.02;  // rad/s
    }
    std::lock_guard<std::mutex> lock(imu_mutex_);
    gyro_bias_.update({imu->angular_velocity.x, imu->angular_velocity.y, imu->angular_velocity.z}, still);
    pending_imu_ = *imu;
    pending_imu_->angular_velocity.x -= gyro_bias_.bias[0];
    pending_imu_->angular_velocity.y -= gyro_bias_.bias[1];
    pending_imu_->angular_velocity.z -= gyro_bias_.bias[2];
  } else if (kind == "M") {
    if (values.size() < 15) {
      bad_lines_.fetch_add(1);
      return;
    }
    std::lock_guard<std::mutex> lock(arm_mutex_);
    for (std::size_t i = 0; i < 5; ++i) {
      arm_status_.position[i] = values[i * 3];
      arm_status_.velocity[i] = values[i * 3 + 1];
      arm_status_.current[i] = values[i * 3 + 2];
      if (15 + i < values.size()) {
        arm_status_.temperature[i] = values[15 + i];
      }
    }
    arm_status_.present = false;
    for (std::size_t i = 0; i < 4; ++i) {
      arm_status_.present = arm_status_.present || std::isfinite(arm_status_.position[i]);
    }
  } else if (kind == "F") {
    if (values.size() < 5) {
      bad_lines_.fetch_add(1);
      return;
    }
    std::lock_guard<std::mutex> lock(arm_mutex_);
    for (std::size_t i = 0; i < 5; ++i) {
      arm_status_.error[i] = std::isfinite(values[i]) ? static_cast<int>(values[i]) : -1;
    }
  } else if (kind == "E") {
    const auto errors = parse_errors(values);
    if (!errors) {
      bad_lines_.fetch_add(1);
      return;
    }
    if (*errors != previous_errors_) {
      previous_errors_ = *errors;
      for (int code : {errors->first, errors->second}) {
        if (code != 0) {
          error_count_.fetch_add(1);
          std::lock_guard<std::mutex> lock(error_mutex_);
          last_error_ = "wheel error: " + error_text(code);
        }
      }
    }
  }
  // M (arm) is not used here. Unknown lines are ignored (new firmware lines don't break us).
}

std::optional<srf_engine::msgs::Imu> OpenCrHardware::consume_imu() {
  std::lock_guard<std::mutex> lock(imu_mutex_);
  if (!pending_imu_) {
    return std::nullopt;
  }
  auto value = pending_imu_;
  pending_imu_.reset();
  return value;
}

double OpenCrHardware::left_position() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return left_position_;
}
double OpenCrHardware::right_position() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return right_position_;
}
double OpenCrHardware::left_velocity() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return left_velocity_;
}
double OpenCrHardware::right_velocity() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return right_velocity_;
}
std::optional<BoardStatus> OpenCrHardware::status() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return status_;
}
double OpenCrHardware::status_age() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!status_) {
    return std::numeric_limits<double>::infinity();
  }
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - status_time_).count();
}
std::string OpenCrHardware::last_error() const {
  std::lock_guard<std::mutex> lock(error_mutex_);
  return last_error_;
}

}  // namespace opencr_srf
