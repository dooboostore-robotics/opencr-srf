#pragma once

#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"

#include "opencr_srf/opencr_device.hpp"

namespace opencr_srf {

// "S,1,2,3" -> ("S", [1,2,3]). nullopt if any value is not a number (nan/inf count as numbers).
std::optional<std::pair<std::string, std::vector<double>>> split_line(const std::string& line);

std::optional<BoardStatus> parse_status(const std::vector<double>& values);
std::optional<srf_engine::msgs::Imu> parse_imu(const std::vector<double>& values);
std::optional<std::pair<int, int>> parse_errors(const std::vector<double>& values);
std::optional<bool> arm_connected(const std::vector<double>& values);

// Gyro bias: the firmware measures it only once at boot — if the robot moved then (e.g. power cycled), yaw keeps drifting at rest
//   (seen on the real robot: map↔odom spun at 15°/s while standing). While the wheels are stopped > 0.5 s, track it with a 1 s time constant and subtract
struct GyroBias {
  std::array<double, 3> bias{};
  int still = 0;
  void update(const std::array<double, 3>& gyro, bool wheels_still) {
    if (!wheels_still) {
      still = 0;
      return;
    }
    if (++still < 10) return;  // I lines at 20 Hz — start after 0.5 s stopped (skips the wobble right after stopping)
    for (std::size_t i = 0; i < 3; ++i) bias[i] += 0.05 * (gyro[i] - bias[i]);
  }
};

// On torque on/off and when the serial link is reopened, drop the stale arm command the controller was holding (e.g. stow pose) — the arm must hold the current pose, not go to the old one.
//   The controller rewrites its last command every 50 ms. mark(i): mark that joint's last input stale. filter: values equal to the stale one become NaN (not sent); once it changes (new command) it passes
struct StaleArmCommand {
  static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  std::array<double, 5> last{kNaN, kNaN, kNaN, kNaN, kNaN};
  std::array<double, 5> stale{kNaN, kNaN, kNaN, kNaN, kNaN};
  void mark(std::size_t i) { stale[i] = last[i]; }
  std::array<double, 5> filter(std::array<double, 5> position) {
    for (std::size_t i = 0; i < position.size(); ++i) {
      if (!std::isfinite(position[i])) continue;
      last[i] = position[i];
      if (!std::isfinite(stale[i])) continue;
      if (std::abs(position[i] - stale[i]) <= (i == 4 ? 0.0005 : 0.001)) position[i] = kNaN;
      else stale[i] = kNaN;
    }
    return position;
  }
};

// C,<left rad/s>,<right rad/s>
std::string format_command(double left, double right);
std::string error_text(int code);

}  // namespace opencr_srf
