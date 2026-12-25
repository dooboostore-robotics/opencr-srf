#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

namespace opencr_srf {

// On torque on/off and when the serial link is reopened, drop the stale arm command the controller was holding (e.g. stow pose) — the arm must hold the current pose, not go to the old one.
//   The controller rewrites its last command every 50 ms. mark(i): mark that joint's last input stale. filter: values equal to the stale one become NaN (not sent); once it changes (new command) it passes
//   quiet: how many times in a row a target must have come unchanged before a change counts as new (0: any change). A target that still streams (a leader arm, a trajectory) is not a new one
struct StaleArmCommand {
  static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  std::array<double, 5> last{kNaN, kNaN, kNaN, kNaN, kNaN};
  std::array<double, 5> stale{kNaN, kNaN, kNaN, kNaN, kNaN};
  int quiet = 0;
  std::array<double, 5> held{kNaN, kNaN, kNaN, kNaN, kNaN};  // the target those repeats are of
  std::array<int, 5> repeats{};  // of the same target, counted also while nothing is stale
  void mark(std::size_t i) { stale[i] = last[i]; }
  std::array<double, 5> filter(std::array<double, 5> position) {
    for (std::size_t i = 0; i < position.size(); ++i) {
      if (!std::isfinite(position[i])) continue;
      const double same = i == 4 ? 0.0005 : 0.001;
      const int before = std::abs(position[i] - held[i]) <= same ? ++repeats[i] : std::exchange(repeats[i], 0);
      if (repeats[i] == 0) held[i] = position[i];
      last[i] = position[i];
      if (!std::isfinite(stale[i])) continue;
      if (quiet == 0 ? std::abs(position[i] - stale[i]) > same : repeats[i] == 0 && before >= quiet) stale[i] = kNaN;
      else position[i] = kNaN;
    }
    return position;
  }
};

}  // namespace opencr_srf
