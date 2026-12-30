#pragma once
#include <algorithm>

namespace opencr_srf {

// How full the battery of the board is (3S Li-ion): 9.6 V = 0 %, 12.6 V = 100 %. The voltage sags while the wheels pull, so a hint only. NaN stays NaN
[[nodiscard]] inline double battery_percent(double volts) { return std::clamp((volts - 9.6) / 3.0 * 100.0, 0.0, 100.0); }

}  // namespace opencr_srf
