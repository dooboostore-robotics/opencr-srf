#pragma once

#include <string>

#include "srf_viz/tui/tui_plugin.hpp"

namespace opencr_srf::viz {

// Adds the "opencr" terminal-viewer tab: the board's diagnostics status (level, message, battery voltage,
// wheel temperatures/currents, last error, link counters, uptime). Reads only the diagnostics topic.
// status_name is the node's diagnostics_name ("OpenCR").
void register_tui_plugin(srf_viz::tui::TuiPluginRegistry& registry, std::string status_name = "OpenCR");

}  // namespace opencr_srf::viz
