#pragma once

#include <string>

#include "srf_viz/web/viz_web_plugins.hpp"

namespace opencr_srf::viz {

// OpenCR panel for the web viewer: the browser module /opencr_srf.js (made from viz/web/front/index.ts; this repo's artifacts/viz/web, which
// configure() adds to the gateway's static folders) shows the board's diagnostics status — level, message,
// battery voltage, wheel temperatures/currents, last error, link counters, uptime — and a Beep button
// (host.beep → the gateway's "buzzer" RPC, when the app offers it). diagnostics is forwarded by default.
// A status_name other than the default reaches the module as ?status=<name>.
class OpenCrWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit OpenCrWebPlugin(const std::string& status_name = "OpenCR");
  void configure(srf_viz::web::VizWebHost& host) override;
};

// Adds the plugin as "opencr".
void register_web_plugin(srf_viz::web::VizWebPluginRegistry& registry, std::string status_name = "OpenCR");

}  // namespace opencr_srf::viz
