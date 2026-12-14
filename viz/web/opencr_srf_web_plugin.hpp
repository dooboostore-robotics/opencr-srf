#pragma once

#include <string>

#include "srf/viz_web/viz_web_plugins.hpp"

namespace opencr_srf::viz {

// OpenCR panel for the web viewer: the browser module /plugins/opencr.js (this repo's viz/web/www, which
// configure() adds to the gateway's static folders) shows the board's diagnostics status — level, message,
// battery voltage, wheel temperatures/currents, last error, link counters, uptime — and a Beep button
// (host.beep → the gateway's "buzzer" RPC, when the app offers it). diagnostics is forwarded by default.
// A status_name other than the default reaches the module as ?status=<name>.
class OpenCrWebPlugin final : public srf::viz_web::VizWebPlugin {
 public:
  explicit OpenCrWebPlugin(const std::string& status_name = "OpenCR");
  void configure(srf::viz_web::VizWebHost& host) override;
};

// Adds the plugin as "opencr".
void register_web_plugin(srf::viz_web::VizWebPluginRegistry& registry, std::string status_name = "OpenCR");

}  // namespace opencr_srf::viz
