#pragma once

#include <string>

#include "srf_viz/web/viz_web_plugins.hpp"
#include "srf_viz/web/web_rpc.hpp"

namespace opencr_srf::viz {

// OpenCR panel for the web viewer: the browser module /opencr_srf.js (made from viz/web/front/index.ts; this repo's artifacts/viz/web, which
// configure() adds to the gateway's static folders) shows the board's diagnostics status — level, message,
// battery voltage, wheel temperatures/currents, last error, link counters, uptime — and a Beep button
// (host.beep → the gateway's "buzzer" RPC, when the app adds it: add_buzzer_service). diagnostics is forwarded by default.
// A status_name other than the default reaches the module as ?status=<name>.
class OpenCrWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit OpenCrWebPlugin(const std::string& status_name = "OpenCR");
  void configure(srf_viz::web::VizWebHost& host) override;
};

// Adds the plugin as "opencr".
void register_web_plugin(srf_viz::web::VizWebPluginRegistry& registry, std::string status_name = "OpenCR");

// The "buzzer" RPC {frequency: Hz, duration: ms} → the robot's buzzer service (opencr_srf/buzzer.hpp). For viewers of robots that offer one.
void add_buzzer_service(srf_viz::web::WebRpc& rpc, srf_engine::Context& context);

}  // namespace opencr_srf::viz
