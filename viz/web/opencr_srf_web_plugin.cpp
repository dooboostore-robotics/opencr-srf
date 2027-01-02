#include "opencr_srf_web_plugin.hpp"

#include "opencr_srf/buzzer.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/qos.hpp"

#include <cctype>
#include <cstdio>
#include <memory>

namespace opencr_srf::viz {

namespace {

std::string module_path(const std::string& status_name) {
  std::string module = "/opencr_srf.js";
  if (status_name == "OpenCR") return module;
  module += "?status=";
  for (const unsigned char c : status_name) {
    char escaped[4];
    std::snprintf(escaped, sizeof(escaped), "%%%02X", c);
    module += std::isalnum(c) != 0 ? std::string(1, static_cast<char>(c)) : std::string(escaped);
  }
  return module;
}

}  // namespace

OpenCrWebPlugin::OpenCrWebPlugin(const std::string& status_name)
    : VizWebPlugin({"opencr", "OpenCR", module_path(status_name)}) {}

void OpenCrWebPlugin::configure(srf_viz::web::VizWebHost& host) {
  host.add_www(OPENCR_SRF_VIZ_WEB_WWW);
  host.add_lang(OPENCR_SRF_LANG);
  host.add_topic({"imu", srf_engine::net::Kind::Imu, srf_engine::QOS_SENSOR_DATA});  // the board's IMU (was in srf-viz's default list)
}

void register_web_plugin(srf_viz::web::VizWebPluginRegistry& registry, std::string status_name) {
  registry.add("opencr", [status_name] { return std::make_unique<OpenCrWebPlugin>(status_name); });
}

void add_buzzer_service(srf_viz::web::WebRpc& rpc, srf_engine::Context& context) {
  register_buzzer_codecs();
  rpc.add_service("buzzer", [&context](const srf_engine::Json& params) {
    BuzzerRequest request;
    request.frequency = static_cast<std::int32_t>(params["frequency"].as_int(2000));
    request.duration = static_cast<std::int32_t>(params["duration"].as_int(150));
    const auto response = context.services().call<BuzzerRequest, BuzzerResponse>(BUZZER_SERVICE, request);
    srf_engine::Json result = srf_engine::Json::object();
    result["success"] = response.success;
    result["message"] = response.message;
    return result;
  });
}

}  // namespace opencr_srf::viz
