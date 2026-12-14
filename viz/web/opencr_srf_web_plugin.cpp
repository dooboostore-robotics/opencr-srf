#include "opencr_srf_web_plugin.hpp"

#include <cctype>
#include <cstdio>
#include <memory>

namespace opencr_srf::viz {

namespace {

std::string module_path(const std::string& status_name) {
  std::string module = "/plugins/opencr.js";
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

void OpenCrWebPlugin::configure(srf::viz_web::VizWebHost& host) { host.add_www(OPENCR_SRF_VIZ_WEB_WWW); }

void register_web_plugin(srf::viz_web::VizWebPluginRegistry& registry, std::string status_name) {
  registry.add("opencr", [status_name] { return std::make_unique<OpenCrWebPlugin>(status_name); });
}

}  // namespace opencr_srf::viz
