#pragma once
// opencr-srf 기능 (터미널): diagnostics 의 "OpenCR" 항목을 지켜보고, 경로 "opencr" 로 OpenCrPage, 메인 메뉴 한 줄.
// status_name = 노드의 진단 이름, menu_key = 탭의 이름 (다른 탭과 달라야 한다).
#include <memory>
#include <string>

#include "srf_viz/core/i18n.hpp"
#include "srf_viz/tui/plugin.hpp"

namespace srf_viz::core {
class DeviceStatus;
}

namespace opencr_srf::viz {

class OpenCrTuiPlugin final : public srf_viz::tui::Plugin {
 public:
  explicit OpenCrTuiPlugin(std::string status_name = "OpenCR", std::string menu_key = "c");
  ~OpenCrTuiPlugin() override;
  [[nodiscard]] srf_viz::tui::PluginInfo info() const override { return {"opencr", srf_viz::tr("opencr-srf.opencr.opencr_board_battery")}; }
  void install(srf_viz::tui::App& app) override;

 private:
  std::string status_name_;
  std::string menu_key_;
  std::unique_ptr<srf_viz::core::DeviceStatus> status_;
};

}  // namespace opencr_srf::viz
