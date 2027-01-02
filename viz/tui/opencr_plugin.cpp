#include "tui/opencr_plugin.hpp"

#include <utility>

#include "tui/opencr_page.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/go_menu.hpp"

namespace opencr_srf::viz {

OpenCrTuiPlugin::OpenCrTuiPlugin(std::string status_name, std::string menu_key)
    : status_name_(std::move(status_name)), menu_key_(std::move(menu_key)) {}
OpenCrTuiPlugin::~OpenCrTuiPlugin() = default;

void OpenCrTuiPlugin::install(srf_viz::tui::App& app) {
  app.add_lang(OPENCR_SRF_LANG);
  status_ = std::make_unique<srf_viz::core::DeviceStatus>(app.store(), status_name_);
  const srf_viz::core::DeviceStatus& status = *status_;
  app.navigator().route("opencr", [&status](const srf_viz::core::Params&) { return std::make_unique<OpenCrPage>(status); });
  app.window().main_menu().add<srf_viz::tui::GoMenu>(menu_key_, srf_viz::i18n::tr_later("opencr-srf.opencr.opencr_board_battery"), app.window(), [&app] { return app.navigator().make("opencr"); });
}

}  // namespace opencr_srf::viz
