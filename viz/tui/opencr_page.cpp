#include "tui/opencr_page.hpp"

#include "core/opencr_report.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"

namespace opencr_srf::viz {

OpenCrPage::OpenCrPage(const srf_viz::core::DeviceStatus& status) : Menu(srf_viz::i18n::tr_later("opencr-srf.opencr.opencr_board_battery"), Place::Main), status_(status) {}

srf_viz::tui::Lines OpenCrPage::center_lines() {
  const auto status = status_.current();
  if (!status) return {{status_.name() + srf_viz::tr("opencr-srf.opencr.no_data_not_in_diagnostics"), srf_viz::core::Tone::Dim}};
  return OpenCrReport(*status).lines();
}

}  // namespace opencr_srf::viz
