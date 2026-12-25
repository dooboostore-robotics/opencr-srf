#include "tui/opencr_page.hpp"

#include "core/opencr_report.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"

namespace opencr_srf::viz {

OpenCrPage::OpenCrPage(const srf_viz::core::DeviceStatus& status) : Menu(srf_viz::tr("OpenCR (board · battery)"), Place::Main), status_(status) {}

srf_viz::tui::Lines OpenCrPage::center_lines() {
  const auto status = status_.current();
  if (!status) return {{status_.name() + srf_viz::tr(": no data (not in diagnostics for 3 s)"), srf_viz::core::Tone::Dim}};
  return OpenCrReport(*status).lines();
}

}  // namespace opencr_srf::viz
