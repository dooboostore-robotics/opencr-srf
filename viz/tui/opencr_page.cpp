#include "tui/opencr_page.hpp"

#include "core/opencr_report.hpp"
#include "srf_viz/core/models/diagnostics/device_status.hpp"

namespace opencr_srf::viz {

OpenCrPage::OpenCrPage(const srf_viz::core::DeviceStatus& status) : Menu("OpenCR (보드 · 배터리)", Place::Main), status_(status) {}

srf_viz::tui::Lines OpenCrPage::center_lines() {
  const auto status = status_.current();
  if (!status) return {{status_.name() + ": 데이터 없음 (3 초 동안 diagnostics 에 없다)", srf_viz::core::Tone::Dim}};
  return OpenCrReport(*status).lines();
}

}  // namespace opencr_srf::viz
