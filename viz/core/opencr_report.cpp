#include "core/opencr_report.hpp"

#include <exception>
#include <string>

#include "srf_viz/core/models/diagnostics/device_status.hpp"
#include "srf_viz/core/models/diagnostics/diagnostics_row.hpp"

namespace opencr_srf::viz {

using srf_viz::core::Tone;

namespace {
std::string row(const std::string& label) {
  std::string out = label;
  // 한글 한 자 = 두 칸 (UTF-8 3바이트) — 칸 맞춤
  int width = 0;
  for (std::size_t i = 0; i < label.size(); ++i) {
    const auto c = static_cast<unsigned char>(label[i]);
    if ((c & 0xC0) == 0x80) continue;
    width += c >= 0xE0 ? 2 : 1;
  }
  for (; width < 13; ++width) out += ' ';
  return out;
}
}  // namespace

srf_viz::core::Lines OpenCrReport::lines() const {
  const auto& status = status_;
  srf_viz::core::Lines lines;
  lines.push_back({status.name + "  " + (status.message.empty() ? std::string("-") : status.message),
                   srf_viz::core::DiagnosticsRow::level_tone(status.level), true});
  lines.push_back({""});
  const auto get = [&status](const char* key) { return srf_viz::core::DeviceStatus::value(status, key); };
  double volts = -1.0;
  try {
    volts = std::stod(get("battery"));
  } catch (const std::exception&) {
  }
  // 3S Li-ion: 대략 9.6 V (0 %) … 12.6 V (100 %)
  const Tone battery = volts < 0 ? Tone::Dim : volts < 10.35 ? Tone::Error : volts < 11.1 ? Tone::Warn : Tone::Good;
  const std::string last_error = get("last_error");
  lines.push_back({row("배터리") + get("battery") + " V", battery, true});
  lines.push_back({row("바퀴 온도") + "L " + get("left_temperature") + "℃ · R " + get("right_temperature") + "℃", Tone::Normal, true});
  lines.push_back({row("바퀴 전류") + "L " + get("left_current") + " A · R " + get("right_current") + " A", Tone::Normal, true});
  lines.push_back({row("마지막 오류") + last_error, last_error == "-" ? Tone::Good : Tone::Error, true});
  lines.push_back({row("링크") + get("port") + " · 깨진 줄 " + get("bad_lines") + " · 오류 " + get("errors") + " · 나이 " + get("status_age") + " s", Tone::Dim});
  lines.push_back({row("가동") + get("uptime_ms") + " ms", Tone::Dim});
  return lines;
}

}  // namespace opencr_srf::viz
