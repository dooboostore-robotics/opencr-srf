#include "core/opencr_report.hpp"

#include <exception>
#include <limits>
#include <string>
#include <utility>

#include "srf_viz/core/models/diagnostics/device_status.hpp"
#include "srf_viz/core/models/diagnostics/diagnostics_row.hpp"

namespace opencr_srf::viz {

using srf_viz::core::Tone;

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
  const Tone battery = volts < 0 ? Tone::Dim : volts < 10.35 ? Tone::Error : volts < 11.1 ? Tone::Warn : Tone::Normal;
  const double charge = volts < 0 ? std::numeric_limits<double>::quiet_NaN() : (volts - 9.6) / 3.0;
  const std::string last_error = get("last_error");
  const auto row = [&lines](std::string label, std::string value, Tone tone = Tone::Normal) {
    lines.push_back({.text = std::move(label), .tone = tone, .bold = tone != Tone::Dim, .value = std::move(value)});
  };
  lines.push_back({.text = "배터리",
                   .tone = battery,
                   .bold = true,
                   .figure = srf_viz::core::Progress{charge},
                   .value = srf_viz::core::percent(charge),
                   .note = get("battery") + " V"});
  row("바퀴 온도", "L " + get("left_temperature") + "℃ · R " + get("right_temperature") + "℃");
  row("바퀴 전류", "L " + get("left_current") + " A · R " + get("right_current") + " A");
  row("마지막 오류", last_error, last_error == "-" ? Tone::Good : Tone::Error);
  row("링크", get("port") + " · 깨진 줄 " + get("bad_lines") + " · 오류 " + get("errors") + " · 나이 " + get("status_age") + " s", Tone::Dim);
  row("가동", get("uptime_ms") + " ms", Tone::Dim);
  return lines;
}

}  // namespace opencr_srf::viz
