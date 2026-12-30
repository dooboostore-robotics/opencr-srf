#include "core/opencr_report.hpp"

#include <exception>
#include <limits>
#include <string>
#include <utility>

#include "opencr_srf/battery_percent.hpp"
#include "srf_viz/core/i18n.hpp"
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
  const Tone battery = volts < 0 ? Tone::Dim : volts < 10.35 ? Tone::Error : volts < 11.1 ? Tone::Warn : Tone::Normal;
  const double charge = volts < 0 ? std::numeric_limits<double>::quiet_NaN() : battery_percent(volts) / 100.0;
  const std::string last_error = get("last_error");
  const auto row = [&lines](std::string label, std::string value, Tone tone = Tone::Normal) {
    lines.push_back({.text = std::move(label), .tone = tone, .bold = tone != Tone::Dim, .value = std::move(value)});
  };
  lines.push_back({.text = srf_viz::tr("opencr-srf.common.battery"),
                   .tone = battery,
                   .bold = true,
                   .figure = srf_viz::core::Progress{charge},
                   .value = srf_viz::core::percent(charge),
                   .note = get("battery") + " V"});
  row(srf_viz::tr("opencr-srf.common.wheel_temp"), "L " + get("left_temperature") + "℃ · R " + get("right_temperature") + "℃");
  row(srf_viz::tr("opencr-srf.common.wheel_current"), "L " + get("left_current") + " A · R " + get("right_current") + " A");
  row(srf_viz::tr("opencr-srf.common.last_error"), last_error, last_error == "-" ? Tone::Good : Tone::Error);
  row(srf_viz::tr("opencr-srf.common.link"), srf_viz::i18n::text("opencr-srf.common.bad_lines_errors_age_s", get("port").c_str(), get("bad_lines").c_str(), get("errors").c_str(), get("status_age").c_str()), Tone::Dim);
  row(srf_viz::tr("opencr-srf.common.uptime"), get("uptime_ms") + " ms", Tone::Dim);
  return lines;
}

}  // namespace opencr_srf::viz
