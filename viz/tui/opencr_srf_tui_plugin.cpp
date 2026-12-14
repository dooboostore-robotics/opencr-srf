#include "opencr_srf_tui_plugin.hpp"

#include <ftxui/component/component.hpp>
#include <ftxui/dom/elements.hpp>

#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <optional>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"

namespace opencr_srf::viz {

namespace {

using Clock = std::chrono::steady_clock;

// Written by the subscription callback (engine thread), read by the screen.
struct State {
  std::mutex mutex;
  std::optional<srf_engine::msgs::DiagnosticStatus> status;
  Clock::time_point at{};
};

ftxui::Color level_color(int level) {
  return level <= 0 ? ftxui::Color(ftxui::Color::Green) : level == 1 ? ftxui::Color(ftxui::Color::Yellow) : ftxui::Color(ftxui::Color::Red);
}

class OpenCrTab final : public ftxui::ComponentBase {
 public:
  OpenCrTab(srf_viz::tui::TuiHost& host, std::string status_name) : name_(std::move(status_name)) {
    host.node().subscribe<srf_engine::msgs::DiagnosticArray>(
        "diagnostics",
        [state = state_, name = name_](const srf_engine::msgs::DiagnosticArray& array) {
          for (const auto& status : array.status) {
            if (status.name != name) continue;
            std::lock_guard<std::mutex> lock(state->mutex);
            state->status = status;
            state->at = Clock::now();
          }
        },
        srf_engine::QOS_DEFAULT);
  }

  ftxui::Element OnRender() override {
    using namespace ftxui;
    std::optional<srf_engine::msgs::DiagnosticStatus> status;
    {
      std::lock_guard<std::mutex> lock(state_->mutex);
      if (Clock::now() - state_->at <= std::chrono::seconds(3)) status = state_->status;
    }
    if (!status) return text(" " + name_ + ": no data (nothing on diagnostics for 3 s)") | dim;
    std::map<std::string, std::string> values;
    for (const auto& entry : status->values) values[entry.key] = entry.value;
    const auto get = [&](const std::string& key) {
      const auto found = values.find(key);
      return found == values.end() ? std::string("-") : found->second;
    };
    const auto row = [](const std::string& label, Element value) { return hbox({text(" " + label) | size(WIDTH, EQUAL, 15), std::move(value)}); };
    double volts = -1;
    try { volts = std::stod(get("battery")); } catch (const std::exception&) {}
    // 3S Li-ion, roughly 9.6 V (0 %) … 12.6 V (100 %).
    const Color battery = volts < 0 ? Color(Color::GrayDark) : volts < 10.35 ? Color(Color::Red) : volts < 11.1 ? Color(Color::Yellow) : Color(Color::Green);
    const std::string last_error = get("last_error");
    return vbox({
        hbox({text(" " + status->name + " ") | bold, text(status->message.empty() ? "-" : status->message) | color(level_color(status->level))}),
        separator(),
        row("battery", text(get("battery") + " V") | bold | color(battery)),
        row("wheel temp", text("L " + get("left_temperature") + "℃ · R " + get("right_temperature") + "℃") | bold),
        row("wheel current", text("L " + get("left_current") + " A · R " + get("right_current") + " A") | bold),
        row("last error", text(last_error) | bold | color(last_error == "-" ? Color(Color::Green) : Color(Color::Red))),
        row("link", text(get("port") + " · bad lines " + get("bad_lines") + " · errors " + get("errors") + " · age " + get("status_age") + " s") | dim),
        row("uptime", text(get("uptime_ms") + " ms") | dim),
    });
  }

 private:
  std::string name_;
  std::shared_ptr<State> state_ = std::make_shared<State>();
};

class OpenCrTuiPlugin final : public srf_viz::tui::TuiPlugin {
 public:
  explicit OpenCrTuiPlugin(std::string status_name) : TuiPlugin({"opencr", "OpenCR"}), status_name_(std::move(status_name)) {}
  void initialize(srf_viz::tui::TuiHost& host) override { host.add_tab("OpenCR", std::make_shared<OpenCrTab>(host, status_name_)); }

 private:
  std::string status_name_;
};

}  // namespace

void register_tui_plugin(srf_viz::tui::TuiPluginRegistry& registry, std::string status_name) {
  registry.add("opencr", [status_name] { return std::make_unique<OpenCrTuiPlugin>(status_name); });
}

}  // namespace opencr_srf::viz
