#include "opencr_srf_qt_plugin.hpp"

#include <QDockWidget>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <mutex>
#include <optional>

#include "opencr_srf/buzzer.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/background.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/translator.hpp"

namespace opencr_srf::viz {

namespace {

using Clock = std::chrono::steady_clock;
using Values = std::map<std::string, std::string>;
constexpr auto kNoData = std::chrono::seconds(3);

QString text(const Values& values, const std::string& key) {
  const auto found = values.find(key);
  return found == values.end() ? QString("-") : QString::fromStdString(found->second);
}

double number(const Values& values, const std::string& key) {
  bool ok = false;
  const double value = text(values, key).toDouble(&ok);
  return ok ? value : std::nan("");
}

QString fixed(double value, int digits) { return std::isfinite(value) ? QString::number(value, 'f', digits) : QString("-"); }

QString colored(const char* color, const QString& body) { return QString("<span style='color:%1'>%2</span>").arg(color, body); }

const char* level_color(int level) { return level <= 0 ? "#54d18c" : level == 1 ? "#ffb36b" : "#ff6b6b"; }

// 3S Li-ion, roughly 9.6 V (0 %) … 12.6 V (100 %). Sags under load, so a hint only.
int battery_percent(double volts) {
  return std::isfinite(volts) ? static_cast<int>(std::clamp(std::lround((volts - 9.6) / 3.0 * 100.0), 0L, 100L)) : -1;
}

}  // namespace

// Written by the subscription callback (engine thread), read by the Qt timer.
struct OpenCrQtPlugin::State {
  std::mutex mutex;
  std::optional<srf_engine::msgs::DiagnosticStatus> status;
  Clock::time_point at{};
};

OpenCrQtPlugin::OpenCrQtPlugin(std::string status_name)
    : VizPlugin({"opencr", "OpenCR", "1.0", {"diagnostics"}}),
      status_name_(std::move(status_name)),
      state_(std::make_shared<State>()) {}

void OpenCrQtPlugin::initialize(srf_viz::qt::VizHost& host) {
  host_ = &host;
  host.model().node().subscribe<srf_engine::msgs::DiagnosticArray>(
      "diagnostics",
      [state = state_, name = status_name_, model = &host.model()](const srf_engine::msgs::DiagnosticArray& array) {
        if (!model->from_focus()) return;  // 로봇 여럿: 창 아래 "보는 로봇" 의 보드 · 장치만
        for (const auto& status : array.status) {
          if (status.name != name) continue;
          std::lock_guard<std::mutex> lock(state->mutex);
          state->status = status;
          state->at = Clock::now();
        }
      },
      srf_engine::QOS_DEFAULT);

  dock_ = new QDockWidget("OpenCR", &host.window());
  dock_->setObjectName("opencrDock");
  dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea | Qt::BottomDockWidgetArea);
  dock_->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable | QDockWidget::DockWidgetClosable);
  auto* panel = new QWidget(dock_);
  auto* layout = new QVBoxLayout(panel);
  layout->setContentsMargins(8, 8, 8, 8);
  layout->setSpacing(4);
  auto* grid = new QGridLayout();
  grid->setHorizontalSpacing(8);
  grid->setVerticalSpacing(3);
  const auto add_row = [&](const char* label, QLabel*& target) {
    const int row = grid->rowCount();
    grid->addWidget(new QLabel(label, panel), row, 0);
    target = new QLabel("-", panel);
    target->setTextInteractionFlags(Qt::TextSelectableByMouse);
    target->setWordWrap(true);
    grid->addWidget(target, row, 1);
  };
  add_row(srf_viz::i18n::tr_later("opencr-srf.opencr.status"), status_);
  add_row(srf_viz::i18n::tr_later("opencr-srf.common.battery"), battery_);
  add_row(srf_viz::i18n::tr_later("opencr-srf.common.wheel_temp"), temperature_);
  add_row(srf_viz::i18n::tr_later("opencr-srf.common.wheel_current"), current_);
  add_row(srf_viz::i18n::tr_later("opencr-srf.common.last_error"), error_);
  add_row(srf_viz::i18n::tr_later("opencr-srf.common.link"), link_);
  add_row(srf_viz::i18n::tr_later("opencr-srf.common.uptime"), uptime_);
  grid->setColumnStretch(1, 1);
  layout->addLayout(grid);

  auto* buzzer = new QHBoxLayout();
  buzzer->addWidget(srf_viz::qt::say(new QLabel(panel), "opencr-srf.opencr.beep"));
  frequency_ = new QSpinBox(panel);
  frequency_->setRange(100, 8000);
  frequency_->setSingleStep(100);
  frequency_->setValue(2000);
  frequency_->setSuffix(" Hz");
  duration_ = new QSpinBox(panel);
  duration_->setRange(10, 2000);
  duration_->setSingleStep(10);
  duration_->setValue(150);
  duration_->setSuffix(" ms");
  auto* beep_button = srf_viz::qt::say(new QPushButton(panel), "opencr-srf.opencr.beep_2");
  buzzer->addWidget(frequency_);
  buzzer->addWidget(duration_);
  buzzer->addWidget(beep_button);
  layout->addLayout(buzzer);
  layout->addStretch(1);
  QObject::connect(beep_button, &QPushButton::clicked, dock_, [this] { beep(); });

  dock_->setWidget(panel);
  host.add_dock(dock_, Qt::RightDockWidgetArea);

  timer_ = new QTimer(dock_);
  QObject::connect(timer_, &QTimer::timeout, dock_, [this] { refresh(); });
  timer_->start(500);
  refresh();
}

void OpenCrQtPlugin::shutdown() {
  if (timer_ != nullptr) timer_->stop();
}

void OpenCrQtPlugin::beep() {
  opencr_srf::register_buzzer_codecs();  // the call goes to the robot over the peer network
  srf_viz::qt::run_in_background(dock_, [&node = host_->model().node(), request = opencr_srf::BuzzerRequest{frequency_->value(), duration_->value()}] {
    return node.call_service<opencr_srf::BuzzerRequest, opencr_srf::BuzzerResponse>("buzzer", request);
  }, [](const auto&, const std::string&) {});  // The robot has no buzzer service — nothing to do.
}

void OpenCrQtPlugin::refresh() {
  std::optional<srf_engine::msgs::DiagnosticStatus> status;
  bool stale = true;
  {
    std::lock_guard<std::mutex> lock(state_->mutex);
    status = state_->status;
    stale = !status || Clock::now() - state_->at > kNoData;
  }
  if (stale) {
    status_->setText(colored("#8e9bb0", QObject::tr("opencr-srf.opencr.no_data").arg(QString::fromStdString(status_name_).toHtmlEscaped())));
    for (QLabel* label : {battery_, temperature_, current_, error_, link_, uptime_}) label->setText("-");
    return;
  }
  Values values;
  for (const auto& entry : status->values) values[entry.key] = entry.value;
  status_->setText(colored(level_color(status->level), QString::fromStdString(status->message.empty() ? "-" : status->message).toHtmlEscaped()));

  const double volts = number(values, "battery");
  const int percent = battery_percent(volts);
  battery_->setText(colored(percent < 0 ? "#ffb36b" : percent < 25 ? "#ff6b6b" : percent < 50 ? "#ffb36b" : "#54d18c",
                            QString("<b>%1 V</b>%2").arg(fixed(volts, 2), percent < 0 ? QString() : QString(" (≈%1%)").arg(percent))));
  temperature_->setText(QString("<b>L %1℃ · R %2℃</b>").arg(fixed(number(values, "left_temperature"), 0), fixed(number(values, "right_temperature"), 0)));
  current_->setText(QString("<b>L %1 A · R %2 A</b>").arg(fixed(number(values, "left_current"), 2), fixed(number(values, "right_current"), 2)));
  const QString last_error = text(values, "last_error");
  error_->setText(last_error == "-" ? colored("#54d18c", "-") : colored("#ff6b6b", "<b>" + last_error.toHtmlEscaped() + "</b>"));
  link_->setText(QObject::tr("opencr-srf.opencr.bad_lines_errors_age_s")
                     .arg(text(values, "port"), text(values, "bad_lines"), text(values, "errors"), fixed(number(values, "status_age"), 2)));
  const double seconds = number(values, "uptime_ms") / 1000.0;
  uptime_->setText(std::isfinite(seconds) && seconds >= 0
                       ? QObject::tr("opencr-srf.opencr.h_m").arg(static_cast<int>(seconds) / 3600).arg((static_cast<int>(seconds) % 3600) / 60, 2, 10, QChar('0'))
                       : QString("-"));
}

void register_qt_plugin(srf_viz::qt::VizPluginRegistry& registry, std::string status_name) {
  registry.add("opencr", [status_name] { return std::make_unique<OpenCrQtPlugin>(status_name); });
}

}  // namespace opencr_srf::viz
