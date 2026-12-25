// OpenCr 화면 시험: 진짜 diagnostics 토픽 → 화면 글, 다른 이름 항목은 무시
#include <chrono>
#include <thread>

#include "tui/opencr_plugin.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/testing/tui_driver.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
namespace msgs = srf_engine::msgs;

SRF_TEST(opencr_screen_shows_device_values) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<opencr_srf::viz::OpenCrTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 30);

  drive.press("c");  // 탭 글자 = 바로 그 탭
  CHECK(drive.shows("Main › OpenCR (board · battery)"));
  CHECK(drive.shows("OpenCR: no data"));

  msgs::DiagnosticArray array;
  msgs::DiagnosticStatus other;  // 다른 장치 — 보이면 안 된다
  other.name = "Other";
  other.message = "SHOULD_NOT_SHOW";
  msgs::DiagnosticStatus status;
  status.name = "OpenCR";
  status.level = 1;
  status.message = "warming up";
  status.values = {{"battery", "11.42"}, {"left_temperature", "31"}, {"right_temperature", "33"}, {"left_current", "0.42"}, {"right_current", "0.40"}, {"port", "/dev/ttyACM0"}, {"bad_lines", "0"}, {"errors", "0"}, {"status_age", "0.02"}, {"uptime_ms", "123456"}};
  array.status = {other, status};
  for (int i = 0; i < 100 && !drive.shows("warming up"); ++i) {
    robot.publish(srf_engine::DIAGNOSTICS_TOPIC_NAME, array);
    std::this_thread::sleep_for(10ms);
    drive.draw();
  }
  CHECK(drive.shows("OpenCR  warming up"));
  CHECK(drive.shows("battery        ██") && drive.shows("60%  11.42 V"));
  CHECK(drive.shows("wheel temp     L 31℃ · R 33℃"));
  CHECK(drive.shows("last error     -"));
  CHECK(drive.shows("SHOULD_NOT_SHOW") == false);
}
