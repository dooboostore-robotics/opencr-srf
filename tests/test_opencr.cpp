// OpenCR line protocol: gyro-bias tracking, stale arm command filter, line parse/format
#include <cmath>
#include <string>

#include "opencr_srf/battery_percent.hpp"
#include "opencr_srf/opencr_protocol.hpp"
#include "test_framework.hpp"

SRF_TEST(stale_arm_command_dropped_after_torque_change) {
  opencr_srf::StaleArmCommand s;
  CHECK_NEAR(-2.07, s.filter({0.0, -2.07, 1.5, 0.6, 0.01})[1], 1e-12);  // first: passes
  s.mark(1);                                                           // joint2 torque changed
  const auto held = s.filter({0.0, -2.07, 1.5, 0.6, 0.01});            // controller rewrites the stale command
  CHECK(std::isnan(held[1]));                                          // joint2 not sent (holds current pose)
  CHECK_NEAR(1.5, held[2], 1e-12);                                     // other joints pass
  CHECK_NEAR(-1.9, s.filter({0.0, -1.9, 1.5, 0.6, 0.01})[1], 1e-12);  // new command passes
  CHECK_NEAR(-2.07, s.filter({0.0, -2.07, 1.5, 0.6, 0.01})[1], 1e-12);  // from then on the old value is a new command too
}

SRF_TEST(gyro_bias_tracks_only_when_still) {
  opencr_srf::GyroBias b;
  for (int i = 0; i < 200; ++i) b.update({0.0, 0.0, 0.26}, false);  // turning: not tracked
  CHECK_NEAR(0.0, b.bias[2], 1e-12);
  for (int i = 0; i < 9; ++i) b.update({0.0, 0.0, 0.26}, true);  // within 0.5 s: not yet
  CHECK_NEAR(0.0, b.bias[2], 1e-12);
  for (int i = 0; i < 200; ++i) b.update({0.0, 0.0, 0.26}, true);  // stopped for 10 s
  CHECK_NEAR(0.26, b.bias[2], 1e-3);
  b.update({0.0, 0.0, 1.0}, false);  // moving again: left as is
  CHECK_NEAR(0.26, b.bias[2], 1e-3);
}

SRF_TEST(opencr_protocol_parse_and_format) {
  const auto parsed = opencr_srf::split_line("S,1.5,-2.0,3.0,4.0,100,0.1,0.2,30,31,12.3");
  CHECK(parsed.has_value());
  if (parsed) {
    CHECK_EQ(std::string("S"), parsed->first);
    CHECK_EQ(10u, parsed->second.size());
  }
  CHECK(!opencr_srf::split_line("S,1.0,oops").has_value());

  const auto status = opencr_srf::parse_status({1.0, 2.0, 3.0, 4.0, 5.0});
  CHECK(status.has_value());
  if (status) {
    CHECK_NEAR(1.0, status->left_position, 1e-12);
    CHECK_NEAR(4.0, status->right_velocity, 1e-12);
    CHECK(std::isnan(status->battery_voltage));
    CHECK(std::isnan(opencr_srf::battery_percent(status->battery_voltage)));
  }
  CHECK_NEAR(50.0, opencr_srf::battery_percent(11.1), 1e-9);
  CHECK(opencr_srf::battery_percent(9.0) == 0.0 && opencr_srf::battery_percent(13.0) == 100.0);
  const auto imu = opencr_srf::parse_imu({0.1, 0.2, 0.3, 0.0, 0.0, 9.81, 1.0, 0.0, 0.0, 0.0});
  CHECK(imu.has_value());
  if (imu) {
    CHECK_NEAR(0.1, imu->angular_velocity.x, 1e-12);
    CHECK_NEAR(9.81, imu->linear_acceleration.z, 1e-12);
    CHECK_NEAR(1.0, imu->orientation.w, 1e-12);
  }
  const auto errors = opencr_srf::parse_errors({0.0, 4.0});
  CHECK(errors.has_value());
  if (errors) {
    CHECK_EQ(4, errors->second);
    CHECK_EQ(std::string("overheating"), opencr_srf::error_text(errors->second));
  }
  CHECK_EQ(std::string("C,1.5000,-2.0000"), opencr_srf::format_command(1.5, -2.0));
}
