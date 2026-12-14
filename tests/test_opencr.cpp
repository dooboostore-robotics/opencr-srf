// OpenCR: gyro bias (tracked only while stopped)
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
