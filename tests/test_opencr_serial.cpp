// OpenCrSerial over a pseudo-terminal: parses S/I lines, sends C lines, and disconnect() keeps the link closed until connect().
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#ifdef __APPLE__
#include <util.h>
#else
#include <pty.h>
#endif

#include <chrono>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "opencr_srf/opencr_serial.hpp"

#include "test_framework.hpp"

using namespace std::chrono_literals;

namespace {
bool write_all_fd(int fd, const std::string& data) {
  std::size_t offset = 0;
  while (offset < data.size()) {
    const ssize_t sent = ::write(fd, data.data() + offset, data.size() - offset);
    if (sent <= 0) {
      return false;
    }
    offset += static_cast<std::size_t>(sent);
  }
  return true;
}

std::string read_available(int fd, int timeout_ms) {
  std::string result;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    pollfd descriptor{fd, POLLIN, 0};
    const int ready = ::poll(&descriptor, 1, 20);
    if (ready > 0) {
      char buffer[256];
      const ssize_t count = ::read(fd, buffer, sizeof(buffer));
      if (count > 0) {
        result.append(buffer, static_cast<std::size_t>(count));
      }
    }
  }
  return result;
}
}  // namespace

SRF_TEST(opencr_serial_pty_roundtrip) {
  int master = -1;
  int slave = -1;
  char name[256] = {};
  if (::openpty(&master, &slave, name, nullptr, nullptr) != 0) {
    return;  // skip if the platform cannot create a PTY
  }
  const int flags = ::fcntl(master, F_GETFL, 0);
  (void)::fcntl(master, F_SETFL, flags | O_NONBLOCK);
  ::close(slave);

  opencr_srf::OpenCrSerial opencr(0.033, 0.287, name, 115200, 0.05, 0.5, -1.0, -1.0, 7.8);
  opencr.start();

  const auto connected_deadline = std::chrono::steady_clock::now() + 2s;
  while (!opencr.is_connected() && std::chrono::steady_clock::now() < connected_deadline) {
    std::this_thread::sleep_for(10ms);
  }
  CHECK(opencr.is_connected());

  CHECK(write_all_fd(master, "S,1.0,0.5,2.0,0.25,1000,0.1,0.2,30,31,12.0\n"));
  CHECK(write_all_fd(master, "I,0.1,0.2,0.3,0.0,0.0,9.81,1.0,0.0,0.0,0.0\n"));
  const auto status_deadline = std::chrono::steady_clock::now() + 2s;
  while (std::chrono::steady_clock::now() < status_deadline) {
    if (opencr.left_position() != 0.0 || opencr.status().has_value()) {
      break;
    }
    std::this_thread::sleep_for(10ms);
  }
  CHECK_NEAR(-1.0, opencr.left_position(), 1e-6);
  CHECK_NEAR(-2.0, opencr.right_position(), 1e-6);
  const auto status = opencr.status();
  CHECK(status.has_value());
  if (status) {
    CHECK_NEAR(12.0, status->battery_voltage, 1e-6);
  }
  const auto imu = opencr.consume_imu();
  CHECK(imu.has_value());
  if (imu) {
    CHECK_NEAR(0.1, imu->angular_velocity.x, 1e-9);
    CHECK_NEAR(1.0, imu->orientation.w, 1e-9);
  }

  opencr.write(srf_engine::msgs::Twist{{0.1, 0.0, 0.0}, {0.0, 0.0, 0.5}});
  std::string commands;
  for (int i = 0; i < 20 && commands.find("C,") == std::string::npos; ++i) {
    opencr.tick();
    commands += read_available(master, 20);
  }
  CHECK(commands.find("C,") != std::string::npos);

  // disconnect() closes only the link; the reader loop must not reopen it on its own.
  opencr.disconnect();
  CHECK(!opencr.is_connected());
  std::this_thread::sleep_for(300ms);
  CHECK(!opencr.is_connected());
  opencr.connect();
  const auto reconnect_deadline = std::chrono::steady_clock::now() + 2s;
  while (!opencr.is_connected() && std::chrono::steady_clock::now() < reconnect_deadline) {
    std::this_thread::sleep_for(10ms);
  }
  CHECK(opencr.is_connected());

  opencr.stop();
  ::close(master);
}

// Torque is only known after it was sent on this connection: unknown before, after a reconnect and after a motor reboot
SRF_TEST(opencr_serial_torque_state) {
  int master = -1, slave = -1;
  char name[256] = {};
  if (::openpty(&master, &slave, name, nullptr, nullptr) != 0) return;
  (void)::fcntl(master, F_SETFL, ::fcntl(master, F_GETFL, 0) | O_NONBLOCK);
  ::close(slave);
  opencr_srf::OpenCrSerial opencr(0.033, 0.287, name);
  const auto wait = [](const auto& done) {
    for (int i = 0; i < 300 && !done(); ++i) std::this_thread::sleep_for(10ms);
    return done();
  };

  opencr.set_wheel_torque(false);  // not connected: the line is lost
  CHECK(!opencr.wheel_torque().has_value());
  opencr.start();
  CHECK(wait([&] { return opencr.is_connected(); }));
  CHECK(!opencr.wheel_torque().has_value());
  CHECK(!opencr.arm_torque().has_value());

  opencr.set_wheel_torque(false);
  CHECK(opencr.wheel_torque() == std::optional<bool>(false));
  opencr.set_arm_torque(false);  // no M line yet: the firmware ignores AT without an arm
  CHECK(!opencr.arm_torque().has_value());
  CHECK(write_all_fd(master, "M,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,30,30,30,30,30\n"));
  CHECK(wait([&] { return opencr.arm_status().present; }));
  opencr.set_arm_torque(false);
  CHECK(opencr.arm_torque() == std::optional<bool>(false));
  for (int i = 0; i < 5; ++i) {  // velocity commands keep coming while the torque is off: no T,1 among them
    opencr.write({});
    opencr.tick();
    std::this_thread::sleep_for(25ms);
  }
  const std::string lines = read_available(master, 100);
  CHECK(lines.find("T,0\n") != std::string::npos);
  CHECK(lines.find("AT,0\n") != std::string::npos);
  CHECK(lines.find("C,") != std::string::npos);
  CHECK(lines.find("T,1") == std::string::npos);
  CHECK(opencr.wheel_torque() == std::optional<bool>(false));

  opencr.set_arm_torque_joints({-1, 1, -1, -1, -1});
  CHECK(opencr.arm_torque() == std::optional<bool>(true));
  opencr.set_arm_torque_joints({-1, 0, -1, -1, -1});
  CHECK(opencr.arm_torque() == std::optional<bool>(false));
  opencr.reboot_arm({false, false, true, false, false});  // comes back switched on
  CHECK(opencr.arm_torque() == std::optional<bool>(true));

  opencr.disconnect();
  opencr.connect();
  CHECK(wait([&] { return opencr.is_connected(); }));
  CHECK(!opencr.wheel_torque().has_value());
  CHECK(!opencr.arm_torque().has_value());
  opencr.stop();
  ::close(master);
}
