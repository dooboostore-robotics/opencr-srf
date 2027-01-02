// Tries to break the E-STOP: slow services, a stalled link, late resets, a pulled cable. Prints what it measured; a CHECK fails where the robot is not safe
#include <pty.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "opencr_srf/nodes/e_stop_node.hpp"
#include "opencr_srf/hardware/opencr_base_hardware.hpp"
#include "opencr_srf/hardware/opencr_hardware.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/node.hpp"
#include "e_stop_reset.hpp"
#include "test_framework.hpp"
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using srf_engine::msgs::String; using srf_engine::msgs::TriggerResponse; using srf_engine::msgs::Twist;
namespace {
using Joints = std::array<double, 5>;
double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }
class Board final : public opencr_srf::OpenCrBaseHardware {
 public:
  std::atomic<double> speed{0.0}; std::atomic<double> j1{NAN}; opencr_srf::ArmStatus arm; std::atomic<int> at{-1};
  void start() override {} void stop() override {} void connect() override {} void disconnect() override {}
  bool is_connected() const override { return true; }
  void send_arm_torque(bool on) override { at = on; } void send_wheel_torque(bool) override {}
  std::optional<bool> arm_torque() const override { return true; } std::optional<bool> wheel_torque() const override { return true; }
  void buzzer(int, int) override {} void tick() override {}
  std::optional<srf_engine::msgs::Imu> consume_imu() override { return std::nullopt; }
  opencr_srf::ArmStatus arm_status() const override { return arm; }
  double left_position() const override { return 0; } double right_position() const override { return 0; }
  double left_velocity() const override { return 0; } double right_velocity() const override { return 0; }
  std::optional<opencr_srf::BoardStatus> status() const override { return std::nullopt; }
  double status_age() const override { return 0; } std::uint64_t error_count() const override { return 0; } std::uint64_t bad_lines() const override { return 0; }
  std::string last_error() const override { return {}; } const std::string& port() const override { return port_; }
 protected:
  void send_wheels(const Twist& c) override { speed = std::abs(c.linear.x) + std::abs(c.angular.z); }
  void send_arm(const Joints& p) override { if (std::isfinite(p[0])) j1 = p[0]; }
  void send_arm_reboot(const std::array<bool, 5>&) override {}
 private: std::string port_ = "board";
};
Twist fwd(double v) { Twist t; t.linear.x = v; return t; }
TriggerResponse call(srf_engine::Context& c, const char* s) { return c.services().call<String, TriggerResponse>(s, String{}); }
srf_engine::Context::Options opt(const std::string& n, int port) {
  srf_engine::Context::Options o; o.name = n, o.network.name = n, o.network.host = "127.0.0.1", o.network.port = static_cast<std::uint16_t>(port), o.network.announce = false, o.network.security = false; return o;
}
template <class F> bool until(F f, double s = 5) { const auto t = Clock::now(); while (since(t) < s) { if (f()) return true; std::this_thread::sleep_for(5ms); } return false; }
// what the screen shows is the newest press of the robot
std::string knows_press(srf_engine::Context& viewer, srf_engine::Context& robot) { std::string p; CHECK(until([&] { p = heard_press(viewer); return !p.empty() && p == heard_press(robot); })); return p; }
std::string drain(int fd, int ms) { std::string s; char b[4096]; const auto t = Clock::now(); while (since(t) * 1000 < ms) { const auto n = ::read(fd, b, sizeof b); if (n > 0) s.append(b, static_cast<std::size_t>(n)); else std::this_thread::sleep_for(2ms); } return s; }
}  // namespace

SRF_TEST(break_press_waits_behind_a_slow_service) {
  srf_engine::Context robot(opt("robot", 0)); Board board; opencr_srf::EStopNode node(robot, board);
  std::atomic<bool> in{false};
  auto slow = robot.services().create_service<String, String>("map/save", [&](const String& s) { in = true; std::this_thread::sleep_for(8s); return s; });
  auto a = opt("viewer", 0); a.network.add_server("127.0.0.1", robot.peer_network()->port()); srf_engine::Context viewer(a);
  auto b = opt("other", 0); b.network.add_server("127.0.0.1", robot.peer_network()->port()); srf_engine::Context other(b);
  CHECK(until([&] { return viewer.services().owners("hardware/e_stop_trigger").size() == 1 && other.services().owners("map/save").size() == 1; }));
  board.write(fwd(0.2));
  std::thread busy([&] { try { (void)other.services().call<String, String>("map/save", String{}); } catch (const std::exception& e) { std::printf("  other: %s\n", e.what()); } });
  CHECK(until([&] { return in.load(); }));
  const auto t = Clock::now(); std::string said = "ok";
  std::thread press([&] { try { (void)call(viewer, "hardware/e_stop_trigger"); } catch (const std::exception& e) { said = e.what(); } std::printf("  viewer heard after %.2f s: %s\n", since(t), said.c_str()); });
  const bool soon = until([&] { return board.e_stop_level().has_value(); }, 0.5);
  const bool ever = until([&] { return board.e_stop_level().has_value(); }, 12);
  std::printf("  stopped after %.2f s (ever %d)\n", since(t), ever);
  press.join(), busy.join();
  CHECK(soon);
}
SRF_TEST(break_trembling_stick_moves_after_reset) {
  Board b; b.write(fwd(0.20)); b.e_stop(); b.write(fwd(0.20)); b.e_stop_reset(); b.write(fwd(0.20)); CHECK(b.speed.load() == 0.0);
  b.write(fwd(0.202)); std::printf("  wheels %.3f after a change of 0.002 m/s\n", b.speed.load()); CHECK(b.speed.load() == 0.0);
}
SRF_TEST(break_streamed_arm_target_jumps_after_reset) {
  Board b; b.arm.present = true; b.arm.position = {0, 0, 0, 0, 0}; b.write_arm({0, 0, 0, 0, 0}); b.e_stop();
  for (int i = 0; i <= 100; ++i) b.write_arm({i * 0.015, 0, 0, 0, 0});
  b.e_stop_reset(); b.write_arm({1.515, 0, 0, 0, 0}); std::printf("  joint1 told %.3f rad, held at 0\n", b.j1.load()); CHECK(b.j1.load() < 0.1);
}
SRF_TEST(break_slow_cancel_goes_on_after_reset) {
  srf_engine::Context c; Board b; opencr_srf::EStopNode node(c, b); std::atomic<bool> done{false};
  srf_engine::ActionServer<String, String, String> server(c, "slow", [&](srf_engine::ServerGoalHandle<String, String>& h) {
    while (!h.is_cancel_requested()) std::this_thread::sleep_for(5ms);
    const auto t = Clock::now(); for (int i = 0; since(t) < 1.5; ++i) b.write(fwd(0.1 + 0.05 * (i % 2))), std::this_thread::sleep_for(10ms);
    b.write(Twist{}); done = true; return String{}; });
  srf_engine::ActionClient<String, String, String> client(c, "slow"); auto g = client.send_goal(String{});
  std::this_thread::sleep_for(50ms); CHECK(call(c, "hardware/e_stop_trigger").success); std::this_thread::sleep_for(200ms);
  const auto r = reset(c); double worst = 0; while (!done) worst = std::max(worst, b.speed.load()), std::this_thread::sleep_for(1ms);
  std::printf("  reset answered %d '%s', wheels up to %.2f m/s after it\n", r.success, r.message.c_str(), worst); CHECK(worst == 0.0); c.shutdown();
}
SRF_TEST(break_hammer) {
  srf_engine::Context c; Board b; opencr_srf::EStopNode node(c, b); std::atomic<bool> stop{false}; std::atomic<int> calls{0};
  srf_engine::ActionServer<String, String, String> server(c, "a", [&](srf_engine::ServerGoalHandle<String, String>& h) { while (!h.is_cancel_requested()) b.write(fwd(0.2)), std::this_thread::sleep_for(1ms); return String{}; });
  srf_engine::ActionClient<String, String, String> client(c, "a"); std::vector<std::thread> t;
  for (int k = 0; k < 4; ++k) t.emplace_back([&, k] { for (int i = 0; !stop; ++i) (void)((i + k) % 2 ? call(c, "hardware/e_stop_trigger") : reset(c)), ++calls; });
  t.emplace_back([&] { while (!stop) (void)client.send_goal(String{}), std::this_thread::sleep_for(1ms); });
  t.emplace_back([&] { for (int i = 0; !stop; ++i) b.write(fwd(0.1 + 0.05 * (i % 2))), b.write_arm({i * 0.01, 0, 0, 0, 0}); });
  std::this_thread::sleep_for(8s); stop = true; for (auto& x : t) x.join();
  int moved = 0, refused = 0, stuck = 0; std::string why;
  for (int i = 0; i < 300; ++i) {
    (void)call(c, "hardware/e_stop_trigger"); b.write(fwd(0.1 + 0.01 * (i % 2))); if (b.speed.load() != 0.0 || !b.e_stop_level()) ++moved;
    if (!until([&] { const auto r = reset(c); if (!r.success) ++refused, why = r.message; return r.success && !b.e_stop_level(); })) ++stuck;  // refused while goals of the threads above still end
  }
  std::printf("  %d calls, moved while pressed %d, resets refused %d (%s), never reset %d\n", calls.load(), moved, refused, why.c_str(), stuck); CHECK(calls > 100); CHECK_EQ(0, moved); CHECK_EQ(0, stuck); c.shutdown();
}
SRF_TEST(break_says_on_without_a_board) {
  srf_engine::Context c; opencr_srf::OpenCrHardware s(0.033, 0.287, "/tmp/srf-no-such-port"); opencr_srf::EStopNode node(c, s);
  const auto r = call(c, "hardware/e_stop_trigger"); std::printf("  board connected %d, answer %d '%s'\n", s.is_connected(), r.success, r.message.c_str()); CHECK(!r.success || r.message != "E-STOP is on"); c.shutdown();
}
SRF_TEST(break_cable_and_torque) {
  int m = -1, sl = -1; char name[128]; termios a;
  const std::string link = "/tmp/srf-opencr-" + std::to_string(getpid());
  const auto plug = [&] { CHECK(openpty(&m, &sl, name, nullptr, nullptr) == 0); tcgetattr(sl, &a); cfmakeraw(&a); tcsetattr(sl, TCSANOW, &a); fcntl(m, F_SETFL, O_NONBLOCK); CHECK(::symlink(name, link.c_str()) == 0); };
  plug();
  opencr_srf::OpenCrHardware s(0.033, 0.287, link); s.start(); CHECK(until([&] { return s.is_connected(); }));
  const auto say = [&](const std::string& t) { CHECK(::write(m, t.data(), t.size()) == static_cast<ssize_t>(t.size())); };
  const auto drive = [&](double x, int n) { for (int i = 0; i < n; ++i) s.write(fwd(0.1)), s.write_arm({x, x, x, x, 0}), s.tick(), std::this_thread::sleep_for(20ms); };
  say("M,0.1,0,0,0.2,0,0,0.3,0,0,0.4,0,0,0.012,0,0\n"); CHECK(until([&] { return s.arm_status().present; })); drive(1.0, 20); (void)drain(m, 20);
  ::unlink(link.c_str()); ::close(sl); ::close(m); drive(1.0, 10); CHECK(until([&] { return !s.is_connected(); }));
  s.e_stop(); drive(1.2, 10); plug();
  CHECK(until([&] { return s.is_connected(); })); say("M,0.7,0,0,0.7,0,0,0.7,0,0,0.7,0,0,0.012,0,0\n"); drive(1.3, 40);
  std::string l = drain(m, 30); std::printf("  replugged: A lines %d, C moving %d\n", l.find("A,") != std::string::npos, l.find("C,3") != std::string::npos);
  CHECK(l.find("A,") == std::string::npos); CHECK(l.find("C,3") == std::string::npos);
  CHECK(l.find("AT,0") != std::string::npos); CHECK(l.starts_with("T,0\n") || l.find("\nT,0\n") != std::string::npos);  // pressed without the cable: the torque goes as soon as the board is back
  CHECK(s.arm_torque() == std::optional<bool>(false) && s.wheel_torque() == std::optional<bool>(false));
  s.e_stop_reset(); l = drain(m, 60); std::printf("  reset: %s", l.c_str());
  CHECK(l.find("AT,1") != std::string::npos && l.find("T,1") != std::string::npos);
  for (int i = 0; i < 20000; ++i) s.buzzer(440, 10);  // the board reads nothing: the buffer is full
  const auto t = Clock::now(); s.e_stop(); std::printf("  full buffer: press took %.3f s, errors %llu\n", since(t), static_cast<unsigned long long>(s.error_count())); CHECK(since(t) < 1.0);
  s.stop(); ::unlink(link.c_str()); ::close(m); ::close(sl);
}

// --- second review: several services busy at once, and the order of press and reset now that each has its own line
SRF_TEST(break2_press_while_many_services_are_busy) {
  for (const bool security : {false}) { (void)security;
    srf_engine::Context robot(opt("robot", 0)); Board board; opencr_srf::EStopNode node(robot, board);
    std::atomic<int> in{0}; std::atomic<bool> go{false}; std::vector<srf_engine::ServiceServer> slow;
    for (int k = 0; k < 4; ++k) slow.push_back(robot.services().create_service<String, String>("slow" + std::to_string(k), [&](const String& s) { ++in; while (!go) std::this_thread::sleep_for(5ms); return s; }));
    std::vector<std::unique_ptr<srf_engine::Context>> others;
    for (int k = 0; k < 3; ++k) { auto o = opt("other" + std::to_string(k), 0); o.network.rpc_timeout_sec = 30; o.network.add_server("127.0.0.1", robot.peer_network()->port()); others.push_back(std::make_unique<srf_engine::Context>(o)); }
    auto a = opt("viewer", 0); a.network.add_server("127.0.0.1", robot.peer_network()->port()); srf_engine::Context viewer(a);
    CHECK(until([&] { bool all = viewer.services().owners("hardware/e_stop_trigger").size() == 1; for (auto& o : others) all = all && o->services().owners("slow3").size() == 1; return all; }));
    std::vector<std::thread> t;
    for (auto& o : others) for (int k = 0; k < 4; ++k) for (int i = 0; i < 30; ++i) t.emplace_back([&, k, c = o.get()] { try { (void)c->services().call<String, String>("slow" + std::to_string(k), String{}); } catch (const std::exception&) {} });
    CHECK(until([&] { return in > 0; })); std::this_thread::sleep_for(300ms);
    double worst = 0; int bad = 0;
    for (int i = 0; i < 100; ++i) {
      board.write({}); board.write(fwd(0.2)); const auto s = Clock::now();
      try { if (!call(viewer, "hardware/e_stop_trigger").success) ++bad; } catch (const std::exception& e) { ++bad; std::printf("  %s\n", e.what()); }
      worst = std::max(worst, since(s)); if (!board.e_stop_level() || board.speed.load() != 0) ++bad;
      if (!until([&] { return reset(viewer).success; })) ++bad;
    }
    std::printf("  360 calls of 4 services waiting (%d in): 100 presses, worst %.3f s, bad %d\n", in.load(), worst, bad); go = true; for (auto& x : t) x.join();
    CHECK_EQ(0, bad); CHECK(worst < 0.2);
  }
}
// two clicks on reset, then a press while the first reset still waits for a goal: the press came last, so the robot must stay stopped
SRF_TEST(break2_queued_reset_undoes_a_later_press) {
  srf_engine::Context robot(opt("robot", 0)); Board board; opencr_srf::EStopNode node(robot, board);
  srf_engine::ActionServer<String, String, String> server(robot, "slow", [&](srf_engine::ServerGoalHandle<String, String>& h) { while (!h.is_cancel_requested()) std::this_thread::sleep_for(5ms); std::this_thread::sleep_for(800ms); return String{}; });
  srf_engine::ActionClient<String, String, String> client(robot, "slow");
  auto a = opt("viewer", 0); a.network.add_server("127.0.0.1", robot.peer_network()->port()); srf_engine::Context viewer(a);
  CHECK(until([&] { return viewer.services().owners("hardware/e_stop_trigger").size() == 1 && viewer.services().owners("hardware/e_stop_reset").size() == 1; }));
  auto g = client.send_goal(String{}); std::this_thread::sleep_for(100ms);
  CHECK(call(viewer, "hardware/e_stop_trigger").success); std::this_thread::sleep_for(100ms);
  const auto t0 = Clock::now(); const std::string first = knows_press(viewer, robot);
  const auto click = [&](const char* s, const char* n) { return std::thread([&, s, n] { const auto r = s == nullptr ? reset(viewer, first) : call(viewer, s); std::printf("  %.3f s %s: %d '%s'\n", since(t0), n, r.success, r.message.c_str()); }); };
  auto r1 = click(nullptr, "reset 1"); std::this_thread::sleep_for(150ms); auto r2 = click(nullptr, "reset 2"); std::this_thread::sleep_for(150ms);
  auto p = click("hardware/e_stop_trigger", "press (last)"); p.join(); r1.join(); r2.join();
  std::printf("  after all: E-STOP %s\n", board.e_stop_level() ? "on" : "OFF"); CHECK(board.e_stop_level().has_value()); robot.shutdown();
}
// a reset and a press sent right after it, as when Wi-Fi comes back and both arrive together
SRF_TEST(break2_reset_then_press_arrive_together) {
  srf_engine::Context robot(opt("robot", 0)); Board board; opencr_srf::EStopNode node(robot, board);
  auto a = opt("viewer", 0); a.network.add_server("127.0.0.1", robot.peer_network()->port()); srf_engine::Context viewer(a);
  CHECK(until([&] { return viewer.services().owners("hardware/e_stop_trigger").size() == 1; }));
  for (const int gap : {0, 200, 1000, 5000}) {
    int off = 0; std::atomic<int> went{0}; const int n = 300;
    for (int i = 0; i < n; ++i) {
      (void)call(viewer, "hardware/e_stop_trigger"); std::atomic<bool> sent{false}; const std::string first = knows_press(viewer, robot);
      std::thread r([&] { sent = true; went += reset(viewer, first).success; });
      while (!sent) std::this_thread::yield();
      const auto w = Clock::now(); while (since(w) * 1e6 < gap) std::this_thread::yield();
      (void)call(viewer, "hardware/e_stop_trigger"); r.join(); if (!board.e_stop_level()) ++off;
    }
    std::printf("  press %4d us after the reset: ends OFF %d of %d (the reset came first %d times)\n", gap, off, n, went.load()); CHECK_EQ(0, off);
  }
}

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
namespace {
// a link that can stall: keeps the bytes to the robot and lets them go all at once, in order (TCP over Wi-Fi that comes back)
class Link {
 public:
  std::atomic<bool> hold{false};
  explicit Link(int to) : to_(to) {
    l_ = ::socket(AF_INET, SOCK_STREAM, 0); int one = 1; setsockopt(l_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one); auto a = at(0); CHECK(::bind(l_, reinterpret_cast<sockaddr*>(&a), sizeof a) == 0); ::listen(l_, 4); t_ = std::thread([this] { run(); });
  }
  std::uint16_t port() const { sockaddr_in a{}; socklen_t n = sizeof a; ::getsockname(l_, reinterpret_cast<sockaddr*>(&a), &n); return ntohs(a.sin_port); }
  ~Link() { stop_ = true; t_.join(); ::close(l_); }
 private:
  static sockaddr_in at(int p) { sockaddr_in a{}; a.sin_family = AF_INET, a.sin_port = htons(static_cast<std::uint16_t>(p)), a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); return a; }
  static void all(int fd, const char* b, ssize_t n) { while (n > 0) { const auto w = ::write(fd, b, static_cast<std::size_t>(n)); if (w <= 0) return; b += w, n -= w; } }
  void run() {
    while (!stop_) {
      pollfd p{l_, POLLIN, 0}; if (::poll(&p, 1, 50) <= 0) continue;
      const int c = ::accept(l_, nullptr, nullptr), s = ::socket(AF_INET, SOCK_STREAM, 0); auto a = at(to_); if (::connect(s, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0) { ::close(c), ::close(s); continue; }
      char b[65536];
      while (!stop_) {
        pollfd q[2] = {{s, POLLIN, 0}, {c, static_cast<short>(hold ? 0 : POLLIN), 0}}; ::poll(q, 2, 1); ssize_t n = 1;
        if (q[0].revents) { n = ::read(s, b, sizeof b); all(c, b, n); }
        if (n > 0 && q[1].revents) { n = ::read(c, b, sizeof b); all(s, b, n); }
        if (n <= 0) break;
      }
      ::close(c), ::close(s);
    }
  }
  int l_ = -1, to_; std::atomic<bool> stop_{false}; std::thread t_;
};
}  // namespace
SRF_TEST(break3_reset_then_press_through_a_link_that_stalled) {
  srf_engine::Context robot(opt("robot", 0)); Board board; opencr_srf::EStopNode node(robot, board); Link link(robot.peer_network()->port());
  auto a = opt("viewer", 0); a.network.add_server("127.0.0.1", link.port()); srf_engine::Context viewer(a);
  CHECK(until([&] { return viewer.services().owners("hardware/e_stop_trigger").size() == 1; }));
  for (const int resets : {1, 2}) {
    int off = 0, lost = 0; const int n = 100;
    for (int i = 0; i < n; ++i) {
      if (!board.e_stop_level()) (void)call(viewer, "hardware/e_stop_trigger");
      const std::string first = knows_press(viewer, robot); link.hold = true; std::this_thread::sleep_for(5ms); std::vector<std::thread> t;
      const auto send = [&](const char* s) { t.emplace_back([&, s] { try { (void)(s == nullptr ? reset(viewer, first) : call(viewer, s)); } catch (const std::exception&) { ++lost; } }); std::this_thread::sleep_for(20ms); };
      for (int k = 0; k < resets; ++k) send(nullptr);
      send("hardware/e_stop_trigger"); link.hold = false; for (auto& x : t) x.join();
      if (!board.e_stop_level()) ++off;
    }
    std::printf("  stalled link, %d reset(s) then a press: ends OFF %d of %d, lost %d\n", resets, off, n, lost); CHECK_EQ(0, off); CHECK_EQ(0, lost);
  }
}

SRF_TEST(break3_topic_gap_while_a_goal_refuses_to_end) {
  srf_engine::Context c; Board b; opencr_srf::EStopNode node(c, b); srf_engine::Node n(c, "ear"); std::atomic<double> last{0}, worst{0}; std::atomic<int> heard{0}; const auto t0 = Clock::now();
  std::atomic<bool> end{false}; srf_engine::ActionServer<String, String, String> server(c, "stubborn", [&](srf_engine::ServerGoalHandle<String, String>&) { while (!end) std::this_thread::sleep_for(5ms); return String{}; });
  srf_engine::ActionClient<String, String, String> client(c, "stubborn"); auto g = client.send_goal(String{});
  n.subscribe<srf_engine::msgs::Bool>("hardware/e_stop", [&](const srf_engine::msgs::Bool&) { const double t = since(t0); if (heard++ > 0) worst = std::max(worst.load(), t - last); last = t; }, srf_engine::QOS_LATCHED);
  std::this_thread::sleep_for(100ms); (void)call(c, "hardware/e_stop_trigger"); std::this_thread::sleep_for(4s); const auto r = reset(c);
  std::printf("  goal that never ends: %d messages in 4 s, largest gap %.2f s, reset %d '%s'\n", heard.load(), worst.load(), r.success, r.message.c_str()); end = true; CHECK(worst < 0.8); CHECK(b.e_stop_level().has_value()); c.shutdown();
}
