#pragma once
// Two stops of the whole robot. A person presses one, and the robot takes no command until a person resets it. Each has the same four names:
//   E-STOP  (hardware/e_stop…):  the robot is about to do harm. All torque goes: the arm falls, the gripper lets go, the wheels roll freely. The reset gives the torque back, at the pose of that moment
//   E-PAUSE (hardware/e_pause…): the robot stands still and holds what it holds. The torque stays on
// Both may be on; the E-STOP goes first.
//   hardware/e_stop_trigger (std_srvs/Trigger) presses it, hardware/e_stop_reset resets it; nothing else does
//   Every press has a name of its own (hardware/e_stop_press, String, latched), and a reset says which press it is for: one that was sent before
//   a later press, by a slow link or another screen, is refused, whenever it arrives
//   hardware/e_stop (Bool, latched, every 0.5 s) only tells: a recording or another robot publishing it changes nothing
//   A reset is refused while something still commands a motion ("still commanded: arm_joint_command"): it would move the robot as soon as the lock is off
// The motors are locked in OpenCrDevice (set_e_stop, set_e_pause). This node also ends what was going on (action goals, missions), so nothing goes on after the reset.
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "opencr_srf/opencr_device.hpp"
#include "srf_engine/node.hpp"

namespace opencr_srf {

inline constexpr const char* E_STOP_TOPIC_NAME = "hardware/e_stop";
inline constexpr const char* E_STOP_TRIGGER_SERVICE_NAME = "hardware/e_stop_trigger";
inline constexpr const char* E_STOP_PRESS_TOPIC_NAME = "hardware/e_stop_press";
inline constexpr const char* E_STOP_RESET_SERVICE_NAME = "hardware/e_stop_reset";  // String (what E_STOP_PRESS_TOPIC_NAME told) -> TriggerResponse
inline constexpr const char* E_PAUSE_TOPIC_NAME = "hardware/e_pause";
inline constexpr const char* E_PAUSE_TRIGGER_SERVICE_NAME = "hardware/e_pause_trigger";
inline constexpr const char* E_PAUSE_PRESS_TOPIC_NAME = "hardware/e_pause_press";
inline constexpr const char* E_PAUSE_RESET_SERVICE_NAME = "hardware/e_pause_reset";

class EStopNode final : public srf_engine::Node {
 public:
  EStopNode(srf_engine::Context& context, OpenCrDevice& device, std::string name = "e_stop", std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~EStopNode() override;

 private:
  struct Stop {
    std::string title;
    const char *topic, *press_topic, *trigger, *reset;
    bool (OpenCrDevice::*on)() const;
    void (OpenCrDevice::*set)(bool);
    std::uint64_t presses = 0;  // mutex_
    std::string press{};        // mutex_: the last press, "" before the first
  };
  srf_engine::msgs::TriggerResponse trigger(Stop& stop);
  srf_engine::msgs::TriggerResponse reset(Stop& stop, const std::string& press);
  std::vector<std::string> cancel_goals();  // every goal of this app. Returns the actions that still have one
  std::vector<std::string> end_everything();
  std::vector<std::string> still_commanded();  // the topics that brought a command that moves something in the last kCommandedSec
  void publish_state();

  OpenCrDevice& device_;
  std::mutex mutex_;
  std::array<Stop, 2> stops_{{
      {"E-STOP", E_STOP_TOPIC_NAME, E_STOP_PRESS_TOPIC_NAME, E_STOP_TRIGGER_SERVICE_NAME, E_STOP_RESET_SERVICE_NAME, &OpenCrDevice::e_stop, &OpenCrDevice::set_e_stop},
      {"E-PAUSE", E_PAUSE_TOPIC_NAME, E_PAUSE_PRESS_TOPIC_NAME, E_PAUSE_TRIGGER_SERVICE_NAME, E_PAUSE_RESET_SERVICE_NAME, &OpenCrDevice::e_pause, &OpenCrDevice::set_e_pause},
  }};
  std::atomic<int> ticks_{0};
  struct Commands {
    std::mutex mutex;
    std::map<std::string, std::chrono::steady_clock::time_point> last;  // by topic. A wheel command of 0 does not count
  };
  std::shared_ptr<Commands> commands_ = std::make_shared<Commands>();  // shared: a Reentrant callback may outlive the node
};

}  // namespace opencr_srf
