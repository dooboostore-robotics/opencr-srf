#pragma once
// The E-STOP of a robot. A person presses it, and the robot takes no command until a person resets it. How the motors stop is up to the device (Hardware::e_stop). The number says how far it goes:
//   0 (EStop::ReleaseTorque), or nothing: all torque goes, the arm falls, the gripper lets go, the wheels roll freely
//   1 (EStop::HoldTorque): the robot stands still and keeps its torque (the button "E-PAUSE" of the viewers)
//   While it is on, only 0 after 1 changes anything: 1 does not give the torque back.
//   hardware/e_stop_trigger (String: "", "0" or "1") presses it and answers. hardware/e_stop_signal (the same as a topic) presses it too, for a button or a node that only sends: nobody hears whether it arrived
//   hardware/e_stop_reset resets it; nothing else does
//   Every press has a name of its own (hardware/e_stop_press, String, latched), and a reset says which press it is for: one that was sent before
//   a later press, by a slow link or another screen, is refused, whenever it arrives
//   hardware/e_stop (Bool) and hardware/e_stop_level (String: "" = off, "0", "1"), latched, every 0.5 s, only tell: a recording or another robot publishing them changes nothing
//   A reset is refused while something still commands a motion ("still commanded: arm_joint_command"): it would move the robot as soon as the lock is off
//   A device that stops itself (a guard) is a press too, with a name of its own: a reset of the press before it does not lift it
// This node also ends what was going on (action goals, missions), so nothing goes on after the reset.
#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf_engine/hardware/hardware.hpp"
#include "srf_engine/node.hpp"

namespace opencr_srf {

inline constexpr const char* E_STOP_TOPIC_NAME = "hardware/e_stop";
inline constexpr const char* E_STOP_LEVEL_TOPIC_NAME = "hardware/e_stop_level";
inline constexpr const char* E_STOP_SIGNAL_TOPIC_NAME = "hardware/e_stop_signal";
inline constexpr const char* E_STOP_TRIGGER_SERVICE_NAME = "hardware/e_stop_trigger";  // String (the level) -> TriggerResponse
inline constexpr const char* E_STOP_PRESS_TOPIC_NAME = "hardware/e_stop_press";
inline constexpr const char* E_STOP_RESET_SERVICE_NAME = "hardware/e_stop_reset";  // String (what E_STOP_PRESS_TOPIC_NAME told) -> TriggerResponse

class EStopNode final : public srf_engine::Node {
 public:
  EStopNode(srf_engine::Context& context, srf_engine::hardware::Hardware& device, std::string name = "e_stop", std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~EStopNode() override;

 private:
  srf_engine::msgs::TriggerResponse trigger(const std::string& level);
  srf_engine::msgs::TriggerResponse reset(const std::string& press);
  std::vector<std::string> cancel_goals();  // every goal of this app. Returns the actions that still have one
  std::vector<std::string> end_everything();
  std::vector<std::string> still_commanded();  // the topics that brought a command that moves something in the last kCommandedSec
  void publish_state();
  void name_press();  // mutex_ held

  srf_engine::hardware::Hardware& device_;
  std::mutex mutex_;
  std::uint64_t presses_ = 0;  // mutex_
  std::string press_;          // mutex_: the last press, "" before the first
  bool named_ = false;         // mutex_: the E-STOP that is on has its name
  std::atomic<int> ticks_{0};
  struct Commands {
    std::mutex mutex;
    std::map<std::string, std::chrono::steady_clock::time_point> last;  // by topic. A wheel command of 0 does not count
  };
  std::shared_ptr<Commands> commands_ = std::make_shared<Commands>();  // shared: a Reentrant callback may outlive the node
  struct Alive {
    std::mutex mutex;
    bool yes = true;
  };
  std::shared_ptr<Alive> alive_ = std::make_shared<Alive>();  // the same for a signal: it calls the node, so its end waits for it
};

}  // namespace opencr_srf
