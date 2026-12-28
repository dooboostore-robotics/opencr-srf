#pragma once
// E-STOP: a person presses it when the robot is about to do harm. The whole robot stops and takes no command until a person resets it.
//   hardware/e_stop_trigger (std_srvs/Trigger) presses it, hardware/e_stop_reset resets it; nothing else does
//   Every press has a name of its own (hardware/e_stop_press, String, latched), and a reset says which press it is for: one that was sent before
//   a later press, by a slow link or another screen, is refused, whenever it arrives
//   hardware/e_stop (Bool, latched, every 0.5 s) only tells: a recording or another robot publishing it changes nothing
//   A reset is refused while something still commands a motion ("still commanded: arm_joint_command"): it would move the robot as soon as the lock is off
// The motors are locked in OpenCrDevice::set_e_stop. This node also ends what was going on (action goals, missions), so nothing goes on after the reset.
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

class EStopNode final : public srf_engine::Node {
 public:
  EStopNode(srf_engine::Context& context, OpenCrDevice& device, std::string name = "e_stop", std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~EStopNode() override;

 private:
  srf_engine::msgs::TriggerResponse trigger();
  srf_engine::msgs::TriggerResponse reset(const std::string& press);
  std::vector<std::string> cancel_goals();  // every goal of this app. Returns the actions that still have one
  std::vector<std::string> end_everything();
  std::vector<std::string> still_commanded();  // the topics that brought a command that moves something in the last kCommandedSec
  void publish_state();

  OpenCrDevice& device_;
  std::mutex mutex_;
  std::uint64_t presses_ = 0;  // mutex_
  std::string press_;          // mutex_: the last press, "" before the first
  std::atomic<int> ticks_{0};
  struct Commands {
    std::mutex mutex;
    std::map<std::string, std::chrono::steady_clock::time_point> last;  // by topic. A wheel command of 0 does not count
  };
  std::shared_ptr<Commands> commands_ = std::make_shared<Commands>();  // shared: a Reentrant callback may outlive the node
};

}  // namespace opencr_srf
