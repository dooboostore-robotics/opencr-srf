#include "opencr_srf/nodes/e_stop_node.hpp"

#include <chrono>
#include <exception>
#include <string_view>
#include <utility>

#include "srf_engine/action/action_types.hpp"
#include "srf_engine/net/app_filter.hpp"
#include "srf_engine/qos.hpp"

namespace opencr_srf {

using srf_engine::hardware::EStop;
using srf_engine::msgs::String;
using srf_engine::msgs::TriggerResponse;

namespace {
// A command that is repeated once a second ("topic pub" without a rate) must be seen as one that goes on, also when one comes late: two periods.
// Something that repeats less often than every 2 s is not seen
constexpr std::chrono::seconds kCommandedSec{2};

std::string joined(const std::vector<std::string>& names) {
  std::string out;
  for (const auto& name : names) out += (out.empty() ? "" : ", ") + name;
  return out;
}

std::string caller() {
  const auto origin = srf_engine::net::message_origin();
  return !origin.remote() ? "this app" : origin.name.empty() ? "an unnamed app" : origin.name;
}
}  // namespace

EStopNode::EStopNode(srf_engine::Context& context, srf_engine::hardware::Hardware& device, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)), device_(device) {
  create_service<String, TriggerResponse>(E_STOP_TRIGGER_SERVICE_NAME, [this](const String& level) { return trigger(level.data); }, srf_engine::ServiceIntrospection::Contents, srf_engine::CallbackGroup::Reentrant);  // at once, whatever other service is busy
  create_service<String, TriggerResponse>(E_STOP_RESET_SERVICE_NAME, [this](const String& press) { return reset(press.data); }, srf_engine::ServiceIntrospection::Contents, srf_engine::CallbackGroup::Reentrant);
  subscribe<String>(E_STOP_SIGNAL_TOPIC_NAME, [this, alive = alive_](const String& level) {  // not on the line of the node, which waits for goals that end
    std::lock_guard<std::mutex> lock(alive->mutex);
    if (alive->yes) (void)trigger(level.data);
  }, srf_engine::QOS_DEFAULT, srf_engine::CallbackGroup::Reentrant);
  // What comes in for the controllers, not what they write: they repeat their last target forever. Heard on no line of the node: that one waits for goals that end
  const auto arrived = [commands = commands_](const std::string& topic) {
    std::lock_guard<std::mutex> lock(commands->mutex);
    commands->last[topic] = std::chrono::steady_clock::now();
  };
  // cmd_vel_teleop too: a collision monitor may turn a stick that is held into 0 on cmd_vel
  for (const auto& topic : declare_parameter<std::vector<std::string>>("cmd_vel_topics", {"cmd_vel", "cmd_vel_teleop"}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}).value())
    subscribe<srf_engine::msgs::Twist>(topic, [arrived, topic](const srf_engine::msgs::Twist& command) {
      if (command.linear.x != 0.0 || command.angular.z != 0.0) arrived(topic);
    }, srf_engine::QOS_COMMAND, srf_engine::CallbackGroup::Reentrant);
  for (const auto& topic : declare_parameter<std::vector<std::string>>("arm_command_topics", {"arm_joint_command"}, srf_engine::msgs::rcl_interfaces::ParameterDescriptor{.read_only = true}).value())
    subscribe<srf_engine::msgs::JointState>(topic, [arrived, topic](const srf_engine::msgs::JointState& command) {
      if (!command.position.empty()) arrived(topic);
    }, srf_engine::QOS_COMMAND, srf_engine::CallbackGroup::Reentrant);
  create_timer(0.5, [this] { publish_state(); });
  create_timer(0.1, [this] {
    bool by_itself = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (device_.e_stop_level() && !named_) name_press(), by_itself = true;
    }
    if (by_itself) logger().warn("E-STOP: the device stopped itself"), ticks_ = 0, publish_state();
  });
  create_timer(0.1, [this] {  // not in trigger(): a goal that is slow to cancel must not hold up the next press
    if (device_.e_stop_level() && ticks_++ % 5 == 0) (void)end_everything();  // every 0.5 s: also a goal or a mission started meanwhile
  });  // on the node's own line: shutdown() waits for it. A Reentrant callback would outlive the node
  publish_state();
}

EStopNode::~EStopNode() {
  {
    std::lock_guard<std::mutex> lock(alive_->mutex);
    alive_->yes = false;
  }
  shutdown();
}

void EStopNode::name_press() {
  press_ = srf_engine::net::app_tag("", context().id(), 16).substr(1) + "-" + std::to_string(++presses_);  // the id of this run of the app: a press of an earlier run never matches
  named_ = true;
}

TriggerResponse EStopNode::trigger(const std::string& level) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    device_.e_stop(srf_engine::hardware::e_stop_from(level));  // first the motors, then the rest
    name_press();
  }
  const auto now = device_.e_stop_level();
  logger().warn("E-STOP %s pressed by %s", now == EStop::HoldTorque ? "(the torque stays on)" : "(no torque)", caller().c_str());
  ticks_ = 0;
  publish_state();
  if (!now) return {false, "This device has no E-STOP"};  // Hardware::e_stop is not implemented
  if (!device_.is_connected()) return {false, "E-STOP is on, but the board is not connected"};
  return {true, "E-STOP is on"};
}

TriggerResponse EStopNode::reset(const std::string& press) {
  const auto refusal = [&]() -> std::string {  // mutex_
    return press == press_ ? "" : press.empty() ? "say which press to reset: hardware/e_stop_press tells it" : "E-STOP was pressed again";
  };
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!device_.e_stop_level()) return {true, "E-STOP is already off"};
    if (!named_) name_press();  // the device stopped itself a moment ago
    if (const auto why = refusal(); !why.empty()) return {false, why};
  }
  if (!device_.is_connected()) return {false, "E-STOP is on, but the board is not connected"};  // the torque could not come back
  // Both would go on after the reset
  if (const auto left = end_everything(); !left.empty()) return {false, "still ending: " + joined(left)};
  if (const auto topics = still_commanded(); !topics.empty()) return {false, "still commanded: " + joined(topics)};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (const auto why = refusal(); !why.empty()) return {false, why};  // under the lock of the press: none can come between this and the next line
    device_.e_stop_reset();
    if (device_.e_stop_level()) return {false, "E-STOP is on: the hardware did not take the reset"};
    named_ = false;
  }
  logger().warn("E-STOP reset by %s", caller().c_str());
  publish_state();
  return {true, "E-STOP is off"};
}

std::vector<std::string> EStopNode::still_commanded() {
  std::vector<std::string> topics;
  const auto now = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lock(commands_->mutex);
  for (const auto& [topic, at] : commands_->last)
    if (now - at < kCommandedSec) topics.push_back(topic);
  return topics;
}

std::vector<std::string> EStopNode::cancel_goals() {
  std::vector<std::string> left;
  using srf_engine::CancelGoalRequest;
  using srf_engine::CancelGoalResponse;
  const auto here = srf_engine::net::app_id(context().id());  // only this robot
  constexpr std::string_view kCancel = "/cancel_goal";
  for (const std::string& service : context().services().names()) {
    if (!service.ends_with(kCancel)) continue;
    try {
      if (context().services().call<CancelGoalRequest, CancelGoalResponse>(service, CancelGoalRequest{}, here).canceled) left.push_back(service.substr(0, service.size() - kCancel.size()));
    } catch (const std::exception& error) {  // the server is just going away
      logger().warn("stop: %s: %s", service.c_str(), error.what());
    }
  }
  return left;
}

std::vector<std::string> EStopNode::end_everything() {
  auto left = cancel_goals();
  publish("trajectory_execution_event", srf_engine::msgs::String{"stop"}, srf_engine::QOS_DEFAULT, srf_engine::net::app_id(context().id()));  // MoveIt's stop: missions and pilots that send goals listen to it
  return left;
}

void EStopNode::publish_state() {
  String press;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    press.data = press_;
  }
  const auto level = device_.e_stop_level();
  // The level first: who sees the name of a new press sees its level too, and does not reset a 0 taking it for the 1 before
  publish(E_STOP_LEVEL_TOPIC_NAME, String{level ? to_number(*level) : ""}, srf_engine::QOS_LATCHED);
  publish(E_STOP_PRESS_TOPIC_NAME, std::move(press), srf_engine::QOS_LATCHED);
  publish(E_STOP_TOPIC_NAME, srf_engine::msgs::Bool{level.has_value()}, srf_engine::QOS_LATCHED);
}

}  // namespace opencr_srf
