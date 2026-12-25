#include "opencr_srf/nodes/e_stop_node.hpp"

#include <chrono>
#include <exception>
#include <string_view>
#include <utility>

#include "srf_engine/action_types.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/qos.hpp"

namespace opencr_srf {

using srf_engine::msgs::String;
using srf_engine::msgs::TriggerRequest;
using srf_engine::msgs::TriggerResponse;

namespace {
std::string caller() {
  const auto origin = srf_engine::net::message_origin();
  return !origin.remote() ? "this app" : origin.name.empty() ? "an unnamed app" : origin.name;
}
}  // namespace

EStopNode::EStopNode(srf_engine::Context& context, OpenCrDevice& device, std::string name, std::map<std::string, srf_engine::ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)), device_(device) {
  create_service<TriggerRequest, TriggerResponse>(E_STOP_TRIGGER_SERVICE_NAME, [this](const TriggerRequest&) { return trigger(); }, srf_engine::ServiceIntrospection::Contents, srf_engine::CallbackGroup::Reentrant);  // at once, whatever other service is busy
  create_service<String, TriggerResponse>(E_STOP_RESET_SERVICE_NAME, [this](const String& press) { return reset(press.data); }, srf_engine::ServiceIntrospection::Contents, srf_engine::CallbackGroup::Reentrant);
  create_timer(0.5, [this] { publish_state(); });
  create_timer(0.1, [this] {  // not in trigger(): a goal that is slow to cancel must not hold up the next press
    if (device_.e_stop() && ticks_++ % 5 == 0) (void)end_everything();  // every 0.5 s: also a goal or a mission started meanwhile
  });  // on the node's own line: shutdown() waits for it. A Reentrant callback would outlive the node
  publish_state();
}

EStopNode::~EStopNode() { shutdown(); }

TriggerResponse EStopNode::trigger() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    device_.set_e_stop(true);  // first the motors, then the rest
    press_ = srf_engine::net::app_tag("", context().id(), 16).substr(1) + "-" + std::to_string(++presses_);  // the id of this run of the app: a press of an earlier run never matches
  }
  logger().warn("E-STOP pressed by %s", caller().c_str());
  ticks_ = 0;
  publish_state();
  if (!device_.is_connected()) return {false, "E-STOP is on, but the OpenCR board is not connected"};
  return {true, "E-STOP is on"};
}

TriggerResponse EStopNode::reset(const std::string& press) {
  const auto refusal = [&]() -> const char* {  // mutex_
    return press == press_ ? nullptr : press.empty() ? "say which press to reset: hardware/e_stop_press tells it" : "E-STOP was pressed again";
  };
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!device_.e_stop()) return {true, "E-STOP is already off"};
    if (const char* why = refusal()) return {false, why};
  }
  if (const auto left = end_everything(); !left.empty()) {  // it would go on after the reset
    std::string names;
    for (const auto& name : left) names += (names.empty() ? "" : ", ") + name;
    return {false, "still ending: " + names};
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (const char* why = refusal()) return {false, why};  // under the lock of the press: none can come between this and the next line
    device_.set_e_stop(false);
  }
  logger().warn("E-STOP reset by %s", caller().c_str());
  publish_state();
  return {true, "E-STOP is off"};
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
      logger().warn("E-STOP: %s: %s", service.c_str(), error.what());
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
  publish(E_STOP_PRESS_TOPIC_NAME, std::move(press), srf_engine::QOS_LATCHED);
  publish(E_STOP_TOPIC_NAME, srf_engine::msgs::Bool{device_.e_stop()}, srf_engine::QOS_LATCHED);
}

}  // namespace opencr_srf
