#pragma once
// What a screen does to reset: it names the press that the robot told it
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/origin.hpp"
#include "srf_engine/qos.hpp"

inline std::string heard_press(srf_engine::Context& context, const char* topic = "hardware/e_stop_press") {
  struct Heard { std::mutex mutex; bool any = false; std::string press; };
  auto heard = std::make_shared<Heard>();  // a callback may still run after cancel()
  const bool robot = context.services().owners("hardware/e_stop_trigger").count(context.id()) != 0;
  auto ear = context.topics().subscribe<srf_engine::msgs::String>(topic, [heard, robot](const srf_engine::msgs::String& press) {
    if (robot && srf_engine::net::message_origin().remote()) return;  // another robot, through a viewer that relays
    std::lock_guard<std::mutex> lock(heard->mutex);
    heard->any = true, heard->press = press.data;
  }, srf_engine::QOS_LATCHED);
  for (int i = 0; i < 2000; ++i) {
    {
      std::lock_guard<std::mutex> lock(heard->mutex);
      if (heard->any) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ear.cancel();
  std::lock_guard<std::mutex> lock(heard->mutex);
  return heard->press;
}

inline srf_engine::msgs::TriggerResponse reset(srf_engine::Context& context, const std::string& press) {
  return context.services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>("hardware/e_stop_reset", {press});
}
inline srf_engine::msgs::TriggerResponse reset(srf_engine::Context& context) { return reset(context, heard_press(context)); }
