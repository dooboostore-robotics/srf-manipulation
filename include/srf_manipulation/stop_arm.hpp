#pragma once

#include <exception>
#include <string>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/i18n/text.hpp"

namespace srf_manipulation {

// 팔 멈추기 단추의 길 (웹 · Qt 가 같이 쓴다). RViz MoveIt 의 Stop 처럼 trajectory_execution_event "stop" 을 먼저 낸다:
// arm/stop 은 지금 자세를 한 번 쓸 뿐이라, MoveIt 이 움직이는 중이면 궤적이 다음 주기에 덮어쓴다. 받는 로봇은 이 스레드의 대상 (보는 로봇)
inline srf_engine::msgs::TriggerResponse stop_arm(srf_engine::Context& context) {
  context.topics().publish("trajectory_execution_event", srf_engine::msgs::String{"stop"}, srf_engine::QOS_DEFAULT);
  try {
    return context.services().call<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("arm/stop", {});
  } catch (const std::exception& error) {
    // stop 은 토픽이라 받은 로봇이 있는지 모른다 (끊겨 있으면 아무 데도 안 간다) → 성공이라 하지 않는다
    return {false, std::string(srf_engine::i18n::tr("srf-manipulation.failure.stop_not_confirmed")) + ": " + error.what()};
  }
}

}  // namespace srf_manipulation
