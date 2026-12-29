#pragma once

#include <any>
#include <string>

#include "srf_engine/action/action_result.hpp"
#include "srf_manipulation/msgs.hpp"

namespace srf_manipulation {

// 끝난 move_action goal 이 왜 안 됐는지 (웹 · Qt 가 같이 쓴다). 잘 끝났으면 빈 글
inline std::string move_failure(const srf_engine::ActionResult& action) {
  if (const auto* move = std::any_cast<MoveGroupResult>(&action.result)) {
    if (move->error_code == MoveGroupResult::NONE) return {};
    return (move->error_msg.empty() ? std::string("까닭 없음") : move->error_msg) + " (error_code " + std::to_string(move->error_code) + ")";
  }
  switch (action.status) {
    case srf_engine::GoalStatus::Rejected: return "move_group 이 goal 을 거부했다 (다른 goal 을 하는 중)";
    case srf_engine::GoalStatus::Canceled: return "시작 전에 취소됐다";
    case srf_engine::GoalStatus::Unknown: return "결과를 모른다: 로봇과 끊겼거나, 로봇 앱과 viz 를 지은 때가 다르다";
    default: return "move_group 이 결과 없이 끝났다 (로봇 앱의 로그를 본다)";
  }
}

}  // namespace srf_manipulation
