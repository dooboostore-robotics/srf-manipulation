#pragma once

#include <any>
#include <string>

#include "srf_engine/action/action_result.hpp"
#include "srf_engine/util/i18n/text.hpp"
#include "srf_manipulation/msgs.hpp"

namespace srf_manipulation {

// 끝난 move_action goal 이 왜 안 됐는지 (웹 · Qt 가 같이 쓴다). 잘 끝났으면 빈 글
inline std::string move_failure(const srf_engine::ActionResult& action) {
  if (const auto* move = std::any_cast<MoveGroupResult>(&action.result)) {
    if (move->error_code == MoveGroupResult::NONE) return {};
    return (move->error_msg.empty() ? std::string(srf_engine::i18n::tr("srf-manipulation.failure.no_reason")) : srf_engine::i18n::received(move->error_msg)) + " (error_code " + std::to_string(move->error_code) + ")";
  }
  switch (action.status) {
    case srf_engine::GoalStatus::Rejected: return srf_engine::i18n::tr("srf-manipulation.failure.refused");
    case srf_engine::GoalStatus::Canceled: return srf_engine::i18n::tr("srf-manipulation.failure.canceled_before");
    case srf_engine::GoalStatus::Unknown: return srf_engine::i18n::tr("srf-manipulation.failure.unknown");
    default: return srf_engine::i18n::tr("srf-manipulation.failure.no_result");
  }
}

}  // namespace srf_manipulation
