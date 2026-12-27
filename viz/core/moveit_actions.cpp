#include "core/moveit_actions.hpp"

#include <chrono>

#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/move_failure.hpp"
#include "srf_viz/core/i18n.hpp"

namespace srf_manipulation::viz {

namespace {
constexpr double kPollSec = 1.0;
constexpr auto kLimit = std::chrono::seconds(300);  // 실행까지 포함 — 이보다 길면 답을 기다리지 않는다
}  // namespace

MoveitActions::MoveitActions(srf_engine::Context& context) : client_(context, MOVE_ACTION) {
  register_codecs();  // 목표 · 취소가 peer 너머 앱으로 간다
}

MoveitActions::~MoveitActions() = default;

std::string MoveitActions::move(const MoveGroupGoal& goal, const srf_engine::net::AppFilter& to) {
  const auto handle = client_.send_goal(goal, {}, to);
  const auto deadline = std::chrono::steady_clock::now() + kLimit;
  auto result = handle->result(kPollSec);
  while (result.status == srf_engine::GoalStatus::Accepted && std::chrono::steady_clock::now() < deadline) result = handle->result(kPollSec);
  if (result.status == srf_engine::GoalStatus::Accepted) return std::string(srf_viz::tr("srf-manipulation.moveit.no_answer_in_time"));
  return move_failure(result);
}

bool MoveitActions::cancel(const srf_engine::net::AppFilter& to) { return client_.cancel_all_goals(to); }

}  // namespace srf_manipulation::viz
