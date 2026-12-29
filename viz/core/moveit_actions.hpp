#pragma once
// MoveIt move_action 출구 (Adapter): 목표를 정한 앱에게 보내고 끝날 때까지 기다린다. 막히는 호출이라 작업 스레드 (Bus::run) 에서만 부른다.
#include "srf_engine/action/action_client.hpp"
#include "srf_manipulation/msgs.hpp"

namespace srf_manipulation::viz {

class MoveitActions {
 public:
  explicit MoveitActions(srf_engine::Context& context);
  ~MoveitActions();
  MoveitActions(const MoveitActions&) = delete;
  MoveitActions& operator=(const MoveitActions&) = delete;

  // 끝날 때까지 기다린다 → 안 된 까닭 ("" = 잘 됐다. 계획만도 같다). 말이 없으면 시간 초과 글
  [[nodiscard]] std::string move(const MoveGroupGoal& goal, const srf_engine::net::AppFilter& to);
  // 보낸 목표를 세운다. 세운 것이 있으면 true
  bool cancel(const srf_engine::net::AppFilter& to);

 private:
  using Client = srf_engine::ActionClient<MoveGroupGoal, MoveGroupFeedback, MoveGroupResult>;
  Client client_;
};

}  // namespace srf_manipulation::viz
