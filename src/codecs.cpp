// Wire codec of move_group's move_action. Byte layout and name are those the codec had in srf-engine, so peers on
// either side of the move still talk.

#include "srf_manipulation/codecs.hpp"

#include <any>
#include <cstdint>
#include <mutex>
#include <vector>

#include "srf_manipulation/msgs.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/net/rpc_codec.hpp"

#include "codec_util.hpp"  // srf-engine's codec field helpers (pose, joint trajectory, …), shared so the bytes stay the same

namespace srf_manipulation {

namespace {

using namespace srf_engine::msgs::codec;

void register_move_action_codec() {
  using srf_engine::net::ActionCodec;
  using srf_engine::net::RpcReader;
  using srf_engine::net::RpcWriter;

  ActionCodec move_group;
  move_group.name = "move_action";
  move_group.encode_goal = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* goal = std::any_cast<MoveGroupGoal>(&value);
    if (goal == nullptr) {
      return {};
    }
    RpcWriter w;
    encode_pose_stamped(w, goal->target_pose);
    encode_doubles(w, goal->joint_goal);
    w.str(goal->planner_id);
    w.str(goal->controller);
    w.u8(goal->cartesian ? 1U : 0U);
    w.u8(goal->plan_only ? 1U : 0U);
    w.f64(goal->grip);
    w.str(goal->preset);
    w.f64(goal->speed);
    return std::move(w.data);
  };
  move_group.decode_goal = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    MoveGroupGoal goal;
    goal.target_pose = decode_pose_stamped(r);
    goal.joint_goal = decode_doubles(r);
    goal.planner_id = r.str();
    goal.controller = r.str();
    goal.cartesian = r.u8() != 0;
    goal.plan_only = r.u8() != 0;
    goal.grip = r.f64();
    goal.preset = r.str();
    if (r.remaining() >= 8) {
      goal.speed = r.f64();  // 구버전 goal에는 없다 (기본 1.0)
    }
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(goal));
  };
  move_group.encode_feedback = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* feedback = std::any_cast<MoveGroupFeedback>(&value);
    if (feedback == nullptr) {
      return {};
    }
    RpcWriter w;
    w.f64(feedback->progress);
    w.str(feedback->state);
    return std::move(w.data);
  };
  move_group.decode_feedback = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    MoveGroupFeedback feedback;
    feedback.progress = r.f64();
    feedback.state = r.str();
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(feedback));
  };
  move_group.encode_result = [](const std::any& value) -> std::vector<std::uint8_t> {
    const auto* result = std::any_cast<MoveGroupResult>(&value);
    if (result == nullptr) {
      return {};
    }
    RpcWriter w;
    w.u32(static_cast<std::uint32_t>(result->error_code));
    w.str(result->error_msg);
    encode_joint_trajectory(w, result->trajectory);
    return std::move(w.data);
  };
  move_group.decode_result = [](const std::uint8_t* data, std::size_t size) -> std::any {
    RpcReader r(data, size);
    MoveGroupResult result;
    result.error_code = static_cast<int>(r.u32());
    result.error_msg = r.str();
    result.trajectory = decode_joint_trajectory(r);
    if (!r.ok()) {
      return {};
    }
    return std::any(std::move(result));
  };
  srf_engine::net::register_action_codec(std::move(move_group));
}

}  // namespace

void register_codecs() {
  static std::once_flag once;
  std::call_once(once, [] { register_move_action_codec(); });
}

}  // namespace srf_manipulation
