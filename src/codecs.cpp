// Wire codecs of move_group's move_action, the arm/reset service and query_planner_interface. Byte layout and name are those the codec had in srf-engine, so peers on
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

void register_query_planners_codecs() {
  using srf_engine::net::RpcReader;
  using srf_engine::net::RpcWriter;
  srf_engine::net::register_rpc_codec<QueryPlannerInterfacesRequest>(
      "moveit_msgs/srv/QueryPlannerInterfaces_Request", [](RpcWriter&, const QueryPlannerInterfacesRequest&) {},
      [](RpcReader&, QueryPlannerInterfacesRequest&) { return true; });
  srf_engine::net::register_rpc_codec<QueryPlannerInterfacesResponse>(
      "moveit_msgs/srv/QueryPlannerInterfaces_Response",
      [](RpcWriter& w, const QueryPlannerInterfacesResponse& value) {
        w.u32(static_cast<std::uint32_t>(value.planner_interfaces.size()));
        for (const auto& item : value.planner_interfaces) {
          w.str(item.name);
          w.str(item.pipeline_id);
          encode_strings(w, item.planner_ids);
        }
      },
      [](RpcReader& r, QueryPlannerInterfacesResponse& value) {
        const std::uint32_t count = r.u32();
        if (count > 10000) return false;
        value.planner_interfaces.resize(count);
        for (auto& item : value.planner_interfaces) {
          item.name = r.str();
          item.pipeline_id = r.str();
          item.planner_ids = decode_strings(r);
        }
        return r.ok();
      });
}

void register_arm_reset_codecs() {
  using srf_engine::net::RpcReader;
  using srf_engine::net::RpcWriter;
  srf_engine::net::register_rpc_codec<ArmResetRequest>(
      "srf_manipulation/srv/ArmReset_Request", [](RpcWriter& w, const ArmResetRequest& value) { w.str(value.target); },
      [](RpcReader& r, ArmResetRequest& value) {
        value.target = r.str();
        return true;
      });
  srf_engine::net::register_rpc_codec<ArmResetResponse>(
      "srf_manipulation/srv/ArmReset_Response",
      [](RpcWriter& w, const ArmResetResponse& value) {
        w.u8(value.success ? 1U : 0U);
        w.str(value.message);
      },
      [](RpcReader& r, ArmResetResponse& value) {
        value.success = r.u8() != 0;
        value.message = r.str();
        return true;
      });
}

}  // namespace

void register_codecs() {
  static std::once_flag once;
  std::call_once(once, [] {
    register_move_action_codec();
    register_arm_reset_codecs();
    register_query_planners_codecs();
  });
}

}  // namespace srf_manipulation
