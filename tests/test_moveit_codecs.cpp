// Wire codec of move_group's move_action (srf_manipulation::register_codecs): the bytes must not change, so an
// older peer still talks to a newer one.

#include <any>
#include <cstdint>
#include <string>
#include <vector>

#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_engine/net/rpc.hpp"
#include "srf_engine/util/hash.hpp"

#include "test_framework.hpp"


namespace {

void append(std::vector<std::uint8_t>& out, const std::vector<std::uint8_t>& bytes) {
  out.push_back(static_cast<std::uint8_t>(bytes.size()));  // keeps the payload boundaries in the digest
  out.insert(out.end(), bytes.begin(), bytes.end());
}

}  // namespace

// The digest was taken from the codec as it was in srf-engine, before it moved here.
SRF_TEST(moveit_codec_wire_format_is_unchanged) {
  srf_manipulation::register_codecs();
  srf_manipulation::register_codecs();  // idempotent
  const srf_engine::net::ActionCodec* codec = srf_engine::net::find_action_codec(srf_manipulation::MOVE_ACTION);
  CHECK(codec != nullptr);
  if (codec == nullptr) return;

  srf_manipulation::MoveGroupGoal goal;
  goal.target_pose.header = srf_engine::msgs::Header{2.0, "base_link"};
  goal.target_pose.pose.position = {0.2, 0.0, 0.3};
  goal.target_pose.pose.orientation = {0.0, 0.38, 0.0, 0.92};
  goal.joint_goal = {0.1, -0.2};
  goal.planner_id = "cartesian";
  goal.controller = "jtc";
  goal.plan_only = true;
  goal.grip = 0.01;
  goal.preset = "home";
  goal.speed = 0.5;
  srf_manipulation::MoveGroupResult result;
  result.error_code = srf_manipulation::MoveGroupResult::PLANNING_FAILED;
  result.error_msg = "no ik";
  result.trajectory.header = srf_engine::msgs::Header{2.5, "base_link"};
  result.trajectory.joint_names = {"joint1", "joint2"};
  srf_engine::msgs::control::JointTrajectoryPoint point;
  point.positions = {0.1, 0.2};
  point.velocities = {0.0, 0.0};
  point.time_from_start = 0.5;
  result.trajectory.points = {point};

  std::vector<std::uint8_t> bytes;
  append(bytes, codec->encode_goal(goal));
  append(bytes, codec->encode_feedback(srf_manipulation::MoveGroupFeedback{0.5, "executing"}));
  append(bytes, codec->encode_result(result));
  const std::string digest = srf_engine::hash::hex(srf_engine::hash::sha256(
      std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size())));
  CHECK_EQ(std::string("dfad5f9fbf1c87377a200462d38bd56f3e14465a9c4056140e010e447b1ffe8e"), digest);

  const std::vector<std::uint8_t> goal_bytes = codec->encode_goal(goal);
  const auto decoded = std::any_cast<srf_manipulation::MoveGroupGoal>(codec->decode_goal(goal_bytes.data(), goal_bytes.size()));
  CHECK_EQ(goal.preset, decoded.preset);
  CHECK_EQ(goal.speed, decoded.speed);
  CHECK_EQ(goal.joint_goal.size(), decoded.joint_goal.size());
}
