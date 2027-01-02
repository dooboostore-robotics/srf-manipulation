#include "srf_manipulation_web_plugins.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/action/action_client.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/message_origin.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/qos.hpp"
#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/move_failure.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_manipulation/stop_arm.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/web/context_link.hpp"
#include "srf_viz/web/web_rpc.hpp"

namespace srf_manipulation::viz {

namespace {

using srf_viz::web::WebRpc;

using MoveClient = srf_engine::ActionClient<MoveGroupGoal, MoveGroupFeedback, MoveGroupResult>;
using MoveHandle = srf_engine::ClientGoalHandle<MoveGroupGoal, MoveGroupFeedback, MoveGroupResult>;

// 지금 부르기의 대상 App ("이름#id 16자리"). 0 = 모른다: App 을 고르지 않았거나 이름만 적었다
std::uint64_t called_app() {
  const auto& target = srf_engine::net::detail::publish_target();
  return target.entries().size() == 1 && target.entries().front().id_digits == 16 ? target.entries().front().id : 0;
}

struct MoveState {
  explicit MoveState(srf_engine::Context& context) : client(std::make_shared<MoveClient>(context, MOVE_ACTION)) {}
  std::shared_ptr<MoveClient> client;
  std::shared_ptr<MoveHandle> handle;
  std::uint64_t app = 0;  // handle 을 시킨 App (called_app)
  bool active = false;
  std::chrono::steady_clock::time_point active_since;
  std::mutex mutex;
};

// moveit/*: move_action · scrub · 플래너 목록 · 팔 둘레 보기. MoveIt · Manipulator 패널이 같이 쓴다 (둘 다 더하면 뒤엣것이 갈아 끼운다)
void add_move_rpc(WebRpc& rpc, srf_engine::Context& context) {
  auto state = std::make_shared<MoveState>(context);
  rpc.add_action("moveit/send_goal",
          [state, &context](const srf_engine::Json& params,
                            const WebRpc::Feedback& feedback) -> WebRpc::Goal {
            std::lock_guard<std::mutex> lock(state->mutex);
            // result 이벤트가 늦게 와도 다음 요청에서 상태를 정리한다.
            if (state->active &&
                (!state->handle || state->handle->status() != srf_engine::GoalStatus::Accepted ||
                 std::chrono::steady_clock::now() - state->active_since >
                     std::chrono::seconds(60))) {
              state->active = false;
            }
            if (state->active) {
              srf_engine::Json result = srf_engine::Json::object();
              result["accepted"] = false;
              result["error"] = "busy";
              return {result, {}};
            }
            MoveGroupGoal goal;
            goal.preset = params["preset"].as_string();
            goal.plan_only = params["plan_only"].as_bool(false);
            goal.cartesian = params["cartesian"].as_bool(true);
            const double grip_mm = params["grip"].as_double(-1.0);
            goal.grip = grip_mm < 0.0 ? -1.0 : grip_mm / 1000.0;
            goal.speed = params["speed"].as_double(1.0);
            goal.goal_orientation_tolerance = params["pitch_tolerance"].as_double(0.0) * 3.14159265358979323846 / 180.0;
            goal.planner_id = params["planner_id"].as_string();
            goal.controller = params["controller"].as_string();
            if (goal.preset.empty()) {
              const double x = params["x"].as_double();
              const double y = params["y"].as_double();
              const double z = params["z"].as_double(0.32);
              const double pitch = params["pitch"].as_double() * 3.14159265358979323846 / 180.0;
              const double roll = params["roll"].as_double() * 3.14159265358979323846 / 180.0;  // 관절이 4 개가 아닌 팔만
              const double yaw = params["yaw"].as_double(std::atan2(y, x) * 180.0 / 3.14159265358979323846) * 3.14159265358979323846 / 180.0;  // 4 개면 화면이 URDF 의 joint1 축에서 잰다
              const std::string frame = params["frame"].as_string();
              goal.target_pose.header = srf_engine::msgs::Header{context.now(), frame.empty() ? "base_link" : frame};
              goal.target_pose.pose.position = {x, y, z};
              goal.target_pose.pose.orientation = srf_engine::math::from_rpy(roll, pitch, yaw);
            }
            state->handle = state->client->send_goal(
                goal, [feedback](const MoveGroupFeedback& now) {
                  srf_engine::Json json = srf_engine::Json::object();
                  json["progress"] = now.progress;
                  json["state"] = now.state;
                  feedback(json);
                });
            state->app = called_app();  // 보내기가 던지면 handle 은 앞의 목표 그대로다
            srf_engine::Json result = srf_engine::Json::object();
            result["goal_id"] = state->handle->goal_id();
            result["accepted"] = state->handle->status() != srf_engine::GoalStatus::Rejected;
            state->active = state->handle->status() == srf_engine::GoalStatus::Accepted;
            state->active_since = std::chrono::steady_clock::now();
            if (!result["accepted"].as_bool()) return {result, {}};
            return {result, [handle = state->handle]() -> std::optional<srf_engine::Json> {
              const auto end = handle->result(0.0);
              if (end.status == srf_engine::GoalStatus::Accepted) return std::nullopt;
              if (const std::string why = move_failure(end); !why.empty()) throw std::runtime_error(why);
              return srf_engine::Json::object();
            }};
          });

  rpc.add_action_cancel("moveit/cancel",
          [state](const srf_engine::Json& params) {
            std::lock_guard<std::mutex> lock(state->mutex);
            const std::string goal_id = params["goal_id"].as_string();
            srf_engine::Json result = srf_engine::Json::object();
            // 번호가 없으면 (새로 고친 화면) 마지막 목표를. 그것이 다른 App 에서 가는 중이면 취소하지 않고 어디인지 알린다: 남의 목표일 수 있다
            const auto asked = called_app();
            if (goal_id.empty() && state->handle && state->handle->status() == srf_engine::GoalStatus::Accepted && asked != 0 && state->app != 0 && asked != state->app) {
              result["ok"] = false;
              result["app"] = srf_engine::net::app_tag(srf_engine::net::app_name(state->app), state->app, 16);
              return result;
            }
            result["ok"] = goal_id.empty() ? state->handle && state->handle->cancel() : state->client->cancel(goal_id);
            if (result["ok"].as_bool()) {
              state->active = false;
            }
            return result;
          });

  rpc.add_service("moveit/scrub",
          [&context](const srf_engine::Json& params) {
            const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::Bool>(
                "move_group/scrub",
                srf_engine::msgs::String{std::to_string(params["index"].as_int())});
            srf_engine::Json result = srf_engine::Json::object();
            result["ok"] = response.data;
            return result;
          });

  // 플래너 목록과 지금 것 · 바꾸기 ({plugin: type}): moveit_planner 의 서비스 JSON 그대로
  rpc.add_query_service("moveit/list_plugins", [&context](const srf_engine::Json&) {
    const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::String>("moveit_planner/list_plugins", srf_engine::msgs::String{});
    return srf_engine::Json::parse(response.data).value_or(srf_engine::Json::object());
  });
  rpc.add_service("moveit/set_plugin", [&context](const srf_engine::Json& params) {
    const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::String>(
        "moveit_planner/set_plugin", srf_engine::msgs::String{params["plugin"].as_string()});
    return srf_engine::Json::parse(response.data).value_or(srf_engine::Json::object());
  });

  // {on} — 팔이 못 본 곳을 지난다: 사람이 누를 때만 부른다
  rpc.add_service("moveit/look_around",
          [&context](const srf_engine::Json& params) {
            const auto response = context.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
                "move_group/look_around", srf_engine::msgs::SetBoolRequest{params["on"].as_bool()});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = srf_viz::i18n::received(response.message);
            return result;
          });
}

// arm/*: 로봇 앱이 여는 서비스 (std_srvs · arm/reset). 코어 화면의 host.setArmTorque · stopArm · resetArm 도 이것을 부른다
void add_arm_rpc(WebRpc& rpc, srf_engine::Context& context) {
  rpc.add_service("arm/set_torque",
          [&context](const srf_engine::Json& params) {
            const auto response = context.services().call<srf_engine::msgs::SetBoolRequest,
                                                          srf_engine::msgs::SetBoolResponse>(
                "arm/set_torque", srf_engine::msgs::SetBoolRequest{params["on"].as_bool()});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = srf_viz::i18n::received(response.message);
            return result;
          });

  rpc.add_service("arm/set_torque_joints",  // {mask: "1,0,,1,"} — joint1~4 · 그리퍼 (1 켬 · 0 끔 · 빈칸 그대로)
          [&context](const srf_engine::Json& params) {
            const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>(
                "arm/set_torque_joints", srf_engine::msgs::String{params["mask"].as_string()});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = srf_viz::i18n::received(response.message);
            return result;
          });

  rpc.add_stop_service("arm/stop",
          [&context](const srf_engine::Json&) {
            const auto response = stop_arm(context);
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = srf_viz::i18n::received(response.message);
            return result;
          });

  rpc.add_service("arm/reset",
          [&context](const srf_engine::Json& params) {
            const auto response = context.services().call<ArmResetRequest,
                                                          ArmResetResponse>(
                "arm/reset",
                ArmResetRequest{params["target"].as_string("all")});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = srf_viz::i18n::received(response.message);
            return result;
          });
}

void add_topics(srf_viz::web::VizWebHost& host) {
  using srf_engine::net::Kind;
  host.add_topic({"arm_status", Kind::String, srf_engine::QOS_DEFAULT});
  host.add_topic({"moveit_status", Kind::String, srf_engine::QOS_DEFAULT});
  host.add_topic({"moveit_state", Kind::String, srf_engine::QOS_DEFAULT});
  host.add_topic({"moveit_target_pose", Kind::Pose, srf_engine::QOS_DEFAULT});
  host.add_topic({"moveit_arm", Kind::Path, srf_engine::QOS_DEFAULT});
  host.add_topic({"moveit_path", Kind::Path, srf_engine::QOS_DEFAULT});
  host.add_topic({"moveit/controller_list", Kind::String, srf_engine::QOS_LATCHED});
}

void configure_panel(srf_viz::web::VizWebHost& host) {
  register_codecs();
  host.add_www(SRF_MANIPULATION_VIZ_WEB_WWW);
  host.add_lang(SRF_MANIPULATION_LANG);
  add_topics(host);
  add_move_rpc(host.rpc(), host.context());
  add_arm_rpc(host.rpc(), host.context());
}

std::map<std::string, std::string> js_options(const ManipulatorWebOptions& options) {
  std::map<std::string, std::string> out{{"command_topic", options.command_topic}};
  if (options.joint_torque) out["joint_torque"] = "1";
  if (options.arm_servo) out["arm_servo"] = "1";
  for (const auto& [name, title] : options.pose_titles) out["pose." + name] = title;
  return out;
}

}  // namespace

MoveItWebPlugin::MoveItWebPlugin(const ManipulatorWebOptions& options)
    : VizWebPlugin({"moveit", "MoveIt", "/srf_manipulation.js", js_options(options)}) {}
void MoveItWebPlugin::configure(srf_viz::web::VizWebHost& host) { configure_panel(host); }

ManipulatorWebPlugin::ManipulatorWebPlugin(const ManipulatorWebOptions& options)
    : VizWebPlugin({"manipulator", "Manipulator", "/srf_manipulation.js", js_options(options)}) {}
void ManipulatorWebPlugin::configure(srf_viz::web::VizWebHost& host) { configure_panel(host); }

void register_web_plugins(srf_viz::web::VizWebPluginRegistry& registry, const std::vector<std::string>& ids,
                          const ManipulatorWebOptions& options) {
  for (const auto& id : ids) {
    if (id == "moveit") {
      registry.add(id, [options] { return std::make_unique<MoveItWebPlugin>(options); });
    } else if (id == "manipulator") {
      registry.add(id, [options] { return std::make_unique<ManipulatorWebPlugin>(options); });
    }
  }
}

}  // namespace srf_manipulation::viz
