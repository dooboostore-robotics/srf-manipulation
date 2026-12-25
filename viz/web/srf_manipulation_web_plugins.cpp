#include "srf_manipulation_web_plugins.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_protocol.hpp"
#include "srf_engine/qos.hpp"
#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/move_failure.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_manipulation/stop_arm.hpp"
#include "srf_viz/web/context_link.hpp"
#include "srf_viz/web/web_rpc.hpp"

namespace srf_manipulation::viz {

namespace {

using srf_viz::web::WebRpc;

using MoveClient = srf_engine::ActionClient<MoveGroupGoal, MoveGroupFeedback, MoveGroupResult>;
using MoveHandle = srf_engine::ClientGoalHandle<MoveGroupGoal, MoveGroupFeedback, MoveGroupResult>;

struct MoveState {
  explicit MoveState(srf_engine::Context& context) : client(std::make_shared<MoveClient>(context, MOVE_ACTION)) {}
  std::shared_ptr<MoveClient> client;
  std::shared_ptr<MoveHandle> handle;
  bool active = false;
  std::chrono::steady_clock::time_point active_since;
  std::mutex mutex;
};

// moveit/*: move_action · scrub · 플래너 목록 · 팔 둘레 보기. MoveIt · Manipulator 패널이 같이 쓴다 (둘 다 더하면 뒤엣것이 갈아 끼운다)
void add_move_rpc(WebRpc& rpc, srf_engine::Context& context) {
  auto state = std::make_shared<MoveState>(context);
  rpc.add("moveit/send_goal",
          [state, &context](const srf_engine::Json& params,
                            const WebRpc::Notify& notify) {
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
              return result;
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
              const double yaw = params["yaw"].as_double(std::atan2(y, x));  // 화면이 URDF 의 joint1 축에서 잰다
              goal.target_pose.header = srf_engine::msgs::Header{context.now(), "base_link"};
              goal.target_pose.pose.position = {x, y, z};
              goal.target_pose.pose.orientation = srf_engine::math::from_rpy(0.0, pitch, yaw);
            }
            state->handle = state->client->send_goal(
                goal, [notify](const MoveGroupFeedback& feedback) {
                  srf_engine::Json event = srf_engine::Json::object();
                  event["progress"] = feedback.progress;
                  event["state"] = feedback.state;
                  notify("moveit/feedback", event);
                });
            srf_engine::Json result = srf_engine::Json::object();
            result["goal_id"] = state->handle->goal_id();
            result["accepted"] = state->handle->status() != srf_engine::GoalStatus::Rejected;
            state->active = state->handle->status() == srf_engine::GoalStatus::Accepted;
            state->active_since = std::chrono::steady_clock::now();
            return result;
          });

  // {goal_id} → {done, error}: 끝났는지 · 왜 안 됐는지. 화면이 끝날 때까지 되묻는다 (move_group.js 의 goalError)
  rpc.add("moveit/get_result",
          [state](const srf_engine::Json& params, const WebRpc::Notify&) {
            std::lock_guard<std::mutex> lock(state->mutex);
            srf_engine::Json result = srf_engine::Json::object();
            const bool current = state->handle && state->handle->goal_id() == params["goal_id"].as_string();  // 아니면 다음 goal 이 갈아 끼웠다
            const bool done = !current || state->handle->status() != srf_engine::GoalStatus::Accepted;
            result["done"] = done;
            result["error"] = current && done ? move_failure(state->handle->result(0.0)) : std::string();
            return result;
          });

  rpc.add("moveit/cancel",
          [state](const srf_engine::Json& params, const WebRpc::Notify&) {
            std::lock_guard<std::mutex> lock(state->mutex);
            std::string goal_id = params["goal_id"].as_string();
            if (goal_id.empty() && state->handle) {
              goal_id = state->handle->goal_id();
            }
            srf_engine::Json result = srf_engine::Json::object();
            result["ok"] = !goal_id.empty() && state->client->cancel(goal_id);
            if (result["ok"].as_bool()) {
              state->active = false;
            }
            return result;
          });

  rpc.add("moveit/scrub",
          [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
            const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::Bool>(
                "move_group/scrub",
                srf_engine::msgs::String{std::to_string(params["index"].as_int())});
            srf_engine::Json result = srf_engine::Json::object();
            result["ok"] = response.data;
            return result;
          });

  // moveit_msgs/srv/QueryPlannerInterfaces → {planner_interfaces: [{name, pipeline_id, planner_ids}]}
  rpc.add("moveit/query_planner_interface",
          [&context](const srf_engine::Json&, const WebRpc::Notify&) {
            const auto response = context.services().call<QueryPlannerInterfacesRequest, QueryPlannerInterfacesResponse>(
                std::string("move_group/") + QUERY_PLANNERS_SERVICE, QueryPlannerInterfacesRequest{});
            srf_engine::Json list = srf_engine::Json::array();
            for (const auto& item : response.planner_interfaces) {
              srf_engine::Json ids = srf_engine::Json::array();
              for (const auto& id : item.planner_ids) ids.push(srf_engine::Json(id));
              srf_engine::Json one = srf_engine::Json::object();
              one["name"] = item.name;
              one["pipeline_id"] = item.pipeline_id;
              one["planner_ids"] = std::move(ids);
              list.push(std::move(one));
            }
            srf_engine::Json result = srf_engine::Json::object();
            result["planner_interfaces"] = std::move(list);
            return result;
          });

  // {on} — 팔이 못 본 곳을 지난다: 사람이 누를 때만 부른다
  rpc.add("moveit/look_around",
          [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
            const auto response = context.services().call<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
                "move_group/look_around", srf_engine::msgs::SetBoolRequest{params["on"].as_bool()});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });
}

// arm/*: 로봇 앱이 여는 서비스 (std_srvs · arm/reset). 코어 화면의 host.setArmTorque · stopArm · resetArm 도 이것을 부른다
void add_arm_rpc(WebRpc& rpc, srf_engine::Context& context) {
  rpc.add("arm/set_torque",
          [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
            const auto response = context.services().call<srf_engine::msgs::SetBoolRequest,
                                                          srf_engine::msgs::SetBoolResponse>(
                "arm/set_torque", srf_engine::msgs::SetBoolRequest{params["on"].as_bool()});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("arm/set_torque_joints",  // {mask: "1,0,,1,"} — joint1~4 · 그리퍼 (1 켬 · 0 끔 · 빈칸 그대로)
          [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
            const auto response = context.services().call<srf_engine::msgs::String, srf_engine::msgs::TriggerResponse>(
                "arm/set_torque_joints", srf_engine::msgs::String{params["mask"].as_string()});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("arm/stop",
          [&context](const srf_engine::Json&, const WebRpc::Notify&) {
            const auto response = stop_arm(context);
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
            return result;
          });

  rpc.add("arm/reset",
          [&context](const srf_engine::Json& params, const WebRpc::Notify&) {
            const auto response = context.services().call<ArmResetRequest,
                                                          ArmResetResponse>(
                "arm/reset",
                ArmResetRequest{params["target"].as_string("all")});
            srf_engine::Json result = srf_engine::Json::object();
            result["success"] = response.success;
            result["message"] = response.message;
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
    : VizWebPlugin({"moveit", "MoveIt", "/plugins/moveit.js", js_options(options)}) {}
void MoveItWebPlugin::configure(srf_viz::web::VizWebHost& host) { configure_panel(host); }

ManipulatorWebPlugin::ManipulatorWebPlugin(const ManipulatorWebOptions& options)
    : VizWebPlugin({"manipulator", "Manipulator", "/plugins/manipulator.js", js_options(options)}) {}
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
