#include "core/moveit_model.hpp"

#include <cmath>
#include <memory>

#include "core/moveit_actions.hpp"
#include "srf_engine/math.hpp"
#include "srf_manipulation/stop_arm.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_viz/core/bus.hpp"
#include "srf_viz/core/frames.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/core/point_boxes.hpp"
#include "srf_viz/core/store.hpp"
#include "srf_engine/qos.hpp"

namespace srf_manipulation::viz {

namespace core = srf_viz::core;
namespace msgs = srf_engine::msgs;
namespace rcl = srf_engine::msgs::rcl_interfaces;

namespace {
constexpr auto kRetry = std::chrono::seconds(3);
}  // namespace

MoveitModel::MoveitModel(core::Bus& bus, core::Store& store, const core::Frames& frames)
    : bus_(bus),
      context_(store.context()),
      status_(store.topic<msgs::String>("moveit_status", srf_engine::QOS_DEFAULT)),
      state_(store.topic<msgs::String>("moveit_state", srf_engine::QOS_DEFAULT)),
      arm_(store.topic<msgs::Path>("moveit_arm", srf_engine::QOS_DEFAULT)),
      path_(store.topic<msgs::Path>("moveit_path", srf_engine::QOS_DEFAULT)),
      world_(store.topic<msgs::PointCloud2>("map_surface", srf_engine::QOS_LATCHED)),
      frames_(frames),
      actions_(std::make_shared<MoveitActions>(store.context())) {}

MoveitModel::~MoveitModel() = default;

std::string MoveitModel::status() const {
  const auto latest = status_.latest();
  return latest ? latest->data : std::string();
}

std::vector<std::array<double, 2>> MoveitModel::world_slice(double yaw, double thickness) {
  std::vector<std::array<double, 2>> out;
  const auto cloud = world_.latest();
  if (!cloud) return out;
  if (cloud != world_seen_) {
    world_seen_ = cloud;
    world_points_.clear();
    if (auto parts = core::decode_points(*cloud)) {
      for (const auto& part : *parts) world_points_.insert(world_points_.end(), part.xyz.begin(), part.xyz.end());
    }
  }
  const auto pose = frames_.lookup("base_link", cloud->header.frame_id);
  if (!pose) return out;
  const double c = std::cos(yaw), s = std::sin(yaw);
  for (std::size_t i = 0; i + 2 < world_points_.size(); i += 3) {
    const auto p = srf_engine::math::apply(pose->transform, msgs::Vector3{world_points_[i], world_points_[i + 1], world_points_[i + 2]});
    if (std::abs(c * p.y - s * p.x) <= thickness / 2) out.push_back({c * p.x + s * p.y, p.z});
  }
  return out;
}

MoveitState MoveitModel::state() const {
  const auto latest = state_.latest();
  return parse_state(latest ? latest->data : std::string());
}

void MoveitModel::follow_current() {
  if (const std::string app = bus_.robots().label(bus_.robots().focus()); app != setup_app_) setup_app_ = app, edited_ = false;
  if (edited_) return;
  const auto now = state();
  if (!now.tcp) return;
  setup_.x = (*now.tcp)[0];
  setup_.y = (*now.tcp)[1];
  setup_.z = (*now.tcp)[2];
  setup_.pitch = now.pitch;
  if (now.rpy) setup_.roll = (*now.rpy)[0], setup_.yaw = (*now.rpy)[2];
}

void MoveitModel::use_current_pose() {
  edited_ = false;  // 지금 손끝으로 옮기고, 다시 따라간다
  follow_current();
}

void MoveitModel::load_catalog() {
  const std::string app = bus_.robots().label(bus_.robots().focus());
  if (app != catalog_app_) {  // 다른 앱의 목록을 남기지 않는다
    catalog_ = {};
    catalog_app_ = app;
    loaded_ = false;
    ++turn_;
    retry_at_ = {};
  }
  if (std::chrono::steady_clock::now() < retry_at_) return;
  retry_at_ = std::chrono::steady_clock::now() + kRetry;
  read_planners();
  if (loaded_) return;
  bus_.call<rcl::GetParametersRequest, rcl::GetParametersResponse>("moveit_planner/get_parameters", rcl::GetParametersRequest{{"pose_names", "read_esdf_world"}})
      .then(lifetime_.guard(), [this, app](const core::Result<rcl::GetParametersResponse>& params) {
        if (app != catalog_app_ || !params || params.value().values.size() < 2) return;  // 계획 노드가 아직 없다 — 3 초 뒤 다시
        catalog_.poses = params.value().values[0].string_array_value;
        catalog_.reads_world = params.value().values[1].bool_value;
        loaded_ = true;
      });
}

void MoveitModel::read_planners() {
  bus_.call<msgs::String, msgs::String>("moveit_planner/list_plugins", {}).then(lifetime_.guard(), [this, mine = ++turn_](const core::Result<msgs::String>& answer) {
    if (mine == turn_ && answer) catalog_.planner = planner_choice(answer.value().data);
  });
}

core::Task<msgs::String> MoveitModel::set_planner(const std::string& type) {
  ++turn_;
  return bus_.call<msgs::String, msgs::String>("moveit_planner/set_plugin", {type});
}

core::Task<std::string> MoveitModel::send(bool plan_only, const std::string& pose) {
  follow_current();
  if (pose.empty() && !state().tcp) return bus_.run([] { return std::string(srf_viz::tr("srf-manipulation.moveit.now_waiting_for_the_tcp")); });  // 팔이 어떻게 도는지 아직 모른다
  const auto to = bus_.robots().target();
  MoveGroupGoal request = goal(plan_only, pose);
  return bus_.run([actions = actions_, request = std::move(request), to] { return actions->move(request, to); });
}

core::Task<core::Unit> MoveitModel::cancel() {
  const auto to = bus_.robots().target();
  return bus_.run([actions = actions_, to] { (void)actions->cancel(to); });
}

core::Task<msgs::TriggerResponse> MoveitModel::stop() {
  srf_engine::Context& context = context_;
  return bus_.run([&context, to = bus_.robots().target()] {
    const srf_engine::net::detail::PublishTargetScope scope(to);  // 기준 ★ 에게만 (웹 · Qt 와 같다)
    return stop_arm(context);
  });
}

core::Task<msgs::SetBoolResponse> MoveitModel::look_around(bool on) {
  return bus_.call<msgs::SetBoolRequest, msgs::SetBoolResponse>("move_group/look_around", msgs::SetBoolRequest{on});
}

MoveGroupGoal MoveitModel::goal(bool plan_only, const std::string& pose) const {
  MoveGroupGoal goal;
  goal.preset = pose;  // 자세 이름이 있으면 목표 칸은 안 쓰인다
  if (pose.empty()) {
    const auto now = state();
    const double yaw = now.rpy ? setup_.yaw * kPi / 180.0 : std::atan2(setup_.y, setup_.x);  // 관절 4 개: 화면이 joint1 축에서 잰다
    goal.target_pose.header = msgs::Header{0.0, now.frame};
    goal.target_pose.pose.position = {setup_.x, setup_.y, setup_.z};
    goal.target_pose.pose.orientation = srf_engine::math::from_rpy(now.rpy ? setup_.roll * kPi / 180.0 : 0.0, setup_.pitch * kPi / 180.0, yaw);
  }
  goal.plan_only = plan_only;
  goal.cartesian = setup_.cartesian;
  goal.grip = setup_.grip < 0.0 ? -1.0 : setup_.grip / 1000.0;
  goal.speed = setup_.speed;
  goal.goal_orientation_tolerance = setup_.tolerance * kPi / 180.0;
  return goal;
}

}  // namespace srf_manipulation::viz
