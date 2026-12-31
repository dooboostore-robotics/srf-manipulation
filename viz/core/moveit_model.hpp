#pragma once
// MoveIt 화면 모델 (MVVM): 보는 앱의 moveit_status · moveit_state · 계획 궤적, 고르는 값 (목표 · 그리퍼 · 직선 · 허용 · 속도),
// 앱에서 읽은 목록 (플래너와 지금 것 · 자세 이름 · 3D 지도를 읽는지), 명령 (플래너 바꾸기 · 계획 · 실행 · 자세 · 취소 · 정지 · 둘러보기).
// 지키는 규칙: 둘러보기는 화면이 사람에게 물은 뒤에만 부른다 · 3D 지도를 안 읽는 앱에는 둘러보기를 내지 않는다 · 답은 Task 로 온다.
#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "core/moveit_text.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/rcl_interfaces.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_viz/core/lifetime.hpp"
#include "srf_viz/core/task.hpp"
#include "srf_viz/core/topic_slot.hpp"

namespace srf_viz::core {
class ActionService;
class Frames;
class ServiceService;
class TopicService;
}  // namespace srf_viz::core

namespace srf_manipulation::viz {

// 고르는 값 (화면 칸). 목표는 손끝 (MoveitState::frame, m) 과 pitch (deg). 그리퍼 · 허용 · 속도는 화면 단위
struct MoveitSetup {
  double x = 0.2, y = 0.0, z = 0.2;
  double pitch = 0.0;      // deg
  double roll = 0.0, yaw = 0.0;  // deg, 관절이 4 개가 아닌 팔에서만 쓴다 (MoveitState::rpy)
  double grip = -1.0;      // mm, 음수 = 지금 그리퍼 그대로
  double tolerance = 0.0;  // pitch 허용 (deg)
  double speed = 1.0;      // ×
  bool cartesian = true;   // 직선 (Cartesian)
};

class MoveitModel {
 public:
  // 앱에서 읽은 것: 플래너 목록과 지금 것 (moveit_planner/list_plugins) · 자세 이름 · 3D 지도를 읽는지 (moveit_planner)
  struct Catalog {
    PlannerChoice planner;
    std::vector<std::string> poses;  // 자세 이름
    bool reads_world = false;        // 3D 지도를 읽는다 → 둘러보기를 낸다
  };

  MoveitModel(srf_viz::core::TopicService& topics, srf_viz::core::ServiceService& services, srf_viz::core::ActionService& actions, const srf_viz::core::Frames& frames);
  MoveitModel(const MoveitModel&) = delete;
  MoveitModel& operator=(const MoveitModel&) = delete;

  [[nodiscard]] std::string status() const;  // moveit_status 글 ("" = 아직 없다)
  [[nodiscard]] MoveitState state() const;   // moveit_state 를 읽은 것
  [[nodiscard]] srf_viz::core::TopicSlot<srf_engine::msgs::Path>& arm() { return arm_; }    // 팔 (base_link)
  [[nodiscard]] srf_viz::core::TopicSlot<srf_engine::msgs::Path>& path() { return path_; }  // 계획한 손끝 경로
  // 3D 지도 (map_surface) 의 점 가운데 yaw 방향 평면에서 두께 (m) 안에 든 것: {그 방향의 거리, 높이} (base_link). 지도나 TF 가 없으면 빈다
  [[nodiscard]] std::vector<std::array<double, 2>> world_slice(double yaw, double thickness);

  [[nodiscard]] MoveitSetup& setup() { return setup_; }
  // 목표 칸을 손으로 고쳤는지 — 고쳤으면 손끝을 더 따라가지 않는다
  void mark_edited() { edited_ = true; }
  // 아직 안 고쳤으면 목표를 손끝에 맞춘다 (화면 tick). 보는 앱이 바뀌면 고친 것도 버린다: 앞 팔의 목표를 이 팔에게 보내지 않는다. 현재 자세 단추는 use_current_pose
  void follow_current();
  void use_current_pose();
  [[nodiscard]] const Catalog& catalog() const { return catalog_; }
  // 보는 앱이 바뀌면 다시. 플래너는 3 초마다 (다른 화면에서 바꾼 것도 보인다), 나머지는 한 번 (화면 tick)
  void load_catalog();
  // 앱의 플래너를 바꾼다 (moveit_planner/set_plugin): 플래너를 안 적은 모든 목표가 이것을 쓴다. 답은 {ok, error} (switch_error)
  srf_viz::core::Task<srf_engine::msgs::String> set_planner(const std::string& type);
  void read_planners();

  // 마지막 결과 글 (안 된 까닭 · 된 일). 화면이 쓴다
  [[nodiscard]] const std::string& notice() const { return notice_; }
  void set_notice(std::string notice) { notice_ = std::move(notice); }

  // 명령. pose 가 있으면 목표 칸 대신 그 자세로 간다. 결과 Task 의 글은 안 된 까닭 ("" = 잘 됐다)
  srf_viz::core::Task<std::string> send(bool plan_only, const std::string& pose = {});
  srf_viz::core::Task<srf_viz::core::Unit> cancel();
  srf_viz::core::Task<srf_engine::msgs::TriggerResponse> stop();  // 팔 멈추기 (stop_arm)
  srf_viz::core::Task<srf_engine::msgs::SetBoolResponse> look_around(bool on);

 private:
  [[nodiscard]] srf_manipulation::MoveGroupGoal goal(bool plan_only, const std::string& pose) const;

  srf_viz::core::TopicService& topics_;
  srf_viz::core::ServiceService& services_;
  srf_viz::core::ActionService& actions_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& status_;
  srf_viz::core::TopicSlot<srf_engine::msgs::String>& state_;
  srf_viz::core::TopicSlot<srf_engine::msgs::Path>& arm_;
  srf_viz::core::TopicSlot<srf_engine::msgs::Path>& path_;
  srf_viz::core::TopicSlot<srf_engine::msgs::PointCloud2>& world_;
  const srf_viz::core::Frames& frames_;
  std::shared_ptr<const srf_engine::msgs::PointCloud2> world_seen_;  // world_points_ 를 푼 메시지
  std::vector<float> world_points_;                                   // x y z …
  MoveitSetup setup_;
  bool edited_ = false;
  std::string setup_app_;  // 목표 칸이 누구의 팔 것인지
  Catalog catalog_;
  bool loaded_ = false;  // 자세 이름 · 3D 지도
  int turn_ = 0;         // 늦게 온 옛 플래너 답은 버린다
  std::string catalog_app_;  // 이 목록이 누구의 것인지
  std::chrono::steady_clock::time_point retry_at_{};
  std::string notice_;
  srf_viz::core::Lifetime lifetime_;
};

}  // namespace srf_manipulation::viz
