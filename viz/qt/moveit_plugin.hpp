#pragma once

#include <array>
#include <memory>
#include <string>

#include "core/moveit_text.hpp"
#include "srf_engine/action/action_client.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

class QCheckBox;
class QComboBox;
class QDockWidget;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSlider;
class QTimer;
class QWidget;

namespace srf_viz::qt {
class SceneView;
}

namespace srf_manipulation::viz {

// MoveIt 패널 + MoveIt 탭. 명령은 move_action 액션/scrub 서비스로,
// 상태는 moveit_* 토픽으로 받는다.
class MoveItPlugin final : public srf_viz::qt::VizPlugin {
 public:
  MoveItPlugin() : srf_viz::qt::VizPlugin({"moveit", "MoveIt", "1.0", {}}) {}
  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  void build_dock();
  void refresh();
  void follow_robot();  // ★ 이 바뀌면 앞 로봇에게 묻던 것 · 보내던 것을 잊는다
  void publish_target(bool preview = false);
  void send_goal(bool plan_only, const std::string& preset = {});
  void send_scrub(int index);
  void load_planners();
  void forget_planners() { ++planners_turn_, planners_asking_ = false, planners_retry_ = 0.0; }  // 묻는 중이던 답은 버리고 다시 묻는다
  void set_planner(const std::string& type);
  void look_around(bool on);
  void update_preview();
  void set_target_from_current();
  void plan();
  void execute();
  void stop();
  void on_target_dragged(const srf_engine::msgs::Transform& target, bool turned);
  void on_grip_dragged(double open);
  void begin_drag();
  [[nodiscard]] double arm_yaw() const;
  void on_drag_finished();
  void on_drag_cancelled();
  void show_arm(const MoveitState& state);  // 이 팔의 틀과 칸
  void set_target(const MoveitState& state);
  [[nodiscard]] srf_engine::msgs::Quaternion target_orientation() const;

  srf_viz::qt::VizHost* host_ = nullptr;
  srf_viz::qt::SceneView* view_ = nullptr;
  QDockWidget* dock_ = nullptr;
  QDoubleSpinBox* x_ = nullptr;
  QDoubleSpinBox* y_ = nullptr;
  QDoubleSpinBox* z_ = nullptr;
  QDoubleSpinBox* pitch_ = nullptr;
  QWidget* turn_box_ = nullptr;  // 비틀기 · 좌우: 관절이 4 개가 아닌 팔만 (MoveitState::rpy)
  QDoubleSpinBox* roll_ = nullptr;
  QDoubleSpinBox* yaw_ = nullptr;
  QDoubleSpinBox* pitch_tolerance_ = nullptr;
  QDoubleSpinBox* gripper_ = nullptr;
  QCheckBox* cartesian_ = nullptr;
  QComboBox* planner_ = nullptr;  // 앱이 지금 쓰는 플래너 (moveit_planner/list_plugins · set_plugin)
  QLabel* planner_note_ = nullptr;
  QWidget* look_ = nullptr;  // 팔 둘레 보기: 3D 지도를 읽는 플래너일 때만 보인다
  QPushButton* current_button_ = nullptr;
  QPushButton* plan_button_ = nullptr;
  QPushButton* execute_button_ = nullptr;
  QPushButton* cancel_button_ = nullptr;
  QLabel* current_label_ = nullptr;
  QLabel* status_label_ = nullptr;
  QSlider* scrub_ = nullptr;
  QTimer* refresh_timer_ = nullptr;
  QTimer* preview_timer_ = nullptr;
  QTimer* scrub_timer_ = nullptr;
  using MoveClient = srf_engine::ActionClient<MoveGroupGoal,
                                         MoveGroupFeedback,
                                         MoveGroupResult>;
  using MoveHandle = std::shared_ptr<srf_engine::ClientGoalHandle<MoveGroupGoal, MoveGroupFeedback, MoveGroupResult>>;
  void cancel(MoveHandle handle);
  std::shared_ptr<MoveClient> client_;  // 보내는 스레드도 쥔다
  MoveHandle handle_;
  // 로봇에게 부르는 것은 모두 다른 스레드에서 (run_in_background): 답 없는 로봇이 창을 멎게 하지 않는다. 답은 turn_ 이 그대로일 때만 쓴다
  std::string robot_;           // 보는 로봇 (★)
  int turn_ = 0;                // ★ 이 바뀔 때마다
  int stops_ = 0;               // [취소] 를 누른 횟수: 보내는 사이에 눌렀으면 받아들여진 뒤 취소한다
  bool sending_ = false;        // goal 을 보냈고 받을지 아직 답이 없다
  bool preview_again_ = false;  // 그 사이 목표가 바뀌었다: 끝나면 가장 새것으로 한 번
  bool scrubbing_ = false, scrub_again_ = false;
  int scrub_index_ = 0;
  bool dragging_ = false;
  bool holding_ = false;                   // 놓았고, 앱의 목표는 아직 놓기 전의 것 (before_drop_) 이다: 손잡이는 칸의 값에 있다
  srf_engine::msgs::Pose before_drop_;
  std::array<double, 7> before_drag_{};    // x, y, z, roll, pitch, yaw, grip of the boxes
  QString move_error_;  // 안 된 까닭: 다음 goal 을 보낼 때까지 moveit_status 대신 보인다
  bool free_ = false;                // 손끝이 어느 쪽으로든 돈다
  std::string frame_ = "base_link";  // 목표를 재는 틀
  bool executing_ = false;
  bool updating_ = false;
  bool target_initialized_ = false;
  bool has_plan_ = false;
  int points_ = 0;
  int planners_turn_ = 0;  // 묻는 사이에 바뀌었으면 (★ · 고른 플래너) 그 답은 버린다
  bool planners_asking_ = false;
  bool world_loaded_ = false;
  double planners_retry_ = 0.0;
};

}  // namespace srf_manipulation::viz
