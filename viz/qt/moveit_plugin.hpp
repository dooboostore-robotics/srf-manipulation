#pragma once

#include <future>
#include <memory>
#include <string>

#include "srf_engine/action.hpp"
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
  void publish_target(bool preview = false);
  void send_goal(bool plan_only, const std::string& preset = {});
  void send_scrub(int index);
  void load_planners();
  void set_planner(const std::string& type);
  void look_around(bool on);
  void update_preview();
  void set_target_from_current();
  void plan();
  void execute();
  void stop();
  void on_target_dragged(double x, double y, double z);
  void on_pitch_dragged(double degrees);
  void on_drag_finished();

  srf_viz::qt::VizHost* host_ = nullptr;
  srf_viz::qt::SceneView* view_ = nullptr;
  QDockWidget* dock_ = nullptr;
  QDoubleSpinBox* x_ = nullptr;
  QDoubleSpinBox* y_ = nullptr;
  QDoubleSpinBox* z_ = nullptr;
  QDoubleSpinBox* pitch_ = nullptr;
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
  std::unique_ptr<MoveClient> client_;
  std::shared_ptr<srf_engine::ClientGoalHandle<MoveGroupGoal,
                                          MoveGroupFeedback,
                                          MoveGroupResult>> handle_;
  int scrub_index_ = 0;
  bool dragging_ = false;
  double last_drag_publish_ = 0.0;
  QString move_error_;  // 안 된 까닭: 다음 goal 을 보낼 때까지 moveit_status 대신 보인다
  bool executing_ = false;
  bool updating_ = false;
  bool target_initialized_ = false;
  bool has_plan_ = false;
  int points_ = 0;
  std::future<std::string> planners_answer_;  // 화면이 답을 기다리며 멎지 않게 다른 스레드에서 묻는다
  bool planners_stale_ = false;  // 그 답은 버린다 (로봇이 바뀌었거나 그 사이에 바꿨다). future 를 비우면 답이 올 때까지 멎는다
  bool world_loaded_ = false;
  double planners_retry_ = 0.0;
  std::string planners_robot_;  // 물은 로봇
};

}  // namespace srf_manipulation::viz
