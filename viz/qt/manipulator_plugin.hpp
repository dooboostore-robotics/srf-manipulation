#pragma once

#include <QObject>
#include <QString>

#include <array>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_viz/qt/viz_plugin.hpp"

class QComboBox;
class QDockWidget;
class QHBoxLayout;
class QLabel;
class QPushButton;
class QSlider;
class QTimer;

namespace srf_manipulation::viz {

// 매니퓰레이터 수동 제어 플러그인: 관절 슬라이더, 그리퍼, Torque/자세/E-STOP/Reset.
// arm_joint_command는 control forward_command_controller가 활성일 때 하드웨어로 간다.
class ManipulatorPlugin final : public QObject, public srf_viz::qt::VizPlugin {
  Q_OBJECT

 public:
  ManipulatorPlugin();
  ~ManipulatorPlugin() override;

  void initialize(srf_viz::qt::VizHost& host) override;
  void shutdown() override;

 private:
  void send_target();
  void refresh();
  void set_status(const QString& text);
  void set_slider_values(const std::array<double, 5>& positions);
  void cancel_moveit_if_executing();
  void reset_arm();
  void set_manual_mode(bool manual);
  void send_move_preset(const std::string& preset);
  void load_poses();  // 자세 단추를 보는 로봇의 목록 (moveit_planner 의 pose_names) 대로
  [[nodiscard]] QString error_summary() const;

  srf_viz::qt::VizHost* host_ = nullptr;
  QDockWidget* dock_ = nullptr;
  std::array<QSlider*, 4> sliders_{};
  std::array<QLabel*, 4> value_labels_{};
  QSlider* gripper_ = nullptr;
  QLabel* gripper_label_ = nullptr;
  QLabel* status_ = nullptr;
  QPushButton* torque_ = nullptr;
  QHBoxLayout* buttons_ = nullptr;
  std::vector<QPushButton*> pose_buttons_;
  std::function<void(const std::string&)> run_pose_;
  bool poses_loaded_ = false;
  std::string poses_robot_;
  std::chrono::steady_clock::time_point poses_retry_{};
  QComboBox* reset_target_ = nullptr;
  QPushButton* reset_button_ = nullptr;
  QSlider* speed_ = nullptr;
  QLabel* speed_label_ = nullptr;
  QTimer* send_timer_ = nullptr;
  QTimer* refresh_timer_ = nullptr;
  using MoveClient = srf_engine::ActionClient<srf_manipulation::MoveGroupGoal,
                                         srf_manipulation::MoveGroupFeedback,
                                         srf_manipulation::MoveGroupResult>;
  std::unique_ptr<MoveClient> move_client_;
  std::shared_ptr<srf_engine::ClientGoalHandle<srf_manipulation::MoveGroupGoal,
                                          srf_manipulation::MoveGroupFeedback,
                                          srf_manipulation::MoveGroupResult>> move_handle_;
  QString move_error_;  // 자세 단추 · E-STOP 이 안 된 까닭: 다음에 누를 때까지 관절 글 앞에 보인다
  bool manual_mode_ = false;
  std::array<double, 5> target_{};
  std::array<double, 5> output_{};
  bool moving_ = false;
  bool initialized_ = false;
  bool updating_ = false;
  bool torque_on_ = true;
  double speed_value_ = 0.35;
  bool active_ = false;
};

}  // namespace srf_manipulation::viz
