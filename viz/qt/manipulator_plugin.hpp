#pragma once

#include <QObject>
#include <QString>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/action/action_client.hpp"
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

// 매니퓰레이터 수동 제어 플러그인: 관절 슬라이더, 그리퍼, Torque/자세/팔 멈추기/Reset.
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
  void set_status(const QString& text, bool routine = false);  // routine: what refresh() shows all the time, not over a note
  void set_slider_values(const std::array<double, 5>& positions);
  struct Request {  // 로봇에게 부를 것. 빈 것은 건너뛴다
    bool cancel = false;  // 가던 MoveIt 목표
    std::string reset{};
    std::optional<bool> torque{}, manual{};  // manual: 슬라이더 (true) · MoveIt (false) 의 컨트롤러로
    std::string pose{};
  };
  void ask(Request request, std::function<void()> done);
  void follow_robot();
  void move_by_hand();
  void forget_motion();
  void show_buttons();
  void reset_arm();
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
  bool poses_loaded_ = false, poses_asking_ = false;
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
  std::shared_ptr<MoveClient> move_client_;  // 부르는 스레드도 쥔다
  using MoveHandle = std::shared_ptr<srf_engine::ClientGoalHandle<srf_manipulation::MoveGroupGoal,
                                          srf_manipulation::MoveGroupFeedback,
                                          srf_manipulation::MoveGroupResult>>;
  MoveHandle move_handle_;
  std::string robot_;     // 아래 것들의 로봇 (★)
  int turn_ = 0;          // ★ 이 바뀔 때마다
  std::shared_ptr<std::atomic<int>> stops_ = std::make_shared<std::atomic<int>>(0);  // 팔 멈추기를 누를 때마다: 부르는 스레드가 단계 사이에 본다
  bool busy_ = false;     // 로봇의 답을 기다린다
  bool by_hand_ = false;  // 답이 오면 슬라이더의 목표로 움직인다
  QString reset_answer_;
  QString move_error_;  // 자세 단추 · 팔 멈추기가 안 된 까닭: 다음에 누를 때까지 관절 글 앞에 보인다
  std::chrono::steady_clock::time_point note_until_{};
  std::atomic<std::int64_t> e_stop_ms_{0};  // 보는 로봇의 E-STOP 이 걸렸다고 들은 때 (steady ms, 0 = 풀림)
  std::atomic<bool> holds_{false};          // 걸렸지만 토크는 쥐고 있다 (E-PAUSE)
  [[nodiscard]] bool e_stop_on() const;
  srf_engine::Subscription<srf_engine::msgs::String> e_stop_states_;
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
