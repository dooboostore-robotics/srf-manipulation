#include "manipulator_plugin.hpp"

#include <memory>

#include <QComboBox>
#include <QDockWidget>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QStringList>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/move_failure.hpp"
#include "srf_manipulation/stop_arm.hpp"
#include "srf_engine/hardware/hardware.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/origin_state.hpp"
#include "srf_engine/qos.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/background.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_window.hpp"
#include "srf_viz/qt/translator.hpp"

namespace srf_manipulation::viz {

using namespace srf_viz::qt;  // the viewer API (VizHost, VizModel, SceneView, key bindings)

namespace {
constexpr double kPi = 3.14159265358979323846;
}

ManipulatorPlugin::ManipulatorPlugin()
    : VizPlugin({"manipulator", srf_viz::i18n::english("srf-manipulation.manipulator.manipulator"), "1.0", {"joint_states", "arm_status"}}) {}
ManipulatorPlugin::~ManipulatorPlugin() { shutdown(); }

void ManipulatorPlugin::initialize(VizHost& host) {
  if (active_) {
    return;
  }
  host_ = &host;
  register_codecs();  // move_action goals go to a robot over the peer network
  dock_ = new QDockWidget(srf_viz::i18n::english("srf-manipulation.manipulator.manipulator"), &host.window());
  dock_->setObjectName("manipulatorDock");
  dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea | Qt::BottomDockWidgetArea);
  dock_->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable |
                     QDockWidget::DockWidgetClosable);
  auto* panel = new QWidget(dock_);
  auto* layout = new QVBoxLayout(panel);
  layout->setContentsMargins(8, 8, 8, 8);
  layout->setSpacing(5);

  buttons_ = new QHBoxLayout();  // 자세 단추는 로봇이 말한 목록대로 팔 멈추기 앞에 들어간다 (load_poses)
  torque_ = srf_viz::qt::say(new QPushButton(panel), "srf-manipulation.manipulator.torque_on");
  auto* stop = srf_viz::qt::say(new QPushButton(panel), "srf-manipulation.manipulator.stop_arm");  // 팔만. 로봇을 통째로 세우는 E-STOP 은 App 고르는 창에 있다
  for (auto* button : {torque_, stop}) {
    buttons_->addWidget(button);
  }
  layout->addLayout(buttons_);

  auto* reset_row = new QHBoxLayout();
  auto* reset_name = srf_viz::qt::say(new QLabel(panel), "srf-manipulation.manipulator.reset");
  reset_name->setMinimumWidth(46);
  reset_target_ = new QComboBox(panel);
  reset_target_->addItems({"all", "joint1", "joint2", "joint3", "joint4", "gripper"});
  reset_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-manipulation.manipulator.reset_ar");
  reset_row->addWidget(reset_name);
  reset_row->addWidget(reset_target_, 1);
  reset_row->addWidget(reset_button_);
  layout->addLayout(reset_row);

  connect(torque_, &QPushButton::clicked, this, [this] {
    follow_robot();
    ask({.torque = !torque_on_}, [this] {
      if (move_error_.isEmpty()) set_status(torque_on_ ? QObject::tr("srf-manipulation.manipulator.torque_on") : QObject::tr("srf-manipulation.manipulator.torque_off_the_arm_moves"));
    });
  });

  const std::array<std::pair<int, int>, 4> ranges{{{ -180, 180 }, { -126, 126 }, { -114, 114 }, { -114, 126 }}};
  for (int i = 0; i < 4; ++i) {
    auto* row = new QHBoxLayout();
    auto* name = new QLabel(QString("joint%1").arg(i + 1), panel);
    name->setMinimumWidth(46);
    auto* slider = new QSlider(Qt::Horizontal, panel);
    slider->setRange(ranges[static_cast<std::size_t>(i)].first, ranges[static_cast<std::size_t>(i)].second);
    slider->setValue(0);
    auto* value = new QLabel("0.0°", panel);
    value->setMinimumWidth(52);
    value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    row->addWidget(name);
    row->addWidget(slider, 1);
    row->addWidget(value);
    layout->addLayout(row);
    sliders_[static_cast<std::size_t>(i)] = slider;
    value_labels_[static_cast<std::size_t>(i)] = value;
    connect(slider, &QSlider::valueChanged, this, [this, i, value](int degrees) {
      value->setText(QString::number(degrees, 'f', 1) + "°");
      if (updating_) {
        return;
      }
      follow_robot();
      target_[static_cast<std::size_t>(i)] = static_cast<double>(degrees) * kPi / 180.0;
      move_by_hand();
    });
  }
  auto* gripper_row = new QHBoxLayout();
  auto* gripper_name = srf_viz::qt::say(new QLabel(panel), "srf-manipulation.manipulator.gripper");
  gripper_name->setMinimumWidth(46);
  gripper_ = new QSlider(Qt::Horizontal, panel);
  gripper_->setRange(0, 27);
  gripper_->setValue(0);
  gripper_label_ = new QLabel("0.0 mm", panel);
  gripper_label_->setMinimumWidth(52);
  gripper_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  gripper_row->addWidget(gripper_name);
  gripper_row->addWidget(gripper_, 1);
  gripper_row->addWidget(gripper_label_);
  layout->addLayout(gripper_row);
  connect(gripper_, &QSlider::valueChanged, this, [this](int mm) {
    gripper_label_->setText(QString::number(mm, 'f', 1) + " mm");
    if (updating_) {
      return;
    }
    follow_robot();
    target_[4] = static_cast<double>(mm) / 1000.0;
    move_by_hand();
  });

  auto* speed_row = new QHBoxLayout();
  auto* speed_name = srf_viz::qt::say(new QLabel(panel), "srf-manipulation.manipulator.speed");
  speed_name->setMinimumWidth(46);
  speed_ = new QSlider(Qt::Horizontal, panel);
  speed_->setRange(10, 80);
  speed_->setValue(35);
  speed_label_ = new QLabel("0.35 rad/s", panel);
  speed_label_->setMinimumWidth(72);
  speed_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  speed_row->addWidget(speed_name);
  speed_row->addWidget(speed_, 1);
  speed_row->addWidget(speed_label_);
  layout->addLayout(speed_row);
  connect(speed_, &QSlider::valueChanged, this, [this](int value) {
    speed_value_ = static_cast<double>(value) / 100.0;
    speed_label_->setText(QString("%1 rad/s").arg(speed_value_, 0, 'f', 2));
  });

  status_ = srf_viz::qt::say(new QLabel(panel), "srf-manipulation.manipulator.arm_waiting_for_joint_states");
  // 상태 줄이 길어져도 줄바꿈으로 높이가 변해 아래 컨트롤이 밀리지 않게 한 줄 고정.
  status_->setWordWrap(false);
  status_->setFixedHeight(20);
  status_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
  layout->addWidget(status_);

  run_pose_ = [this](const std::string& pose) {
    follow_robot();
    moving_ = by_hand_ = false;  // 실제 이동은 MoveIt 이 한다 (슬라이더는 joint_states 를 따라간다)
    set_status(QObject::tr("srf-manipulation.manipulator.moveit").arg(QString::fromStdString(pose)));
    ask({.cancel = true, .torque = true, .manual = false, .pose = pose}, [] {});
  };
  connect(stop, &QPushButton::clicked, this, [this] {
    follow_robot();
    ++*stops_;
    moving_ = by_hand_ = false;
    run_in_background(this, [&context = host_->model().node().context(), client = move_client_, handle = move_handle_] {
      const auto response = srf_manipulation::stop_arm(context);
      if (handle && handle->status() == srf_engine::GoalStatus::Accepted) (void)handle->cancel();
      return response;
    }, [this, turn = turn_, stops = stops_->load()](std::optional<srf_engine::msgs::TriggerResponse> response, const std::string& error) {
      if (!active_) return;
      if (follow_robot(); turn != turn_ || stops != *stops_) return;
      const bool stopped = response && response->success;
      const QString text = QObject::tr("srf-manipulation.manipulator.stop_arm_answer").arg(response ? QObject::tr(response->message.c_str()) : QString::fromStdString(error));
      move_error_ = stopped ? QString() : text;  // refresh() 가 덮지 않게 남긴다
      status_->setStyleSheet(stopped ? "" : "color:#ff7070;");
      set_status(text);
      if (stopped) note_until_ = std::chrono::steady_clock::now() + std::chrono::seconds(3);  // refresh() 가 1 초에 열 번 쓴다: 읽을 만큼 둔다
    });
  });
  connect(reset_button_, &QPushButton::clicked, this, [this] { reset_arm(); });

  dock_->setWidget(panel);
  host.add_dock(dock_, Qt::RightDockWidgetArea);
  move_client_ = std::make_shared<MoveClient>(host.model().node().context(),
                                              srf_manipulation::MOVE_ACTION);
  e_stop_states_ = host.model().node().context().topics().subscribe<srf_engine::msgs::String>(  // 노드 이름 없이: 토픽 목록에서 끌 수 없다
      "hardware/e_stop_level",
      [this, model = &host.model()](const srf_engine::msgs::String& level) {  // 0.5 초마다 온다. 빈 글 = 풀림
        if (!model->from_focus()) return;
        const bool on = !level.data.empty(), pressed = on && !e_stop_on();
        holds_ = on && srf_engine::hardware::e_stop_from(level.data) == srf_engine::hardware::EStop::HoldTorque;
        e_stop_ms_ = on ? std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count() : 0;
        if (pressed) QMetaObject::invokeMethod(this, [this] { forget_motion(); }, Qt::QueuedConnection);  // 풀 때가 아니라 걸릴 때: 바로 풀어도 남은 길을 잇지 않는다
      },
      srf_engine::QOS_SENSOR_DATA);
  send_timer_ = new QTimer(this);
  connect(send_timer_, &QTimer::timeout, this, &ManipulatorPlugin::send_target);
  send_timer_->start(50);
  refresh_timer_ = new QTimer(this);
  connect(refresh_timer_, &QTimer::timeout, this, &ManipulatorPlugin::refresh);
  refresh_timer_->start(100);
  active_ = true;
}

// E-STOP 이 걸렸다: 슬라이더로 가던 것과 보내던 것의 남은 단계를 잊는다. 풀어도 저절로 움직이지 않는다
void ManipulatorPlugin::forget_motion() {
  ++*stops_;
  moving_ = by_hand_ = false;
  target_ = output_;
}

void ManipulatorPlugin::shutdown() {
  if (!active_) {
    return;
  }
  active_ = false;
  e_stop_states_.cancel_and_wait();  // no node waits for it, and its callback uses this
  if (send_timer_ != nullptr) {
    send_timer_->stop();
  }
  if (refresh_timer_ != nullptr) {
    refresh_timer_->stop();
  }
  move_handle_.reset();
  if (move_client_) {
    move_client_->shutdown();
    move_client_.reset();
  }
  if (dock_ != nullptr) {
    dock_->deleteLater();
    dock_ = nullptr;
  }
}

// ★ 이 바뀌면 앞 로봇에게 하던 것을 잊는다: 늦은 답은 버리고, 손으로 움직이던 목표를 이 로봇에게 보내지 않는다
void ManipulatorPlugin::follow_robot() {
  if (const std::string robot = host_->model().focus_robot(); robot != robot_) {
    robot_ = robot, ++turn_, ++*stops_;  // 앞 로봇에게 보내던 것의 남은 단계도 그만둔다
    initialized_ = false;  // 이 로봇의 관절 값을 읽을 때까지 보내지 않는다: target_ · output_ 은 앞 로봇의 것이다
    busy_ = by_hand_ = moving_ = manual_mode_ = false;  // move_handle_ 은 쥐고 있는다: 앞 로봇이 가던 자세에도 팔 멈추기가 닿게
    move_error_.clear();
  }
}

// 작업 스레드에서 차례로: 가던 MoveIt 취소 → reset → 토크 → 컨트롤러 → 자세. 한 번에 하나 (끝날 때까지 다른 단추를 막는다) 라 순서가 바뀌지 않는다.
// 팔 멈추기만 언제나 되고, 누르면 남은 것은 하지 않는다. done 은 그 사이 멈추지도 · 다른 로봇을 보지도 않았을 때만
void ManipulatorPlugin::ask(Request request, std::function<void()> done) {
  struct Answer {
    std::optional<bool> torque, manual;
    MoveHandle pose;
    std::string reset, torque_error, manual_error, pose_error;
  };
  busy_ = true;
  move_error_.clear();
  show_buttons();
  const auto feedback = [this](const srf_manipulation::MoveGroupFeedback& now) {  // 받는 스레드에서 불린다
    QMetaObject::invokeMethod(dock_, [this, now] {
      set_status(QString("MoveIt %1 %2%").arg(QString::fromStdString(now.state)).arg(static_cast<int>(now.progress * 100.0)));
    }, Qt::QueuedConnection);
  };
  run_in_background(this, [&model = host_->model(), client = move_client_, handle = request.cancel ? move_handle_ : nullptr, stops = stops_, now = stops_->load(), request, feedback]() mutable {
    Answer answer;
    bool refused = false;  // 토크를 못 켰다: 움직이지 않는다
    const auto go_on = [&] { return *stops == now && !refused; };
    if (handle && handle->status() == srf_engine::GoalStatus::Accepted) (void)handle->cancel();
    const bool reset = !request.reset.empty() && go_on();
    if (reset) {
      answer.reset = model.node().call_service<srf_manipulation::ArmResetRequest, srf_manipulation::ArmResetResponse>("arm/reset", srf_manipulation::ArmResetRequest{request.reset}).message;
      const auto* closing = srf_engine::net::detail::call_stop();  // 구동기가 다시 켜지는 2 초. 그 사이 멈추거나 ★ 를 바꿔도 토크는 켠다: 팔을 늘어뜨린 채 두지 않는다
      for (int i = 0; i < 20 && !(closing != nullptr && *closing); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
      request.torque = true, answer.torque = false;
    }
    if (request.torque && (reset || go_on())) {
      try {
        const auto reply = model.node().call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("arm/set_torque", srf_engine::msgs::SetBoolRequest{*request.torque});
        refused = *request.torque && !reply.success;
        if (reply.success) answer.torque = request.torque;
        else answer.torque_error = srf_viz::tr(reply.message.c_str());
        if (refused) answer.torque = false;
      } catch (const std::exception& error) {
        answer.torque_error = srf_engine::i18n::local_message(error);
      }
    }
    if (request.manual && go_on()) {
      const std::vector<std::string> hand{"arm_command_controller"}, moveit{"joint_trajectory_controller"};
      if (model.switch_controller(*request.manual ? hand : moveit, *request.manual ? moveit : hand, 1, answer.manual_error)) answer.manual = request.manual, answer.manual_error.clear();
    }
    if (!request.pose.empty() && go_on()) {
      if (handle) (void)handle->result(1.0);  // 취소한 앞의 것이 끝난 다음에
      srf_manipulation::MoveGroupGoal goal;
      goal.preset = request.pose;
      try {
        answer.pose = client->send_goal(goal, feedback);
        if (!go_on()) (void)answer.pose->cancel();
      } catch (const std::exception& error) {  // move_group 이 없다 · 답이 없다
        answer.pose_error = srf_engine::i18n::local_message(error);
      }
    }
    return answer;
  }, [this, done = std::move(done), reset = !request.reset.empty(), turn = turn_, stops = stops_->load()](std::optional<Answer> answer, const std::string& error) {
    if (!active_) return;
    if (follow_robot(); turn != turn_) {
      if (answer && answer->pose && !move_handle_) move_handle_ = answer->pose;
      return;
    }
    busy_ = false;
    if (!answer) by_hand_ = false;
    if (answer && answer->torque) torque_on_ = *answer->torque;
    if (answer && answer->manual) manual_mode_ = *answer->manual;
    if (!torque_on_) moving_ = false;
    if (!torque_on_ && answer && !answer->torque_error.empty()) by_hand_ = false;  // 다시 묻지도, 토크 없이 목표를 보내지도 않는다
    if (answer && answer->pose) move_handle_ = answer->pose;
    if (stops == *stops_) {  // 멈춘 뒤에는 멈추기의 답만 보인다
      if (!answer && !reset) move_error_ = QObject::tr("srf-manipulation.common.moveit_failed").arg(QString::fromStdString(error));  // 가던 것을 취소하지 못했다: 그 다음도 하지 않았다
      else if (!answer) set_status(QObject::tr("srf-manipulation.manipulator.reset_ar_failed").arg(QString::fromStdString(error)));
      else if (!answer->pose_error.empty()) move_error_ = QObject::tr("srf-manipulation.common.moveit_failed").arg(QString::fromStdString(answer->pose_error));
      else if (!answer->torque_error.empty()) move_error_ = QObject::tr("srf-manipulation.manipulator.torque_not_changed").arg(QString::fromStdString(answer->torque_error));  // 다음에 누를 때까지 보인다
      else if (!answer->manual_error.empty()) set_status(QObject::tr("srf-manipulation.manipulator.controller_not_switched").arg(QString::fromStdString(answer->manual_error)));
      if (answer) reset_answer_ = QString::fromStdString(answer->reset), done();
    } else if (reset && answer && !answer->torque_error.empty()) {  // reset 뒤의 토크는 멈춰도 켠다: 못 켰으면 팔이 늘어져 있다
      move_error_ = QObject::tr("srf-manipulation.manipulator.torque_not_changed").arg(QString::fromStdString(answer->torque_error));
    }
    if (by_hand_ && !busy_) move_by_hand();  // 그 사이 슬라이더를 움직였다
    show_buttons();
  });
}

// 슬라이더: 팔을 손으로 움직일 채비 (MoveIt 취소 · 토크 · 컨트롤러) 가 되어 있으면 바로, 아니면 채비를 한 번 한 뒤에 가장 새 목표로
void ManipulatorPlugin::move_by_hand() {
  if (e_stop_on()) return forget_motion();
  if (!busy_ && torque_on_ && manual_mode_ && !(move_handle_ && move_handle_->status() == srf_engine::GoalStatus::Accepted)) {
    moving_ = true, by_hand_ = false;
    return;
  }
  by_hand_ = true;
  if (busy_) return;
  Request request{.cancel = true};
  if (!torque_on_) request.torque = true;
  if (!manual_mode_) request.manual = true;
  ask(request, [this] {  // 컨트롤러를 못 바꿔도 보낸다: controller_manager 없이 arm_joint_command 를 바로 받는 로봇이 있다
    if (by_hand_) moving_ = true;
    by_hand_ = false;
  });
}

void ManipulatorPlugin::show_buttons() {
  const bool stopped = e_stop_on(), on = torque_on_ && (!stopped || holds_), locked = stopped && (on || !holds_);  // 막는 것은 로봇이 한다. 여기서는 보이기만
  torque_->setEnabled(!busy_ && !locked);
  torque_->setToolTip(locked ? QObject::tr("srf-manipulation.manipulator.torque_refused") : QString());
  srf_viz::qt::say(torque_, on ? srf_viz::i18n::tr_later("srf-manipulation.manipulator.torque_on") : srf_viz::i18n::tr_later("srf-manipulation.manipulator.torque_off"));
  torque_->setStyleSheet(on ? "background:#1f6b43;" : "background:#7a2a2a;");
  reset_button_->setEnabled(!busy_);
  for (auto* button : pose_buttons_) button->setEnabled(!busy_);
}

void ManipulatorPlugin::load_poses() {
  const std::string robot = host_->model().focus_robot();
  if (robot != poses_robot_) {
    poses_robot_ = robot, poses_loaded_ = poses_asking_ = false, poses_retry_ = {};
    qDeleteAll(pose_buttons_);  // 앞 로봇의 자세를 남기지 않는다
    pose_buttons_.clear();
  }
  if (poses_loaded_ || poses_asking_ || std::chrono::steady_clock::now() < poses_retry_) return;
  poses_asking_ = true, poses_retry_ = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  namespace rcl = srf_engine::msgs::rcl_interfaces;
  run_in_background(this, [&node = host_->model().node()] {
    return node.call_service<rcl::GetParametersRequest, rcl::GetParametersResponse>("moveit_planner/get_parameters", rcl::GetParametersRequest{{"pose_names"}});
  }, [this, robot](std::optional<rcl::GetParametersResponse> response, const std::string&) {
    if (!active_ || robot != host_->model().focus_robot() || robot != poses_robot_ || poses_loaded_) return;
    poses_asking_ = false;
    if (!response) return;  // moveit_planner 가 아직 없다
    poses_loaded_ = true;
    if (response->values.empty()) return;
    for (const auto& pose : response->values.front().string_array_value) {
      const QString name = QString::fromStdString(pose);
      auto* button = new QPushButton(name.toUpper(), dock_);
      button->setToolTip(QObject::tr("srf-manipulation.manipulator.pose_moveit").arg(name));
      connect(button, &QPushButton::clicked, this, [this, pose] { run_pose_(pose); });
      buttons_->insertWidget(buttons_->count() - 1, button);
      pose_buttons_.push_back(button);
    }
  });
}

void ManipulatorPlugin::send_target() {
  if (host_ == nullptr) return;
  follow_robot();  // refresh() 보다 먼저 울릴 수 있다: 앞 로봇의 각도를 새 로봇에게 보내지 않는다
  if (!initialized_ || !moving_) return;
  constexpr double dt = 0.05;
  bool moved = false;
  for (int i = 0; i < 4; ++i) {
    double delta = target_[static_cast<std::size_t>(i)] - output_[static_cast<std::size_t>(i)];
    const double step = speed_value_ * dt;
    if (std::abs(delta) > step) {
      delta = std::copysign(step, delta);
    }
    if (std::abs(delta) > 1e-6) {
      output_[static_cast<std::size_t>(i)] += delta;
      moved = true;
    }
  }
  double gripper_delta = target_[4] - output_[4];
  const double gripper_step = 0.016 * dt;
  if (std::abs(gripper_delta) > gripper_step) {
    gripper_delta = std::copysign(gripper_step, gripper_delta);
  }
  if (std::abs(gripper_delta) > 1e-6) {
    output_[4] += gripper_delta;
    moved = true;
  }
  if (!moved) {
    output_ = target_;
    moving_ = false;
  }
  srf_engine::msgs::JointState command;
  for (int i = 0; i < 4; ++i) {
    command.name.push_back("joint" + std::to_string(i + 1));
    command.position.push_back(output_[static_cast<std::size_t>(i)]);
  }
  command.name.push_back("gripper_left_joint");
  command.position.push_back(output_[4]);
  host_->model().node().publish("arm_joint_command", command, srf_engine::QOS_DEFAULT);
}

void ManipulatorPlugin::set_slider_values(const std::array<double, 5>& positions) {
  if (sliders_[0] == nullptr || moving_ || by_hand_) {
    return;
  }
  for (int i = 0; i < 4; ++i) {
    if (sliders_[static_cast<std::size_t>(i)]->isSliderDown()) {
      return;
    }
  }
  if (gripper_ != nullptr && gripper_->isSliderDown()) {
    return;
  }
  target_ = positions;
  output_ = positions;
  updating_ = true;
  for (int i = 0; i < 4; ++i) {
    if (!std::isfinite(positions[static_cast<std::size_t>(i)])) {
      continue;
    }
    const int degrees =
        static_cast<int>(std::lround(positions[static_cast<std::size_t>(i)] * 180.0 / kPi));
    sliders_[static_cast<std::size_t>(i)]->setValue(degrees);
    value_labels_[static_cast<std::size_t>(i)]->setText(QString::number(degrees, 'f', 1) + "°");
  }
  if (gripper_ != nullptr && std::isfinite(positions[4])) {
    const int mm = static_cast<int>(std::lround(positions[4] * 1000.0));
    gripper_->setValue(mm);
    gripper_label_->setText(QString::number(mm, 'f', 1) + " mm");
  }
  updating_ = false;
}

void ManipulatorPlugin::set_status(const QString& text, bool routine) {
  if (status_ == nullptr || (routine && std::chrono::steady_clock::now() < note_until_)) {
    return;
  }
  status_->setText(text);
  status_->setToolTip(text);  // 잘린 전체 내용은 툴팁으로
}

bool ManipulatorPlugin::e_stop_on() const {  // 2 초 넘게 말이 없으면 (다른 로봇을 본다) 막지 않는다
  const std::int64_t at = e_stop_ms_;
  return at != 0 && std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count() - at < 2000;
}

void ManipulatorPlugin::refresh() {
  if (host_ == nullptr || status_ == nullptr) {
    return;
  }
  follow_robot();
  show_buttons();
  if (move_handle_ && move_handle_->status() != srf_engine::GoalStatus::Accepted) {
    if (const std::string why = srf_manipulation::move_failure(move_handle_->result(0.0)); !why.empty()) move_error_ = QObject::tr("srf-manipulation.common.moveit_failed").arg(QString::fromStdString(why));
    move_handle_.reset();
  }
  const auto states = host_->model().joint_states();
  if (!states) {
    set_status(move_error_.isEmpty() ? QObject::tr("srf-manipulation.manipulator.arm_no_joint_states") : move_error_, true);
    return;
  }
  load_poses();
  std::map<std::string, double> values;
  for (std::size_t i = 0; i < states->name.size() && i < states->position.size(); ++i) {
    values[states->name[i]] = states->position[i];
  }
  std::array<double, 5> positions{};
  positions.fill(std::numeric_limits<double>::quiet_NaN());
  for (int i = 0; i < 4; ++i) {
    const auto it = values.find("joint" + std::to_string(i + 1));
    if (it != values.end()) {
      positions[static_cast<std::size_t>(i)] = it->second;
    }
  }
  const auto gripper = values.find("gripper_left_joint");
  if (gripper != values.end()) {
    positions[4] = gripper->second;
  }
  if (!initialized_ && std::isfinite(positions[0])) {
    output_ = positions;
    target_ = positions;
    initialized_ = true;
  }
  set_slider_values(positions);
  QString text = QString("j1 %1°  j2 %2°  j3 %3°  j4 %4°  grip %5 mm")
                     .arg(std::isfinite(positions[0]) ? positions[0] * 180.0 / kPi : 0.0, 0, 'f', 0)
                     .arg(std::isfinite(positions[1]) ? positions[1] * 180.0 / kPi : 0.0, 0, 'f', 0)
                     .arg(std::isfinite(positions[2]) ? positions[2] * 180.0 / kPi : 0.0, 0, 'f', 0)
                     .arg(std::isfinite(positions[3]) ? positions[3] * 180.0 / kPi : 0.0, 0, 'f', 0)
                     .arg(std::isfinite(positions[4]) ? positions[4] * 1000.0 : 0.0, 0, 'f', 1);
  if (const auto collision = host_->model().collision_status()) {
    text += "  | " + QString::fromStdString(collision->data);
  }
  const QString errors = error_summary();
  if (!errors.isEmpty()) {
    text = "ARM ERR " + errors + "  |  " + text;
    status_->setStyleSheet("color:#ff7070;");
  } else {
    if (!move_error_.isEmpty()) text = move_error_ + "  |  " + text;
    status_->setStyleSheet(move_error_.isEmpty() ? "" : "color:#ff7070;");
  }
  set_status(text, true);
}

void ManipulatorPlugin::reset_arm() {
  if (host_ == nullptr || reset_target_ == nullptr || reset_button_ == nullptr) {
    return;
  }
  follow_robot();
  const QString target = reset_target_->currentText();
  moving_ = by_hand_ = false;
  ask({.cancel = true, .reset = target.toStdString()}, [this, target] {
    set_status(QObject::tr("srf-manipulation.manipulator.reset_ar_2").arg(target, reset_answer_));
    status_->setStyleSheet("color:#ffd166;");
  });
}

QString ManipulatorPlugin::error_summary() const {
  if (host_ == nullptr) {
    return {};
  }
  const auto status = host_->model().arm_status();
  if (!status) {
    return {};
  }
  const QString text = QString::fromStdString(status->data);
  const int start = text.indexOf("err=");
  if (start < 0) {
    return {};
  }
  const int end = text.indexOf(';', start);
  const QString list = text.mid(start + 4, end < 0 ? -1 : end - start - 4);
  const QStringList values = list.split(',');
  QStringList errors;
  for (int i = 0; i < values.size() && i < 5; ++i) {
    if (values[i] == "0" || values[i].isEmpty() || values[i] == "x") {
      continue;
    }
    const QString name = i == 4 ? QString("grip") : QString("j%1").arg(i + 1);
    errors << name + "=" + values[i];
  }
  return errors.join(" ");
}

}  // namespace srf_manipulation::viz
