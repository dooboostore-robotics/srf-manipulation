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

#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/move_failure.hpp"
#include "srf_manipulation/stop_arm.hpp"
#include "srf_engine/msgs.hpp"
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

  const auto set_torque_button = [this] {
    srf_viz::qt::say(torque_, torque_on_ ? srf_viz::i18n::tr_later("srf-manipulation.manipulator.torque_on") : srf_viz::i18n::tr_later("srf-manipulation.manipulator.torque_off"));
    torque_->setStyleSheet(torque_on_ ? "background:#1f6b43;" : "background:#7a2a2a;");
  };
  const auto apply_torque = [this, set_torque_button](bool on) {
    torque_on_ = on;
    QString refused;
    try {
      const auto reply = host_->model().node().call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
          "arm/set_torque", srf_engine::msgs::SetBoolRequest{torque_on_});
      if (!on && !reply.success) torque_on_ = true, refused = QObject::tr(reply.message.c_str());
    } catch (const std::exception& error) {
      refused = QString::fromStdString(srf_engine::i18n::local_message(error));
    }
    if (!torque_on_) moving_ = false;
    move_error_ = refused.isEmpty() ? QString() : QObject::tr("srf-manipulation.manipulator.torque_not_changed").arg(refused);  // 다음에 누를 때까지 보인다
    set_torque_button();
  };
  connect(torque_, &QPushButton::clicked, this, [this, apply_torque] {
    apply_torque(!torque_on_);
    if (!move_error_.isEmpty()) return;
    set_status(torque_on_ ? QObject::tr("srf-manipulation.manipulator.torque_on") : QObject::tr("srf-manipulation.manipulator.torque_off_the_arm_moves"));
  });
  set_torque_button();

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
    connect(slider, &QSlider::valueChanged, this, [this, i, value, apply_torque](int degrees) {
      value->setText(QString::number(degrees, 'f', 1) + "°");
      if (updating_) {
        return;
      }
      cancel_moveit_if_executing();
      if (!torque_on_) {
        apply_torque(true);
      }
      set_manual_mode(true);
      target_[static_cast<std::size_t>(i)] = static_cast<double>(degrees) * kPi / 180.0;
      moving_ = true;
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
  connect(gripper_, &QSlider::valueChanged, this, [this, apply_torque](int mm) {
    gripper_label_->setText(QString::number(mm, 'f', 1) + " mm");
    if (updating_) {
      return;
    }
    cancel_moveit_if_executing();
    if (!torque_on_) {
      apply_torque(true);
    }
    set_manual_mode(true);
    target_[4] = static_cast<double>(mm) / 1000.0;
    moving_ = true;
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

  run_pose_ = [this, apply_torque](const std::string& pose) {
    cancel_moveit_if_executing();
    apply_torque(true);
    moving_ = false;  // 실제 이동은 MoveIt 이 한다 (슬라이더는 joint_states 를 따라간다)
    set_manual_mode(false);
    set_status(QObject::tr("srf-manipulation.manipulator.moveit").arg(QString::fromStdString(pose)));
    send_move_preset(pose);
  };
  connect(stop, &QPushButton::clicked, this, [this] {
    moving_ = false;
    run_in_background(this, [&context = host_->model().node().context(), client = move_client_, handle = move_handle_] {
      const auto response = srf_manipulation::stop_arm(context);
      if (handle && handle->status() == srf_engine::GoalStatus::Accepted) (void)handle->cancel();
      return response;
    }, [this, robot = host_->model().focus_robot()](std::optional<srf_engine::msgs::TriggerResponse> response, const std::string& error) {
      if (!active_ || robot != host_->model().focus_robot()) return;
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
  e_stop_states_ = host.model().node().subscribe<srf_engine::msgs::Bool>(
      "hardware/e_stop",
      [this, model = &host.model()](const srf_engine::msgs::Bool& state) {  // 0.5 초마다 온다
        if (model->from_focus()) e_stop_ms_ = state.data ? std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count() : 0;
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

void ManipulatorPlugin::shutdown() {
  if (!active_) {
    return;
  }
  active_ = false;
  e_stop_states_.cancel();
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

void ManipulatorPlugin::cancel_moveit_if_executing() {
  if (host_ == nullptr) {
    return;
  }
  if (move_handle_ && move_handle_->status() == srf_engine::GoalStatus::Accepted) {
    (void)move_handle_->cancel();
  }
}

void ManipulatorPlugin::set_manual_mode(bool manual) {
  if (host_ == nullptr || manual_mode_ == manual) {
    return;
  }
  std::string error;
  const bool ok =
      manual ? host_->model().switch_controller({"arm_command_controller"},
                                                {"joint_trajectory_controller"}, 1, error)
             : host_->model().switch_controller({"joint_trajectory_controller"},
                                                {"arm_command_controller"}, 1, error);
  if (!ok) {
    set_status(QObject::tr("srf-manipulation.manipulator.controller_not_switched").arg(QString::fromStdString(error)));
    return;
  }
  manual_mode_ = manual;
}

void ManipulatorPlugin::send_move_preset(const std::string& preset) {
  if (host_ == nullptr || move_client_ == nullptr) {
    return;
  }
  if (move_handle_ && move_handle_->status() == srf_engine::GoalStatus::Accepted) {
    return;
  }
  srf_manipulation::MoveGroupGoal goal;
  goal.preset = preset;
  goal.cartesian = false;
  goal.plan_only = false;
  move_error_.clear();
  try {
    move_handle_ = move_client_->send_goal(
        goal, [this](const srf_manipulation::MoveGroupFeedback& feedback) {
          set_status(QString("MoveIt %1 %2%")
                         .arg(QString::fromStdString(feedback.state))
                         .arg(static_cast<int>(feedback.progress * 100.0)));
        });
  } catch (const std::exception& error) {  // move_group 이 없다 · 답이 없다
    move_error_ = QObject::tr("srf-manipulation.common.moveit_failed").arg(QString::fromStdString(srf_engine::i18n::local_message(error)));
  }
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
  if (host_ == nullptr || !initialized_ || !moving_) {
    return;
  }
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
  if (sliders_[0] == nullptr || moving_) {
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
  torque_->setEnabled(!(torque_on_ && e_stop_on()));  // 막는 것은 로봇이 한다. 여기서는 보이기만
  torque_->setToolTip(torque_->isEnabled() ? QString() : QObject::tr("srf-manipulation.manipulator.torque_stays_on"));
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
  const QString target = reset_target_->currentText();
  cancel_moveit_if_executing();
  moving_ = false;
  try {
    const auto response = host_->model().node().call_service<srf_manipulation::ArmResetRequest,
                                                             srf_manipulation::ArmResetResponse>(
        "arm/reset", srf_manipulation::ArmResetRequest{target.toStdString()});
    set_status(QObject::tr("srf-manipulation.manipulator.reset_ar_2")
                   .arg(target, QString::fromStdString(response.message)));
  } catch (const std::exception& error) {
    set_status(QObject::tr("srf-manipulation.manipulator.reset_ar_failed").arg(QString::fromStdString(srf_engine::i18n::local_message(error))));
    if (reset_button_ != nullptr) {
      reset_button_->setEnabled(true);
    }
    return;
  }
  status_->setStyleSheet("color:#ffd166;");
  reset_button_->setEnabled(false);
  QTimer::singleShot(2000, this, [this] {
    if (reset_button_ != nullptr) {
      reset_button_->setEnabled(true);
    }
    if (host_ != nullptr) {
      torque_on_ = true;
      try {
        host_->model().node().call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
            "arm/set_torque", srf_engine::msgs::SetBoolRequest{true});
      } catch (const std::exception&) {
      }
      if (torque_ != nullptr) {
        srf_viz::qt::say(torque_, "srf-manipulation.manipulator.torque_on");
        torque_->setStyleSheet("background:#1f6b43;");
      }
    }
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
