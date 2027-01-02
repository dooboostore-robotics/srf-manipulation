#include "moveit_plugin.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <sstream>
#include <string>
#include <utility>

#include "core/moveit_text.hpp"
#include "srf_engine/math.hpp"
#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/move_failure.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/qos.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/background.hpp"
#include "srf_viz/qt/scene_view.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/translator.hpp"

namespace srf_manipulation::viz {

namespace {
double steady_seconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

std::map<std::string, std::string> parse_state_fields(const std::string& text) {
  std::map<std::string, std::string> fields;
  std::stringstream stream(text);
  std::string item;
  while (std::getline(stream, item, ';')) {
    const std::size_t equals = item.find('=');
    if (equals == std::string::npos) {
      continue;
    }
    fields[item.substr(0, equals)] = item.substr(equals + 1);
  }
  return fields;
}

bool parse_field_double(const std::map<std::string, std::string>& fields, const std::string& key, double& value) {
  const auto found = fields.find(key);
  if (found == fields.end()) {
    return false;
  }
  try {
    const double parsed = std::stod(found->second);
    if (!std::isfinite(parsed)) {
      return false;
    }
    value = parsed;
    return true;
  } catch (...) {
    return false;
  }
}

bool parse_field_int(const std::map<std::string, std::string>& fields, const std::string& key, int& value) {
  const auto found = fields.find(key);
  if (found == fields.end()) {
    return false;
  }
  try {
    value = std::stoi(found->second);
    return true;
  } catch (...) {
    return false;
  }
}

constexpr double kGripMm = 27.0;

bool same_pose(const srf_engine::msgs::Pose& a, const srf_engine::msgs::Pose& b) {
  const auto values = [](const srf_engine::msgs::Pose& p) { return std::array{p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w}; };
  return values(a) == values(b);
}

}  // namespace

void MoveItPlugin::initialize(srf_viz::qt::VizHost& host) {
  host.add_lang(SRF_MANIPULATION_LANG);
  host_ = &host;
  view_ = new srf_viz::qt::SceneView(host.model(), &host.window());
  view_->setObjectName("moveitView");
  view_->set_moveit_interactive(true);
  view_->set_camera_distance(1.25);
  view_->show_drawings_of(host.scene());  // 플래너가 피하는 것: 3D 지도 · 카메라 점
  for (const char* layer : {"map", "global_costmap", "local_costmap", "scan", "imu", "odom", "filtered",
                            "plan", "local_plan", "trail", "logs", "tf"}) {
    view_->set_enabled(layer, false);
  }
  host.add_tab(view_, "MoveIt");
  QObject::connect(view_, &srf_viz::qt::SceneView::moveit_target_dragged, view_,
                   [this](const srf_engine::msgs::Transform& target, bool turned) { on_target_dragged(target, turned); });
  QObject::connect(view_, &srf_viz::qt::SceneView::moveit_grip_dragged, view_,
                   [this](double open) { on_grip_dragged(open); });
  QObject::connect(view_, &srf_viz::qt::SceneView::moveit_drag_finished, view_,
                   [this] { on_drag_finished(); });
  QObject::connect(view_, &srf_viz::qt::SceneView::moveit_drag_cancelled, view_,
                   [this] { on_drag_cancelled(); });

  build_dock();
  register_codecs();  // move_action goals go to the robot over the peer network
  client_ = std::make_shared<MoveClient>(host.model().node().context(),
                                         MOVE_ACTION);
  preview_timer_ = new QTimer(&host.window());
  preview_timer_->setSingleShot(true);
  preview_timer_->setInterval(180);
  QObject::connect(preview_timer_, &QTimer::timeout, preview_timer_, [this] {
    if (dragging_) preview_again_ = true;  // the target is on its way: planned when it is let go, as in the web
    else send_goal(true);
  });
  scrub_timer_ = new QTimer(&host.window());
  scrub_timer_->setSingleShot(true);
  scrub_timer_->setInterval(60);
  QObject::connect(scrub_timer_, &QTimer::timeout, scrub_timer_,
                   [this] { send_scrub(scrub_index_); });
  refresh_timer_ = new QTimer(&host.window());
  QObject::connect(refresh_timer_, &QTimer::timeout, refresh_timer_, [this] { refresh(); });
  refresh_timer_->start(100);
  refresh();
}

void MoveItPlugin::shutdown() {
  if (refresh_timer_ != nullptr) {
    refresh_timer_->stop();
  }
  if (preview_timer_ != nullptr) {
    preview_timer_->stop();
  }
  if (scrub_timer_ != nullptr) {
    scrub_timer_->stop();
  }
  handle_.reset();
  if (client_) {
    client_->shutdown();
    client_.reset();
  }
}

void MoveItPlugin::build_dock() {
  dock_ = new QDockWidget("MoveIt", &host_->window());
  dock_->setObjectName("moveitDock");
  dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea | Qt::BottomDockWidgetArea);
  dock_->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable |
                            QDockWidget::DockWidgetClosable);
  auto* panel = new QWidget(dock_);
  auto* layout = new QVBoxLayout(panel);
  layout->setContentsMargins(8, 8, 8, 8);
  layout->setSpacing(6);

  auto* title = srf_viz::qt::say(new QLabel(panel), "srf-manipulation.moveit.tcp_target_base_link");
  title->setObjectName("Section");
  layout->addWidget(title);

  const auto make_spin = [&](double minimum, double maximum, double step, int decimals,
                             const QString& suffix) {
    auto* spin = new QDoubleSpinBox(panel);
    spin->setRange(minimum, maximum);
    spin->setSingleStep(step);
    spin->setDecimals(decimals);
    spin->setSuffix(suffix);
    spin->setKeyboardTracking(false);
    return spin;
  };
  x_ = make_spin(-2.0, 2.0, 0.005, 3, " m");
  y_ = make_spin(-2.0, 2.0, 0.005, 3, " m");
  z_ = make_spin(-1.0, 2.0, 0.005, 3, " m");
  pitch_ = make_spin(-90.0, 90.0, 1.0, 1, QString::fromUtf8("°"));
  roll_ = make_spin(-180.0, 180.0, 1.0, 1, QString::fromUtf8("°"));
  yaw_ = make_spin(-180.0, 180.0, 1.0, 1, QString::fromUtf8("°"));
  roll_->setObjectName("moveitRoll");
  yaw_->setObjectName("moveitYaw");
  pitch_->setObjectName("moveitPitch");
  pitch_tolerance_ = make_spin(0.0, 90.0, 1.0, 1, QString::fromUtf8("°"));
  srf_viz::qt::say(pitch_tolerance_, "srf-manipulation.moveit.may_tilt_this_much_from", "toolTip");
  gripper_ = make_spin(0.0, kGripMm, 0.5, 1, " mm");
  gripper_->setObjectName("moveitGrip");
  auto* grid = new QGridLayout();
  grid->addWidget(new QLabel("X", panel), 0, 0);
  grid->addWidget(x_, 0, 1);
  grid->addWidget(new QLabel("Y", panel), 0, 2);
  grid->addWidget(y_, 0, 3);
  grid->addWidget(new QLabel("Z", panel), 1, 0);
  grid->addWidget(z_, 1, 1);
  grid->addWidget(srf_viz::qt::say(new QLabel(panel), "srf-manipulation.moveit.pitch"), 1, 2);
  grid->addWidget(pitch_, 1, 3);
  grid->addWidget(srf_viz::qt::say(new QLabel(panel), "srf-manipulation.moveit.grip"), 2, 0);
  grid->addWidget(gripper_, 2, 1);
  cartesian_ = srf_viz::qt::say(new QCheckBox(panel), "srf-manipulation.moveit.straight_line_cartesian");
  cartesian_->setChecked(true);
  grid->addWidget(cartesian_, 2, 2, 1, 2);
  planner_ = new QComboBox(panel);
  planner_->setObjectName("moveitPlanner");
  planner_note_ = new QLabel(panel);
  planner_note_->setObjectName("moveitPlannerNote");
  planner_note_->setWordWrap(true);
  planner_note_->setStyleSheet("color:#7f899b;");
  srf_viz::qt::on_language(planner_, [this] { planners_retry_ = 0.0; });  // 설명은 목록과 함께 다시
  grid->addWidget(srf_viz::qt::say(new QLabel(panel), "srf-manipulation.moveit.planner"), 3, 0);
  grid->addWidget(planner_, 3, 1, 1, 3);
  grid->addWidget(planner_note_, 4, 0, 1, 4);
  grid->addWidget(srf_viz::qt::say(new QLabel(panel), "srf-manipulation.moveit.pitch_2"), 5, 0);
  grid->addWidget(pitch_tolerance_, 5, 1);
  layout->addLayout(grid);
  turn_box_ = new QWidget(panel);
  auto* turn_row = new QHBoxLayout(turn_box_);
  turn_row->setContentsMargins(0, 0, 0, 0);
  turn_row->addWidget(srf_viz::qt::say(new QLabel(turn_box_), "srf-manipulation.moveit.roll"));
  turn_row->addWidget(roll_, 1);
  turn_row->addWidget(srf_viz::qt::say(new QLabel(turn_box_), "srf-manipulation.moveit.yaw"));
  turn_row->addWidget(yaw_, 1);
  turn_box_->setVisible(false);
  layout->addWidget(turn_box_);
  auto* hint = srf_viz::qt::say(new QLabel(panel), "srf-manipulation.moveit.handle_in_the_tab");
  hint->setWordWrap(true);
  hint->setStyleSheet("color:#7f899b;");
  layout->addWidget(hint);

  auto* buttons = new QHBoxLayout();
  current_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-manipulation.moveit.current_pose");
  plan_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-manipulation.moveit.plan_motion");
  execute_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-manipulation.moveit.execute");
  cancel_button_ = srf_viz::qt::say(new QPushButton(panel), "srf-manipulation.moveit.cancel");
  for (auto* button : {current_button_, plan_button_, execute_button_,
                       cancel_button_}) {
    buttons->addWidget(button);
  }
  layout->addLayout(buttons);
  execute_button_->setEnabled(false);
  cancel_button_->setEnabled(false);

  look_ = new QWidget(panel);
  auto* look_row = new QHBoxLayout(look_);
  look_row->setContentsMargins(0, 0, 0, 0);
  auto* look_start = srf_viz::qt::say(new QPushButton(look_), "srf-manipulation.moveit.look_around_the_arm");
  srf_viz::qt::on_language(look_start, [look_start] { look_start->setToolTip(QObject::tr("srf-manipulation.moveit.the_arm_passes_places_it") + " (move_group/look_around)"); });
  auto* look_stop = srf_viz::qt::say(new QPushButton(look_), "srf-manipulation.common.stop");
  look_row->addWidget(look_start);
  look_row->addWidget(look_stop);
  look_->setVisible(false);
  layout->addWidget(look_);
  QObject::connect(look_start, &QPushButton::clicked, dock_, [this] {
    if (QMessageBox::question(dock_, QObject::tr("srf-manipulation.moveit.look_around_the_arm"), QObject::tr("srf-manipulation.moveit.the_arm_will_move_is")) == QMessageBox::Yes) look_around(true);
  });
  QObject::connect(look_stop, &QPushButton::clicked, dock_, [this] { look_around(false); });

  layout->addWidget(srf_viz::qt::say(new QLabel(panel), "srf-manipulation.moveit.trajectory"));
  scrub_ = new QSlider(Qt::Horizontal, panel);
  scrub_->setRange(0, 0);
  layout->addWidget(scrub_);
  current_label_ = srf_viz::qt::say(new QLabel(panel), "srf-manipulation.moveit.now_waiting_for_joint_states");
  current_label_->setWordWrap(true);
  status_label_ = srf_viz::qt::say(new QLabel(panel), "srf-manipulation.moveit.moveit_waiting_for_robot_description");
  status_label_->setWordWrap(true);
  status_label_->setMinimumHeight(44);
  layout->addWidget(current_label_);
  layout->addWidget(status_label_);
  layout->addStretch(1);

  const auto target_changed = [this] {
    if (updating_) {
      return;
    }
    publish_target(true);
  };
  for (auto* spin : {x_, y_, z_, roll_, pitch_, yaw_, pitch_tolerance_, gripper_}) {
    QObject::connect(spin, qOverload<double>(&QDoubleSpinBox::valueChanged), dock_,
            [target_changed](double) { target_changed(); });
  }
  QObject::connect(cartesian_, &QCheckBox::toggled, dock_, [target_changed](bool) { target_changed(); });
  QObject::connect(planner_, qOverload<int>(&QComboBox::activated), dock_, [this](int) { set_planner(planner_->currentData().toString().toStdString()); });
  QObject::connect(current_button_, &QPushButton::clicked, dock_, [this] { set_target_from_current(); });
  QObject::connect(plan_button_, &QPushButton::clicked, dock_, [this] { plan(); });
  QObject::connect(execute_button_, &QPushButton::clicked, dock_, [this] { execute(); });
  QObject::connect(cancel_button_, &QPushButton::clicked, dock_, [this] { stop(); });
  QObject::connect(scrub_, &QSlider::valueChanged, dock_, [this](int index) {
    if (executing_ || updating_) {
      return;
    }
    scrub_index_ = index;
    if (scrub_timer_ != nullptr) {
      scrub_timer_->start();
    } else {
      send_scrub(index);
    }
  });

  dock_->setWidget(panel);
  host_->add_dock(dock_, Qt::RightDockWidgetArea);
  
}

void MoveItPlugin::publish_target(bool preview) {
  (void)preview;
  if (updating_ || x_ == nullptr || client_ == nullptr) {
    return;
  }
  if (sending_ || (handle_ && handle_->status() == srf_engine::GoalStatus::Accepted)) {
    preview_again_ = true;  // 이전 plan/execute가 끝난 뒤 다음 preview를 보낸다 (refresh)
    return;
  }
  if (preview_timer_ != nullptr) {
    preview_timer_->start();
  } else {
    send_goal(true);
  }
}

void MoveItPlugin::send_goal(bool plan_only, const std::string& preset) {
  if (host_ == nullptr || client_ == nullptr || x_ == nullptr) {
    return;
  }
  follow_robot();
  if (sending_ || (handle_ && handle_->status() == srf_engine::GoalStatus::Accepted)) {
    if (status_label_ != nullptr) {
      srf_viz::qt::say(status_label_, "srf-manipulation.moveit.moveit_the_last_goal_is");
    }
    return;
  }
  if (preset.empty() && !target_initialized_) {  // 아직 이 팔의 자리를 모른다
    if (status_label_ != nullptr) srf_viz::qt::say(status_label_, "srf-manipulation.moveit.now_waiting_for_the_tcp");
    return;
  }
  move_error_.clear();
  MoveGroupGoal goal;
  goal.plan_only = plan_only;
  goal.cartesian = cartesian_ != nullptr ? cartesian_->isChecked() : true;
  goal.grip = gripper_ != nullptr ? gripper_->value() / 1000.0 : -1.0;
  goal.preset = preset;
  goal.goal_orientation_tolerance = pitch_tolerance_->value() * 3.14159265358979323846 / 180.0;
  if (preset.empty()) {
    goal.target_pose.header = srf_engine::msgs::Header{host_->model().node().now(), frame_};
    goal.target_pose.pose.position = {x_->value(), y_->value(), z_->value()};
    goal.target_pose.pose.orientation = target_orientation();
  }
  sending_ = true, preview_again_ = false;
  if (status_label_ != nullptr) {
    srf_viz::qt::say(status_label_, plan_only ? srf_viz::i18n::tr_later("srf-manipulation.moveit.planning") : srf_viz::i18n::tr_later("srf-manipulation.moveit.executing"));
  }
  const auto feedback = [this](const MoveGroupFeedback& now) {  // 받는 스레드에서 불린다
    QMetaObject::invokeMethod(dock_, [this, now] {
      status_label_->setText(QString("MoveIt: %1 %2%").arg(QString::fromStdString(now.state)).arg(static_cast<int>(now.progress * 100.0)));
    }, Qt::QueuedConnection);
  };
  srf_viz::qt::run_in_background(dock_, [client = client_, goal, feedback] { return client->send_goal(goal, feedback); },
                                 [this, plan_only, turn = turn_, stops = stops_](std::optional<MoveHandle> sent, const std::string& error) {
    if (sent && stops != stops_) cancel(*sent);  // 보내는 사이에 [취소] 를 눌렀다
    if (follow_robot(); turn != turn_) {
      if (!sent || plan_only) return;  // 앞 로봇이 움직인다: [취소] 가 닿게 쥐고 있는다. 벌써 이 로봇에게도 보냈으면 둘을 쥘 수 없으니 앞의 것을 취소한다
      if (!handle_ && !sending_) handle_ = *sent;
      else cancel(*sent);
      return;
    }
    sending_ = false;
    if (sent) {
      handle_ = *sent;
    } else {  // move_group 이 없다 · 답이 없다
      move_error_ = QObject::tr("srf-manipulation.common.moveit_failed").arg(QString::fromStdString(error));
      status_label_->setText(move_error_);
    }
  });
}

void MoveItPlugin::send_scrub(int index) {
  if (host_ == nullptr) {
    return;
  }
  follow_robot();
  if (std::exchange(scrubbing_, true)) {  // 앞의 답이 온 뒤 가장 새것으로
    scrub_again_ = true;
    return;
  }
  srf_viz::qt::run_in_background(dock_, [&node = host_->model().node(), index] {
    return node.call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>("move_group/scrub", srf_engine::msgs::String{std::to_string(index)}).data;
  }, [this, turn = turn_](std::optional<bool> moved, const std::string& error) {
    if (follow_robot(); turn != turn_) return;
    scrubbing_ = false;
    if (!moved) {
      status_label_->setText(QObject::tr("srf-manipulation.moveit.the_preview_did_not_move_2").arg(QString::fromStdString(error)));
    } else if (!*moved) {
      srf_viz::qt::say(status_label_, "srf-manipulation.moveit.the_preview_did_not_move");
    }
    if (std::exchange(scrub_again_, false)) send_scrub(scrub_index_);
  });
}

void MoveItPlugin::follow_robot() {
  if (const std::string robot = host_->model().focus_robot(); robot != robot_) {
    robot_ = robot, ++turn_;
    sending_ = preview_again_ = scrubbing_ = scrub_again_ = world_loaded_ = false;
    view_->let_go(), dragging_ = holding_ = false;
    target_initialized_ = false;  // 앞 팔에게 적은 목표를 이 팔에게 보내지 않는다: 이 팔의 지금 자리로 다시 채운다
    forget_planners();
    planner_->setEnabled(false);  // 읽을 때까지: 앞 로봇의 것을 이 로봇에게 고르지 않게
  }
}

// ★ 로봇의 플래너 목록과 지금 것 (3 초마다: 다른 화면에서 바꾼 것도 보인다), 3D 지도를 읽는지 (read_esdf_world, 한 번)
void MoveItPlugin::load_planners() {
  if (planners_asking_ || steady_seconds() < planners_retry_) return;
  planners_asking_ = true, planners_retry_ = steady_seconds() + 3.0;
  using Answer = std::pair<decltype(planner_choice(std::string())), std::optional<bool>>;
  srf_viz::qt::run_in_background(dock_, [&node = host_->model().node(), ask_world = !world_loaded_] {
    Answer answer{planner_choice(node.call_service<srf_engine::msgs::String, srf_engine::msgs::String>("moveit_planner/list_plugins", {}).data), std::nullopt};
    if (ask_world) try {
      namespace rcl = srf_engine::msgs::rcl_interfaces;
      const auto world = node.call_service<rcl::GetParametersRequest, rcl::GetParametersResponse>(
          "moveit_planner/get_parameters", rcl::GetParametersRequest{{"read_esdf_world"}});
      answer.second = !world.values.empty() && world.values.front().bool_value;
    } catch (const std::exception&) {  // 플래너 칸은 그대로 두고 3 초 뒤 다시
    }
    return answer;
  }, [this, turn = planners_turn_](std::optional<Answer> answer, const std::string& error) {
    if (follow_robot(); turn != planners_turn_) return;
    planners_asking_ = false;
    if (!answer) {  // moveit_planner 가 아직 없다
      planner_->setEnabled(false);
      planner_note_->setText(QString::fromStdString(srf_viz::i18n::text("srf-manipulation.moveit.cannot_read", error.c_str())));
      return;
    }
    const auto& choice = answer->first;
    QStringList types;
    for (const auto& type : choice.types) types << QString::fromStdString(type);
    QStringList shown;
    for (int i = 0; i < planner_->count(); ++i) shown << planner_->itemData(i).toString();
    if (types != shown) {  // 같은 목록이면 그대로 둔다 (펼쳐 둔 칸이 닫힌다)
      planner_->clear();
      for (const auto& type : choice.types) planner_->addItem(QString::fromStdString(planner_name(type)), QString::fromStdString(type));
    }
    planner_->setCurrentIndex(planner_->findData(QString::fromStdString(choice.current)));
    planner_->setEnabled(!choice.types.empty());
    planner_note_->setText(choice.description.empty() ? QString() : QObject::tr(choice.description.c_str()));
    if (answer->second) look_->setVisible(*answer->second), world_loaded_ = true;
  });
}

// 고른 것으로 앱의 플래너를 바꾼다 (moveit_planner/set_plugin): 플래너를 안 적은 모든 목표가 이것을 쓴다. 플러그인은 로봇마다 다르니 기준 ★ 에게만
void MoveItPlugin::set_planner(const std::string& type) {
  follow_robot();
  forget_planners();
  planners_asking_ = true;  // 바꾸는 동안은 묻지 않는다: 앞의 것으로 되돌아가 보이지 않게
  planner_->setEnabled(false);
  srf_viz::qt::run_in_background(dock_, [&node = host_->model().node(), type] {
    return switch_error(node.call_service<srf_engine::msgs::String, srf_engine::msgs::String>("moveit_planner/set_plugin", {type}).data);
  }, [this, turn = planners_turn_](std::optional<std::string> refused, const std::string& failure) {
    if (follow_robot(); turn != planners_turn_) return;
    if (const std::string error = refused.value_or(failure); error.empty()) {
      publish_target(true);
    } else {
      move_error_ = QString::fromStdString(srf_viz::i18n::text("srf-manipulation.moveit.not_switched", error.c_str()));
      status_label_->setText(move_error_);
    }
    forget_planners();
  });
}

void MoveItPlugin::look_around(bool on) {
  srf_viz::qt::run_in_background(dock_, [&node = host_->model().node(), on] {
    return node.call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>("move_group/look_around", srf_engine::msgs::SetBoolRequest{on}).message;
  }, [this](std::optional<std::string> answer, const std::string& error) {
    status_label_->setText(QObject::tr("srf-manipulation.moveit.look_around_the_arm") + ": " + QString::fromStdString(answer.value_or(error)));
  });
}

void MoveItPlugin::update_preview() {
  if (host_ == nullptr) {
    return;
  }
  const auto arm = host_->model().moveit_arm();
  const auto path = host_->model().moveit_path();
  const auto target = host_->model().moveit_target_pose();
  if (!arm && !target) {
    host_->scene().clear_arm_preview();
    if (view_ != nullptr) {
      view_->clear_arm_preview();
    }
    return;
  }
  srf_viz::qt::ArmPreview preview;
  preview.active = true;
  if (arm && !arm->poses.empty()) {
    preview.links.reserve(arm->poses.size());
    for (const auto& pose : arm->poses) {
      preview.links.push_back(srf_engine::msgs::Transform{{pose.pose.position.x, pose.pose.position.y, pose.pose.position.z},
                                              pose.pose.orientation});
    }
    const auto& last = arm->poses.back().pose.position;
    preview.tcp = {last.x, last.y, last.z};
  }
  if (path && !path->poses.empty()) {
    preview.tcp_path.reserve(path->poses.size());
    for (const auto& pose : path->poses) {
      preview.tcp_path.push_back({pose.pose.position.x, pose.pose.position.y, pose.pose.position.z});
    }
  }
  if (target) {
    preview.target = srf_engine::msgs::Transform{{target->pose.position.x, target->pose.position.y, target->pose.position.z},
                                     target->pose.orientation};
  }
  if (const auto state = host_->model().moveit_state()) {  // touch=x,y,z,qx,qy,qz,qw,dx,dy,dz[|…] (base_link)
    std::istringstream boxes(parse_state_fields(state->data)["touch"]);
    for (std::string box; std::getline(boxes, box, '|');) {
      std::array<double, 10> v{};
      std::istringstream numbers(box);
      std::size_t n = 0;
      for (std::string item; n < v.size() && std::getline(numbers, item, ',') && parse_field_double({{"v", item}}, "v", v[n]);) ++n;
      if (n == v.size()) preview.touch_boxes.push_back({srf_engine::msgs::Transform{{v[0], v[1], v[2]}, {v[3], v[4], v[5], v[6]}}, {v[7], v[8], v[9]}});
    }
  }
  if (holding_ && target && !same_pose(target->pose, before_drop_)) holding_ = false;
  if ((dragging_ || holding_) && x_ != nullptr) {
    preview.target = srf_engine::msgs::Transform{{x_->value(), y_->value(), z_->value()}, target_orientation()};
  }
  preview.target_label = QObject::tr("srf-manipulation.moveit.tcp_target");
  if (!free_) preview.turns = {false, true, false};  // an arm of 4 joints only chooses its pitch
  if (gripper_ != nullptr) preview.grip = srf_viz::qt::TipHandle::Grip{gripper_->value() / 1000.0, kGripMm / 1000.0, QString::fromStdString(srf_viz::i18n::text("srf-manipulation.moveit.grip_mm", QString::number(gripper_->value(), 'f', 1).toUtf8().constData()))};
  host_->scene().set_arm_preview(preview);
  if (view_ != nullptr) {
    view_->set_arm_preview(std::move(preview));
  }
}

void MoveItPlugin::show_arm(const MoveitState& state) {
  frame_ = state.frame;
  if (free_ == state.rpy.has_value()) return;
  free_ = state.rpy.has_value();
  turn_box_->setVisible(free_);
}

void MoveItPlugin::set_target(const MoveitState& state) {
  updating_ = true;
  x_->setValue((*state.tcp)[0]);
  y_->setValue((*state.tcp)[1]);
  z_->setValue((*state.tcp)[2]);
  pitch_->setValue(state.pitch);
  if (state.rpy) roll_->setValue((*state.rpy)[0]), yaw_->setValue((*state.rpy)[2]);
  if (std::isfinite(state.grip_mm)) gripper_->setValue(state.grip_mm);
  updating_ = false;
}

// 관절이 4 개인 팔의 좌우 방향은 자리가 정한다
double MoveItPlugin::arm_yaw() const { return std::atan2(y_->value(), x_->value() + 0.08); }

srf_engine::msgs::Quaternion MoveItPlugin::target_orientation() const {
  const double yaw = free_ ? yaw_->value() * kPi / 180.0 : arm_yaw();
  return srf_engine::math::from_rpy(free_ ? roll_->value() * kPi / 180.0 : 0.0, pitch_->value() * kPi / 180.0, yaw);
}

void MoveItPlugin::set_target_from_current() {
  const auto state = host_->model().moveit_state();
  if (!state) {
    if (status_label_ != nullptr) {
      srf_viz::qt::say(status_label_, "srf-manipulation.moveit.waiting_for_moveit_state_is");
    }
    return;
  }
  if (executing_) {
    return;
  }
  const MoveitState now = parse_state(state->data);
  if (!now.tcp || !std::isfinite((*now.tcp)[0])) {
    return;
  }
  show_arm(now);
  set_target(now);
  target_initialized_ = true;
  if (host_ != nullptr) {
    host_->show_tab(view_);
  }
  publish_target(true);
}

void MoveItPlugin::plan() {
  if (executing_) {
    return;
  }
  if (host_ != nullptr) {
    host_->show_tab(view_);
  }
  send_goal(true);
}

void MoveItPlugin::execute() {
  if (executing_) {
    return;
  }
  if (host_ != nullptr) {
    host_->show_tab(view_);
  }
  send_goal(false);
}

void MoveItPlugin::stop() {
  ++stops_, preview_again_ = false;
  if (status_label_ != nullptr) {
    srf_viz::qt::say(status_label_, "srf-manipulation.moveit.cancelling");
  }
  if (handle_) cancel(handle_);
}

void MoveItPlugin::cancel(MoveHandle handle) {
  srf_viz::qt::run_in_background(dock_, [client = client_, handle] { return handle->cancel(); }, [this](std::optional<bool> answer, const std::string& error) {
    if (answer) return;  // 끝난 것은 상태로 온다
    move_error_ = QObject::tr("srf-manipulation.common.moveit_failed").arg(QString::fromStdString(error));
    status_label_->setText(move_error_);
  });
}

void MoveItPlugin::on_target_dragged(const srf_engine::msgs::Transform& target, bool turned) {
  if (updating_ || executing_ || x_ == nullptr) {
    return;
  }
  const bool turn = dragging_ ? turned : pitch_tolerance_->value() == 0.0;  // taken hold of: as it is seen, but with a tolerance the App shows the pitch it chose and not the one that was asked for
  begin_drag();
  updating_ = true;
  x_->setValue(target.translation.x);
  y_->setValue(target.translation.y);
  z_->setValue(target.translation.z);
  if (!turn) {
  } else if (free_) {
    const srf_engine::math::Rpy now = srf_engine::math::to_rpy(target.rotation);
    roll_->setValue(now.roll * 180.0 / kPi);
    pitch_->setValue(now.pitch * 180.0 / kPi);
    yaw_->setValue(now.yaw * 180.0 / kPi);
  } else {  // it has no roll and its yaw is where it points: only the pitch counts, also past straight down
    const srf_engine::msgs::Vector3 ahead = srf_engine::math::rotate(target.rotation, {1.0, 0.0, 0.0});
    pitch_->setValue(std::atan2(-ahead.z, ahead.x * std::cos(arm_yaw()) + ahead.y * std::sin(arm_yaw())) * 180.0 / kPi);  // the box keeps it within ±90
  }
  updating_ = false;
}

void MoveItPlugin::on_grip_dragged(double open) {
  if (updating_ || executing_ || gripper_ == nullptr) {
    return;
  }
  begin_drag();
  updating_ = true;
  gripper_->setValue(open * 1000.0);
  updating_ = false;
}

void MoveItPlugin::begin_drag() {
  if (std::exchange(dragging_, true)) return;
  before_drag_ = {x_->value(), y_->value(), z_->value(), roll_->value(), pitch_->value(), yaw_->value(), gripper_->value()};
}

// 끌기를 그만뒀다: 칸의 값은 끌기 전으로, 계획은 청하지 않는다
void MoveItPlugin::on_drag_cancelled() {
  if (!std::exchange(dragging_, false)) return;
  updating_ = true;
  const std::array boxes{x_, y_, z_, roll_, pitch_, yaw_, gripper_};
  for (std::size_t i = 0; i < boxes.size(); ++i) boxes[i]->setValue(before_drag_[i]);
  updating_ = false;
}

void MoveItPlugin::on_drag_finished() {
  if (dragging_) {
    const auto target = host_->model().moveit_target_pose();
    holding_ = true, before_drop_ = target ? target->pose : srf_engine::msgs::Pose{};
  }
  dragging_ = false;
  if (!updating_) {
    publish_target(true);
  }
}


void MoveItPlugin::refresh() {
  if (dock_ == nullptr || current_label_ == nullptr) {
    return;
  }
  follow_robot();
  if (handle_ && handle_->status() != srf_engine::GoalStatus::Accepted) {
    if (const std::string why = move_failure(handle_->result(0.0)); !why.empty()) {
      move_error_ = QObject::tr("srf-manipulation.common.moveit_failed").arg(QString::fromStdString(why));
      if (status_label_ != nullptr) status_label_->setText(move_error_);
    }
    handle_.reset();
  }
  if (!dragging_ && !sending_ && !handle_ && std::exchange(preview_again_, false)) publish_target(true);
  const auto state_message = host_->model().moveit_state();
  if (!state_message) {
    srf_viz::qt::say(current_label_, "srf-manipulation.moveit.now_waiting_for_the_move");
    return;
  }
  load_planners();
  const auto fields = parse_state_fields(state_message->data);
  const MoveitState now = parse_state(state_message->data);
  show_arm(now);
  if (now.tcp && std::isfinite((*now.tcp)[0])) {
    current_label_->setText(QObject::tr("srf-manipulation.moveit.now_tcp_x_y_z")
                                       .arg((*now.tcp)[0], 0, 'f', 3)
                                       .arg((*now.tcp)[1], 0, 'f', 3)
                                       .arg((*now.tcp)[2], 0, 'f', 3)
                                       .arg(now.pitch, 0, 'f', 1)
                                       .arg(now.grip_mm, 0, 'f', 1) +
                            (now.rpy ? QString("  %1 %2°  %3 %4°").arg(QObject::tr("srf-manipulation.moveit.roll")).arg((*now.rpy)[0], 0, 'f', 1).arg(QObject::tr("srf-manipulation.moveit.yaw")).arg((*now.rpy)[2], 0, 'f', 1) : QString()));
    if (!target_initialized_ && !executing_) {
      set_target(now);
      target_initialized_ = true;
      publish_target(true);
    }
  } else {
    srf_viz::qt::say(current_label_, "srf-manipulation.moveit.now_waiting_for_the_tcp");
  }

  int points = 0;
  int index = 0;
  int executing = 0;
  int has_plan = 0;
  int error = 0;
  (void)parse_field_int(fields, "points", points);
  (void)parse_field_int(fields, "index", index);
  (void)parse_field_int(fields, "executing", executing);
  (void)parse_field_int(fields, "has_plan", has_plan);
  (void)parse_field_int(fields, "err", error);
  executing_ = executing != 0;
  has_plan_ = has_plan != 0 && points > 0;
  points_ = points;
  if (view_ != nullptr) {
    view_->set_moveit_interactive(!executing_);
  }

  if (scrub_ != nullptr) {
    const QSignalBlocker blocker(scrub_);
    const int last = std::max(0, points - 1);
    if (scrub_->maximum() != last) {
      scrub_->setRange(0, last);
    }
    if (!scrub_->isSliderDown()) {
      scrub_->setValue(std::clamp(index, 0, last));
    }
    scrub_->setEnabled(!executing_ && has_plan_);
  }
  if (plan_button_ != nullptr) {
    plan_button_->setEnabled(!executing_);
    current_button_->setEnabled(!executing_);
    execute_button_->setEnabled(!executing_ && has_plan_);
    cancel_button_->setEnabled(executing_);
    for (auto* spin : {x_, y_, z_, roll_, pitch_, yaw_, gripper_}) {
      spin->setEnabled(!executing_);
    }
    cartesian_->setEnabled(!executing_);
  }
  if (status_label_ != nullptr) {
    if (!move_error_.isEmpty()) {
      status_label_->setText(move_error_);
    } else if (const auto status = host_->model().moveit_status(); status && !status->data.empty()) {
      status_label_->setText(QString::fromStdString(srf_viz::i18n::received(status->data)));
    }
    status_label_->setStyleSheet(error != 0 || !move_error_.isEmpty() ? "color:#ff7070;" : "");
  }
  update_preview();
}

}  // namespace srf_manipulation::viz
