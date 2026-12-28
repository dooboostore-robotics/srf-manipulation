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

}  // namespace

void MoveItPlugin::initialize(srf_viz::qt::VizHost& host) {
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
                   [this](double x, double y, double z) { on_target_dragged(x, y, z); });
  QObject::connect(view_, &srf_viz::qt::SceneView::moveit_pitch_dragged, view_,
                   [this](double degrees) { on_pitch_dragged(degrees); });
  QObject::connect(view_, &srf_viz::qt::SceneView::moveit_drag_finished, view_,
                   [this] { on_drag_finished(); });

  build_dock();
  register_codecs();  // move_action goals go to the robot over the peer network
  client_ = std::make_unique<MoveClient>(host.model().node().context(),
                                         MOVE_ACTION);
  preview_timer_ = new QTimer(&host.window());
  preview_timer_->setSingleShot(true);
  preview_timer_->setInterval(180);
  QObject::connect(preview_timer_, &QTimer::timeout, preview_timer_, [this] { send_goal(true); });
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
  if (planners_answer_.valid()) planners_answer_.wait();  // 노드를 쓰는 중이다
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
  x_ = make_spin(-0.8, 0.8, 0.005, 3, " m");
  y_ = make_spin(-0.8, 0.8, 0.005, 3, " m");
  z_ = make_spin(-0.2, 1.0, 0.005, 3, " m");
  pitch_ = make_spin(-90.0, 90.0, 1.0, 1, QString::fromUtf8("°"));
  pitch_tolerance_ = make_spin(0.0, 90.0, 1.0, 1, QString::fromUtf8("°"));
  srf_viz::qt::say(pitch_tolerance_, "srf-manipulation.moveit.may_tilt_this_much_from", "toolTip");
  gripper_ = make_spin(0.0, 27.0, 0.5, 1, " mm");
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
  auto* hint = srf_viz::qt::say(new QLabel(panel), "srf-manipulation.moveit.moveit_tab_drag_x_y");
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
  for (auto* spin : {x_, y_, z_, pitch_, pitch_tolerance_, gripper_}) {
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
  if (handle_ && handle_->status() == srf_engine::GoalStatus::Accepted) {
    return;  // 이전 plan/execute가 끝난 뒤 다음 preview를 보낸다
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
  if (handle_ && handle_->status() == srf_engine::GoalStatus::Accepted) {
    if (status_label_ != nullptr) {
      srf_viz::qt::say(status_label_, "srf-manipulation.moveit.moveit_the_last_goal_is");
    }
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
    const double pitch = pitch_->value() * 3.14159265358979323846 / 180.0;
    const double yaw = std::atan2(y_->value(), x_->value() + 0.08);
    goal.target_pose.header = srf_engine::msgs::Header{host_->model().node().now(), "base_link"};
    goal.target_pose.pose.position = {x_->value(), y_->value(), z_->value()};
    goal.target_pose.pose.orientation = srf_engine::math::from_rpy(0.0, pitch, yaw);
  }
  try {
    handle_ = client_->send_goal(goal, [this](const MoveGroupFeedback& feedback) {
      if (status_label_ != nullptr) {
        status_label_->setText(QString("MoveIt: %1 %2%")
                                   .arg(QString::fromStdString(feedback.state))
                                   .arg(static_cast<int>(feedback.progress * 100.0)));
      }
    });
  } catch (const std::exception& error) {  // move_group 이 없다 · 답이 없다
    move_error_ = QObject::tr("srf-manipulation.common.moveit_failed").arg(QString::fromStdString(srf_engine::i18n::local_message(error)));
    if (status_label_ != nullptr) status_label_->setText(move_error_);
    return;
  }
  if (status_label_ != nullptr) {
    srf_viz::qt::say(status_label_, plan_only ? srf_viz::i18n::tr_later("srf-manipulation.moveit.planning") : srf_viz::i18n::tr_later("srf-manipulation.moveit.executing"));
  }
}

void MoveItPlugin::send_scrub(int index) {
  if (host_ == nullptr) {
    return;
  }
  try {
    const auto response = host_->model().node().call_service<srf_engine::msgs::String, srf_engine::msgs::Bool>(
        "move_group/scrub", srf_engine::msgs::String{std::to_string(index)});
    if (!response.data && status_label_ != nullptr) {
      srf_viz::qt::say(status_label_, "srf-manipulation.moveit.the_preview_did_not_move");
    }
  } catch (const std::exception& error) {
    if (status_label_ != nullptr) {
      status_label_->setText(QObject::tr("srf-manipulation.moveit.the_preview_did_not_move_2").arg(QString::fromStdString(srf_engine::i18n::local_message(error))));
    }
  }
}

// ★ 로봇의 플래너 목록과 지금 것 (3 초마다: 다른 화면에서 바꾼 것도 보인다), 3D 지도를 읽는지 (read_esdf_world, 한 번)
void MoveItPlugin::load_planners() {
  auto& node = host_->model().node();
  const std::string robot = host_->model().focus_robot();
  if (robot != planners_robot_) planners_robot_ = robot, planners_retry_ = 0.0, world_loaded_ = false, planners_stale_ = planners_answer_.valid();
  if (planners_answer_.valid()) {
    if (planners_answer_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    try {
      const auto choice = planner_choice(planners_answer_.get());
      if (std::exchange(planners_stale_, false)) return;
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
      if (!world_loaded_) try {
        namespace rcl = srf_engine::msgs::rcl_interfaces;
        const auto world = node.call_service<rcl::GetParametersRequest, rcl::GetParametersResponse>(
            "moveit_planner/get_parameters", rcl::GetParametersRequest{{"read_esdf_world"}});
        look_->setVisible(!world.values.empty() && world.values.front().bool_value);
        world_loaded_ = true;
      } catch (const std::exception&) {  // 플래너 칸은 그대로 두고 3 초 뒤 다시
      }
    } catch (const std::exception& error) {  // moveit_planner 가 아직 없다
      if (std::exchange(planners_stale_, false)) return;
      planner_->setEnabled(false);
      planner_note_->setText(QString::fromStdString(srf_viz::i18n::text("srf-manipulation.moveit.cannot_read", srf_engine::i18n::local_message(error).c_str())));
    }
  }
  if (steady_seconds() < planners_retry_) return;
  planners_retry_ = steady_seconds() + 3.0;
  planners_answer_ = std::async(std::launch::async, [&node, to = srf_engine::net::detail::publish_target()] {
    const srf_engine::net::detail::PublishTargetScope scope(to);  // 이 스레드에도 기준 ★ 를 건다
    return node.call_service<srf_engine::msgs::String, srf_engine::msgs::String>("moveit_planner/list_plugins", {}).data;
  });
}

// 고른 것으로 앱의 플래너를 바꾼다 (moveit_planner/set_plugin): 플래너를 안 적은 모든 목표가 이것을 쓴다. 플러그인은 로봇마다 다르니 기준 ★ 에게만
void MoveItPlugin::set_planner(const std::string& type) {
  std::string error;
  try {
    error = switch_error(host_->model().node().call_service<srf_engine::msgs::String, srf_engine::msgs::String>("moveit_planner/set_plugin", {type}).data);
  } catch (const std::exception& failure) {
    error = srf_engine::i18n::local_message(failure);
  }
  if (error.empty()) {
    publish_target(true);
  } else {
    move_error_ = QString::fromStdString(srf_viz::i18n::text("srf-manipulation.moveit.not_switched", error.c_str()));
    status_label_->setText(move_error_);
  }
  planners_stale_ = planners_answer_.valid(), planners_retry_ = 0.0;  // 바꾸기 전에 물은 답은 버리고 다시 묻는다
}

void MoveItPlugin::look_around(bool on) {
  try {
    const auto response = host_->model().node().call_service<srf_engine::msgs::SetBoolRequest, srf_engine::msgs::SetBoolResponse>(
        "move_group/look_around", srf_engine::msgs::SetBoolRequest{on});
    status_label_->setText(QObject::tr("srf-manipulation.moveit.look_around_the_arm") + ": " + QString::fromStdString(response.message));
  } catch (const std::exception& error) {
    status_label_->setText(QObject::tr("srf-manipulation.moveit.look_around_the_arm") + ": " + QString::fromStdString(srf_engine::i18n::local_message(error)));
  }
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
  if (dragging_ && x_ != nullptr) {
    const double pitch = pitch_->value() * 3.141592653589793 / 180.0;
    const double yaw = std::atan2(y_->value(), x_->value() + 0.08);
    preview.target = srf_engine::msgs::Transform{{x_->value(), y_->value(), z_->value()},
                                     srf_engine::math::from_rpy(0.0, pitch, yaw)};
  }
  host_->scene().set_arm_preview(preview);
  if (view_ != nullptr) {
    view_->set_arm_preview(std::move(preview));
  }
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
  const auto fields = parse_state_fields(state->data);
  const auto tcp = fields.find("tcp");
  if (tcp == fields.end()) {
    return;
  }
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double pitch = 0.0;
  double grip = 0.0;
  {
    std::stringstream stream(tcp->second);
    std::string item;
    if (!std::getline(stream, item, ',') || !parse_field_double({{"v", item}}, "v", x)) {
      return;
    }
    if (!std::getline(stream, item, ',') || !parse_field_double({{"v", item}}, "v", y)) {
      return;
    }
    if (!std::getline(stream, item, ',') || !parse_field_double({{"v", item}}, "v", z)) {
      return;
    }
  }
  if (!parse_field_double(fields, "pitch", pitch)) {
    return;
  }
  (void)parse_field_double(fields, "grip", grip);
  updating_ = true;
  x_->setValue(x);
  y_->setValue(y);
  z_->setValue(z);
  pitch_->setValue(pitch);
  if (std::isfinite(grip)) {
    gripper_->setValue(grip);
  }
  updating_ = false;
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
  if (handle_) {
    (void)handle_->cancel();
  }
  if (status_label_ != nullptr) {
    srf_viz::qt::say(status_label_, "srf-manipulation.moveit.cancelling");
  }
}

void MoveItPlugin::on_target_dragged(double x, double y, double z) {
  if (updating_ || executing_ || x_ == nullptr) {
    return;
  }
  updating_ = true;
  x_->setValue(x);
  y_->setValue(y);
  z_->setValue(z);
  updating_ = false;
  dragging_ = true;
  const double current = steady_seconds();
  if (current - last_drag_publish_ >= 0.12) {
    publish_target(true);
    last_drag_publish_ = current;
  }
}

void MoveItPlugin::on_pitch_dragged(double degrees) {
  if (updating_ || executing_ || pitch_ == nullptr) {
    return;
  }
  updating_ = true;
  pitch_->setValue(std::clamp(degrees, -90.0, 90.0));
  updating_ = false;
  dragging_ = true;
  const double current = steady_seconds();
  if (current - last_drag_publish_ >= 0.12) {
    publish_target(true);
    last_drag_publish_ = current;
  }
}

void MoveItPlugin::on_drag_finished() {
  dragging_ = false;
  if (!updating_) {
    publish_target(true);
  }
}


void MoveItPlugin::refresh() {
  if (dock_ == nullptr || current_label_ == nullptr) {
    return;
  }
  if (handle_ && handle_->status() != srf_engine::GoalStatus::Accepted) {
    if (const std::string why = move_failure(handle_->result(0.0)); !why.empty()) {
      move_error_ = QObject::tr("srf-manipulation.common.moveit_failed").arg(QString::fromStdString(why));
      if (status_label_ != nullptr) status_label_->setText(move_error_);
    }
    handle_.reset();
  }
  const auto state_message = host_->model().moveit_state();
  if (!state_message) {
    srf_viz::qt::say(current_label_, "srf-manipulation.moveit.now_waiting_for_the_move");
    return;
  }
  load_planners();
  const auto fields = parse_state_fields(state_message->data);
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double pitch = 0.0;
  double grip = 0.0;
  bool have_tcp = false;
  const auto tcp = fields.find("tcp");
  if (tcp != fields.end()) {
    std::stringstream stream(tcp->second);
    std::string item;
    if (std::getline(stream, item, ',') && parse_field_double({{"v", item}}, "v", x) &&
        std::getline(stream, item, ',') && parse_field_double({{"v", item}}, "v", y) &&
        std::getline(stream, item, ',') && parse_field_double({{"v", item}}, "v", z)) {
      have_tcp = true;
    }
  }
  if (have_tcp && parse_field_double(fields, "pitch", pitch)) {
    (void)parse_field_double(fields, "grip", grip);
    current_label_->setText(QObject::tr("srf-manipulation.moveit.now_tcp_x_y_z")
                                       .arg(x, 0, 'f', 3)
                                       .arg(y, 0, 'f', 3)
                                       .arg(z, 0, 'f', 3)
                                       .arg(pitch, 0, 'f', 1)
                                       .arg(grip, 0, 'f', 1));
    if (!target_initialized_ && !executing_) {
      updating_ = true;
      x_->setValue(x);
      y_->setValue(y);
      z_->setValue(z);
      pitch_->setValue(pitch);
      if (std::isfinite(grip)) {
        gripper_->setValue(grip);
      }
      updating_ = false;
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
    for (auto* spin : {x_, y_, z_, pitch_, gripper_}) {
      spin->setEnabled(!executing_);
    }
    cartesian_->setEnabled(!executing_);
  }
  if (status_label_ != nullptr) {
    if (!move_error_.isEmpty()) {
      status_label_->setText(move_error_);
    } else if (const auto status = host_->model().moveit_status(); status && !status->data.empty()) {
      status_label_->setText(QString::fromStdString(status->data));
    }
    status_label_->setStyleSheet(error != 0 || !move_error_.isEmpty() ? "color:#ff7070;" : "");
  }
  update_preview();
}

}  // namespace srf_manipulation::viz
