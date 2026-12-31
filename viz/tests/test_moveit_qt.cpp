// Qt MoveIt 패널 (offscreen, 진짜 연결 건너의 로봇): 플래너 상자는 앱이 지금 쓰는 것을 보이고, 고르면 앱의 것을 바꾼다. 거절되면 까닭을 보이고 되돌아간다.
//   기준 ★ 이 답하지 않아도 창이 멎지 않는다 — 그 사이 다른 로봇의 E-STOP 이 늦게 나간다. 닫을 때도 기다리지 않는다
#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFocusEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QPushButton>
#include <QSlider>
#include <QTabWidget>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_manipulation_qt_plugins.hpp"
#include "srf_viz/qt/scene_view.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_window.hpp"
#include "support/check.hpp"

namespace {
namespace msgs = srf_engine::msgs;
namespace manip = srf_manipulation;

srf_engine::Context::Options options(const char* name) {
  srf_engine::Context::Options o;
  o.name = o.network.name = name, o.network.host = "127.0.0.1", o.network.port = 0, o.network.announce = false, o.network.security = false;
  return o;
}

struct Robot {
  explicit Robot(const char* name = "robot1", std::string now = "arm/Cartesian") : planner(std::move(now)), context(options(name)) {
    node.create_service<msgs::String, msgs::String>("moveit_planner/list_plugins", [this](const msgs::String&) {
      wait();
      std::lock_guard<std::mutex> lock(mutex);
      return msgs::String{R"({"current":")" + planner + R"(","loaded":[],"available":[{"type":"arm/Broken","description":"none"},{"type":"arm/Cartesian","description":"a line"},{"type":"arm/RRTConnect","description":"a tree"}]})"};
    });
    node.create_service<msgs::String, msgs::String>("moveit_planner/set_plugin", [this](const msgs::String& request) {
      wait();
      if (request.data == "arm/Broken") return msgs::String{R"({"ok":false,"error":"no such device"})"};
      std::lock_guard<std::mutex> lock(mutex);
      planner = request.data;
      return msgs::String{R"({"ok":true})"};
    });
    namespace rcl = msgs::rcl_interfaces;
    node.create_service<rcl::GetParametersRequest, rcl::GetParametersResponse>("moveit_planner/get_parameters", [this, name = std::string(name)](const rcl::GetParametersRequest& request) {
      wait();
      if (request.names == std::vector<std::string>{"pose_names"}) return rcl::GetParametersResponse{{srf_engine::parameter_value_message(std::vector<std::string>{"home of " + name})}};
      return rcl::GetParametersResponse{{srf_engine::parameter_value_message(false)}};
    });
    node.create_service<msgs::SetBoolRequest, msgs::SetBoolResponse>("arm/set_torque", [this](const msgs::SetBoolRequest&) {
      ++torques;
      wait();
      return msgs::SetBoolResponse{true, ""};
    });
    node.create_timer(0.1, [this] {
      node.publish("odom", msgs::Odometry{});
      msgs::JointState joints;
      joints.name = {"joint1"}, joints.position = {0.0};
      node.publish("joint_states", joints);
      std::lock_guard<std::mutex> lock(mutex);
      node.publish("moveit_state", msgs::String{state});
    });
  }
  template <class Read>
  auto locked(Read read) {
    std::lock_guard<std::mutex> lock(mutex);
    return read();
  }
  ~Robot() { silent = moving = false; }
  void wait() {
    for (++asked; silent;) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  std::atomic<bool> silent{false};  // 답하지 않는다
  std::atomic<int> asked{0}, torques{0}, canceled{0};
  std::atomic<bool> moving{false};  // 자세로 가는 중: 취소할 때까지 끝나지 않는다
  std::mutex mutex;
  std::string planner;
  std::string state = "tcp=0.2,0,0.1;pitch=0;grip=10;points=0;index=0;executing=0;has_plan=0;err=0;touch=";
  std::vector<manip::MoveGroupGoal> goals;
  srf_engine::Context context;
  srf_engine::Node node{context, "arm"};
  srf_engine::ActionServer<manip::MoveGroupGoal, manip::MoveGroupFeedback, manip::MoveGroupResult> action{context, manip::MOVE_ACTION, [this](auto& handle) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      goals.push_back(handle.goal());
    }
    while (moving && !handle.is_cancel_requested()) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    canceled += handle.is_cancel_requested() ? 1 : 0;
    return manip::MoveGroupResult{};
  }, [this](const manip::MoveGroupGoal&) { wait(); return true; }};
};

double worst = 0.0;  // 창 스레드가 한 번에 가장 오래 기다린 시간 (ms). 답을 기다리면 5000 이다. ★ 를 바꾸면 설정 파일을 한 번 써서, 바쁜 디스크에서는 100 쯤 나온다
double ms_since(std::chrono::steady_clock::time_point begin) { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count(); }

template <class Pred>
bool until(Pred pred, int ms = 8000) {
  for (const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms); std::chrono::steady_clock::now() < end; std::this_thread::sleep_for(std::chrono::milliseconds(5))) {
    const srf_viz::testing::Waited turn;
    QApplication::processEvents();
    worst = std::max(worst, turn.ms());
    if (pred()) return true;
  }
  return false;
}
}  // namespace

TEST(qt_planner_box_shows_and_switches_the_planner_of_the_app) {
  manip::register_codecs();
  Robot robot;
  auto o = options("viz");
  o.network.add_server("127.0.0.1", robot.context.peer_network()->port());
  srf_engine::Context viz(o);
  srf_viz::qt::VizWindow window(viz);
  srf_viz::qt::VizPluginRegistry registry;
  manip::viz::register_qt_plugins(registry, {"moveit"});
  window.load_plugins(registry, {"moveit"});
  window.show();
  auto* box = window.findChild<QComboBox*>("moveitPlanner");
  auto* note = window.findChild<QLabel*>("moveitPlannerNote");
  const auto pick = [&](const char* type) {  // 사람이 고른 것과 같다
    box->setCurrentIndex(box->findData(type));
    Q_EMIT box->activated(box->currentIndex());
  };
  const auto shows = [&](const char* type, const char* text) { return box->isEnabled() && box->currentData().toString() == type && note->text() == text; };
  CHECK(until([&] { return shows("arm/Cartesian", "a line"); }));
  CHECK(box->count() == 3);
  CHECK(box->currentText() == "Cartesian");
  CHECK(until([&] { return robot.locked([&] { return !robot.goals.empty(); }); }));  // 손끝을 알면 미리 보기를 한 번 계획한다

  CHECK(until([&] { return !window.model().focus_robot().empty(); }));  // 고르는 사이 ★ 가 정해지면 앞 답을 버려 미리 보기를 다시 하지 않는다
  const auto before = robot.locked([&] { return robot.goals.size(); });
  pick("arm/RRTConnect");
  CHECK(until([&] { return shows("arm/RRTConnect", "a tree"); }));
  CHECK(robot.locked([&] { return robot.planner; }) == "arm/RRTConnect");
  CHECK(until([&] { return robot.locked([&] { return robot.goals.size() > before; }); }));  // 새 플래너로 다시 미리 본다
  CHECK(robot.locked([&] { return robot.goals.back().planner_id.empty(); }));              // 앱이 지금 쓰는 플래너로

  pick("arm/Broken");
  CHECK(until([&] {
    for (auto* label : window.findChildren<QLabel*>()) if (label->text().contains("Not switched: no such device")) return true;
    return false;
  }));
  CHECK(until([&] { return shows("arm/RRTConnect", "a tree"); }));

  robot.locked([&] { return robot.planner = "arm/Cartesian"; });  // 다른 화면이 바꿨다
  CHECK(until([&] { return shows("arm/Cartesian", "a line"); }));
}

// 관절이 7 개인 팔: 비틀기 · 좌우 칸이 나오고, 목표는 그 팔의 틀로 간다
TEST(qt_moveit_panel_turns_the_tip_of_an_arm_that_turns_any_way) {
  manip::register_codecs();
  Robot robot;
  robot.locked([&] { robot.state.clear(); });  // it says nothing of the arm yet: the panel keeps the first position that it hears
  auto o = options("viz");
  o.network.add_server("127.0.0.1", robot.context.peer_network()->port());
  srf_engine::Context viz(o);
  srf_viz::qt::VizWindow window(viz);
  srf_viz::qt::VizPluginRegistry registry;
  manip::viz::register_qt_plugins(registry, {"moveit"});
  window.load_plugins(registry, {"moveit"});
  window.show();
  auto* yaw = window.findChild<QDoubleSpinBox*>("moveitYaw");
  CHECK(!yaw->isVisibleTo(&window));  // 관절이 4 개인 팔에는 없다: 말하기 전에도
  robot.locked([&] { return robot.state = "tcp=0.2,0.3,0.1;pitch=20;rpy=10,20,-60;frame=arm_base;grip=10;points=0;index=0;executing=0;has_plan=0;err=0;touch="; });
  const auto last = [&](double degrees) {
    return until([&] { return robot.locked([&] {
      if (robot.goals.empty() || robot.goals.back().target_pose.header.frame_id != "arm_base") return false;
      const auto want = srf_engine::math::from_rpy(10 * M_PI / 180, 20 * M_PI / 180, degrees * M_PI / 180);
      const auto& got = robot.goals.back().target_pose.pose.orientation;
      return std::abs(got.x * want.x + got.y * want.y + got.z * want.z + got.w * want.w) > 1.0 - 1e-6;
    }); });
  };
  CHECK(last(-60));  // 지금 손끝으로 미리 보기
  CHECK(yaw->isVisibleTo(&window));
  CHECK(yaw->value() == -60.0);
  yaw->setValue(45.0);
  CHECK(last(45));
}

// 손끝의 손잡이: 공 · 화살표는 자리만, 고리는 도는 것만, 손가락은 벌림만 바꾼다
TEST(qt_moveit_handle_moves_turns_and_opens) {
  manip::register_codecs();
  Robot robot;
  robot.locked([&] { return robot.state = "tcp=0.2,0.3,0.1;pitch=20;rpy=10,20,-60;frame=base_link;grip=10;points=0;index=0;executing=0;has_plan=0;err=0;touch="; });
  msgs::PoseStamped target;
  target.header.frame_id = "base_link", target.pose.position = {0.2, 0.3, 0.1}, target.pose.orientation = srf_engine::math::from_rpy(10 * M_PI / 180, 20 * M_PI / 180, -60 * M_PI / 180);
  msgs::TransformStamped base;
  base.header.frame_id = "odom", base.child_frame_id = "base_link";
  robot.node.create_timer(0.1, [&] {
    robot.node.publish("moveit_target_pose", target);
    base.header.stamp = robot.node.now();
    robot.node.publish("tf", msgs::TFMessage{{base}});
  });
  auto o = options("viz");
  o.network.add_server("127.0.0.1", robot.context.peer_network()->port());
  srf_engine::Context viz(o);
  srf_viz::qt::VizWindow window(viz);
  window.model().set_fixed_frame("odom");
  srf_viz::qt::VizPluginRegistry registry;
  manip::viz::register_qt_plugins(registry, {"moveit"});
  window.load_plugins(registry, {"moveit"});
  window.resize(1400, 900);
  window.show();
  auto* view = window.findChild<srf_viz::qt::SceneView*>("moveitView");
  const auto spins = window.findChildren<QDoubleSpinBox*>();
  std::array<QDoubleSpinBox*, 7> boxes{spins.at(0), spins.at(1), spins.at(2), window.findChild<QDoubleSpinBox*>("moveitRoll"), window.findChild<QDoubleSpinBox*>("moveitPitch"), window.findChild<QDoubleSpinBox*>("moveitYaw"), window.findChild<QDoubleSpinBox*>("moveitGrip")};
  const auto mouse = [&](QEvent::Type type, QPointF at, Qt::MouseButton button, Qt::MouseButtons buttons) {
    QMouseEvent event(type, at, view->mapToGlobal(at), button, buttons, Qt::NoModifier);
    QApplication::sendEvent(view, &event);
  };
  view->set_follow(false);
  for (auto* parent = view->parentWidget(); parent != nullptr; parent = parent->parentWidget()) if (auto* tabs = qobject_cast<QTabWidget*>(parent)) tabs->setCurrentWidget(view);
  CHECK(until([&] { return !window.model().focus_robot().empty(); }));  // when the ★ is found the target is filled anew
  until([] { return false; }, 300);
  CHECK(until([&] { return boxes[5]->value() == -60.0; }));
  const auto under = [&](QPointF at) {
    mouse(QEvent::MouseMove, at, Qt::NoButton, Qt::NoButton);
    return view->cursor().shape() == Qt::OpenHandCursor;
  };
  QPointF spot;  // on the handle
  const auto any = [&] {
    for (int y = 4; y < view->height(); y += 12) for (int x = 4; x < view->width(); x += 12) if (under(spot = QPointF(x, y))) return true;
    return false;
  };
  CHECK(until(any));
  const auto values = [&] {
    std::array<double, 7> now{};
    for (std::size_t i = 0; i < 7; ++i) now[i] = boxes[i]->value();
    return now;
  };
  for (const bool free : {true, false}) {
    if (!free) {  // an arm of 4 joints: only its pitch turns, and only by the ring
      robot.locked([&] { return robot.state = "tcp=0.2,0.3,0.1;pitch=20;frame=base_link;grip=10;points=0;index=0;executing=0;has_plan=0;err=0;touch="; });
      CHECK(until([&] { return !boxes[5]->isVisibleTo(&window); }));
    }
    std::array<int, 3> moved{};
    int to = 1;
    for (int y = 4; y < view->height(); y += 12) for (int x = 4; x < view->width(); x += 12) {
      if (!under(QPointF(x, y))) continue;
      const auto before = values();
      mouse(QEvent::MouseButtonPress, QPointF(x, y), Qt::LeftButton, Qt::LeftButton);
      CHECK(values() == before);  // what is seen is what Execute sends, also after a drop that the App did not answer
      mouse(QEvent::MouseMove, QPointF(x + 9 * to, y + 6 * to), Qt::NoButton, Qt::LeftButton);
      const auto after = values();
      std::array<bool, 3> changed{};
      for (std::size_t i = 0; i < 7; ++i) changed[i / 3] = changed[i / 3] || after[i] != before[i];
      CHECK(changed[0] + changed[1] + changed[2] <= 1);
      CHECK(free || (after[3] == before[3] && after[5] == before[5]));
      for (std::size_t i = 0; i < 3; ++i) moved[i] += changed[i];
      mouse(QEvent::MouseButtonRelease, QPointF(x + 9 * to, y + 6 * to), Qt::LeftButton, Qt::NoButton);
      to = -to;
      until([] { return false; }, 150);
      CHECK(values() == after);
    }
    CHECK(moved[0] > 0 && moved[1] > 0 && moved[2] > 0);
  }
  // Nothing is planned while it is dragged. The window is left: the target is the one before the drag, and nothing is planned when the hand opens either
  const auto goals = [&] { return robot.locked([&] { return robot.goals.size(); }); };
  const auto wait = [](int ms) { until([] { return false; }, ms); };
  wait(800);  // the last drop is planned
  const auto before = values();
  for (const bool leave : {true, false}) {
    const auto asked = goals();
    CHECK(until(any));
    mouse(QEvent::MouseButtonPress, spot, Qt::LeftButton, Qt::LeftButton);
    for (int i = 1; i < 5; ++i) mouse(QEvent::MouseMove, spot + QPointF(8 * i, 6 * i), Qt::NoButton, Qt::LeftButton), wait(250);
    CHECK(goals() == asked && values() != before);
    if (leave) {
      QFocusEvent away(QEvent::FocusOut, Qt::ActiveWindowFocusReason);
      QApplication::sendEvent(view, &away);
    }
    mouse(QEvent::MouseButtonRelease, spot + QPointF(32, 24), Qt::LeftButton, Qt::NoButton);
    wait(600);
    CHECK((values() == before) == leave && goals() == asked + (leave ? 0 : 1));
  }
  if (const char* path = std::getenv("SRF_HANDLE_SHOT")) window.grab().save(path);
}

TEST(qt_planner_box_shows_the_planner_of_the_reference_app) {
  manip::register_codecs();
  Robot one("robot1", "arm/Cartesian"), two("robot2", "arm/RRTConnect");
  auto o = options("viz");
  o.network.add_server("127.0.0.1", one.context.peer_network()->port());
  o.network.add_server("127.0.0.1", two.context.peer_network()->port());
  srf_engine::Context viz(o);
  srf_viz::qt::VizWindow window(viz);
  srf_viz::qt::VizPluginRegistry registry;
  manip::viz::register_qt_plugins(registry, {"moveit"});
  window.load_plugins(registry, {"moveit"});
  window.show();
  auto* box = window.findChild<QComboBox*>("moveitPlanner");
  CHECK(until([&] { return window.model().robots().size() == 2; }));
  for (const auto& [app, planner] : {std::pair{"robot1", "arm/Cartesian"}, {"robot2", "arm/RRTConnect"}, {"robot1", "arm/Cartesian"}}) {
    for (const auto& name : window.model().robots()) if (name.starts_with(app)) window.model().set_focus_robot(name);
    CHECK(until([&, planner = planner] { return box->isEnabled() && box->currentData().toString() == planner; }));
    CHECK(!until([&, planner = planner] { return box->isEnabled() && box->currentData().toString() != planner; }, 3500));  // 3 초마다 다시 읽어도 그대로
  }
}

TEST(qt_arm_panels_a_silent_reference_does_not_hold_up_the_window) {
  manip::register_codecs();
  Robot live("live", "arm/Cartesian"), hung("hung", "arm/RRTConnect");
  hung.silent = true;
  auto o = options("viz");
  for (auto* robot : {&live, &hung}) o.network.add_server("127.0.0.1", robot->context.peer_network()->port());
  srf_engine::Context viz(o);
  auto window = std::make_unique<srf_viz::qt::VizWindow>(viz);
  srf_viz::qt::VizPluginRegistry registry;
  manip::viz::register_qt_plugins(registry, {"moveit", "manipulator"});
  window->load_plugins(registry, {"moveit", "manipulator"});
  window->show();
  CHECK(until([&] { return window->model().robots().size() == 2; }));
  const auto look_at = [&](const std::string& app) {
    for (const auto& name : window->model().robots()) if (name.starts_with(app)) window->model().set_focus_robot(name);
  };
  auto* box = window->findChild<QComboBox*>("moveitPlanner");
  const auto pose = [&](const QString& name) {
    const auto buttons = window->findChildren<QPushButton*>();
    return std::any_of(buttons.begin(), buttons.end(), [&](const auto* button) { return button->text() == name; });
  };
  const auto shows_live = [&] { return box->isEnabled() && box->currentData().toString() == "arm/Cartesian" && pose("HOME OF LIVE"); };
  look_at("live");
  CHECK(until(shows_live));
  CHECK(!until([] { return false; }, 500));
  worst = 0.0;
  look_at("hung");
  CHECK(until([&] { return hung.asked > 0; }));
  CHECK(until([&] { return !pose("HOME OF LIVE"); }, 1000));  // 다른 로봇의 자세를 남기지 않는다
  CHECK(!until([&] { return pose("HOME OF HUNG"); }, 4000));
  look_at("live");  // 앞의 답을 기다리지 않고 새 ★ 에게 묻는다
  CHECK(until(shows_live, 2000));
  std::printf("worst %.1f ms\n", worst);
  CHECK(worst < 500.0);

  look_at("hung");
  const int asked = hung.asked;
  CHECK(!until([&] { return hung.asked > asked + 50; }, 500));
  const auto begin = std::chrono::steady_clock::now();
  window.reset();  // 답을 기다리는 중에 닫는다
  std::printf("closed in %.1f ms\n", ms_since(begin));
  CHECK(ms_since(begin) < 1000.0);
  hung.silent = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  QApplication::processEvents();  // 늦은 답이 없어진 창을 만지지 않는다
}

// 자세 단추: 토크 → 컨트롤러 → 목표. 팔 멈추기는 가던 것을 취소하고, 보내는 중에 ★ 를 바꾸면 앞 로봇은 움직이지 않는다
TEST(qt_pose_goes_to_the_arm_and_not_after_the_reference_changed) {
  manip::register_codecs();
  Robot one("robot1"), two("robot2");
  auto o = options("viz");
  for (auto* robot : {&one, &two}) o.network.add_server("127.0.0.1", robot->context.peer_network()->port());
  srf_engine::Context viz(o);
  srf_viz::qt::VizWindow window(viz);
  window.model().prefer_targets({}, "");  // 앞 시험이 저장한 ★ 를 되살리지 않는다
  srf_viz::qt::VizPluginRegistry registry;
  manip::viz::register_qt_plugins(registry, {"manipulator"});
  window.load_plugins(registry, {"manipulator"});
  window.show();
  CHECK(until([&] { return window.model().robots().size() == 2; }));
  const auto look_at = [&](const std::string& app) {
    for (const auto& name : window.model().robots()) if (name.starts_with(app)) window.model().set_focus_robot(name);
  };
  const auto button = [&](const QString& name) -> QPushButton* {
    for (auto* one : window.findChildren<QPushButton*>()) if (one->text() == name && one->isEnabled()) return one;
    return nullptr;
  };
  const auto poses = [](Robot& robot) { return robot.locked([&] { return std::count_if(robot.goals.begin(), robot.goals.end(), [](const auto& goal) { return !goal.preset.empty(); }); }); };
  look_at("robot1");
  CHECK(until([&] { return button("HOME OF ROBOT1") != nullptr; }));
  one.moving = true;
  button("HOME OF ROBOT1")->click();
  CHECK(until([&] { return poses(one) == 1; }));
  CHECK(one.torques == 1);
  CHECK(until([&] { return button("HOME OF ROBOT1") != nullptr; }));
  button("Stop arm")->click();
  CHECK(until([&] { return one.canceled == 1; }));

  button("HOME OF ROBOT1")->click();
  CHECK(until([&] { return poses(one) == 2 && button("HOME OF ROBOT1") != nullptr; }));
  look_at("robot2");
  CHECK(until([&] { return button("HOME OF ROBOT2") != nullptr; }));
  button("Stop arm")->click();  // 다른 로봇을 보고 있어도 가던 자세에 닿는다
  CHECK(until([&] { return one.canceled == 2; }));
  look_at("robot1");
  CHECK(until([&] { return button("HOME OF ROBOT1") != nullptr; }));
  one.moving = false;

  one.silent = true;
  button("HOME OF ROBOT1")->click();
  CHECK(until([&] { return one.torques == 3; }));
  look_at("robot2");
  CHECK(until([&] { return button("HOME OF ROBOT2") != nullptr; }));
  one.silent = false;
  CHECK(!until([&] { return poses(one) > 2 || poses(two) > 0; }, 1500));
}

// 앞 팔에게 적은 목표는 새 ★ 에게 가지 않는다: 새 팔의 지금 자리로 다시 채운다
TEST(qt_moveit_target_does_not_go_to_the_next_reference) {
  manip::register_codecs();
  Robot one("robot1"), two("robot2");
  auto o = options("viz");
  for (auto* robot : {&one, &two}) o.network.add_server("127.0.0.1", robot->context.peer_network()->port());
  srf_engine::Context viz(o);
  srf_viz::qt::VizWindow window(viz);
  window.model().prefer_targets({}, "");  // 앞 시험이 저장한 ★ 를 되살리지 않는다
  srf_viz::qt::VizPluginRegistry registry;
  manip::viz::register_qt_plugins(registry, {"moveit"});
  window.load_plugins(registry, {"moveit"});
  window.show();
  CHECK(until([&] { return window.model().robots().size() == 2; }));
  const auto look_at = [&](const std::string& app) {
    for (const auto& name : window.model().robots()) if (name.starts_with(app)) window.model().set_focus_robot(name);
  };
  const auto asked = [](Robot& robot, double x) { return robot.locked([&] { return std::count_if(robot.goals.begin(), robot.goals.end(), [&](const auto& goal) { return std::abs(goal.target_pose.pose.position.x - x) < 1e-6; }); }); };
  auto* x = window.findChildren<QDoubleSpinBox*>().at(0);
  look_at("robot1");
  CHECK(until([&] { return asked(one, 0.2) > 0; }));
  x->setValue(0.31);
  look_at("robot2");
  CHECK(until([&] { return asked(two, 0.2) > 0; }));
  CHECK(!until([&] { return asked(two, 0.31) > 0; }, 1000));
  CHECK(std::abs(x->value() - 0.2) < 1e-6);
}

// 슬라이더로 가는 중에 ★ 를 바꾸면 앞 로봇의 각도가 새 로봇에게 가지 않는다. 보내는 때와 바꾸는 때가 맞아야 하니 되풀이한다
TEST(qt_sliders_do_not_move_the_next_reference) {
  manip::register_codecs();
  Robot one("robot1"), two("robot2");
  std::atomic<int> to_one{0}, to_two{0};
  one.node.subscribe<msgs::JointState>("arm_joint_command", [&](const msgs::JointState&) { ++to_one; });
  two.node.subscribe<msgs::JointState>("arm_joint_command", [&](const msgs::JointState&) { ++to_two; });
  auto o = options("viz");
  for (auto* robot : {&one, &two}) o.network.add_server("127.0.0.1", robot->context.peer_network()->port());
  srf_engine::Context viz(o);
  srf_viz::qt::VizWindow window(viz);
  window.model().prefer_targets({}, "");  // 앞 시험이 저장한 ★ 를 되살리지 않는다
  srf_viz::qt::VizPluginRegistry registry;
  manip::viz::register_qt_plugins(registry, {"manipulator"});
  window.load_plugins(registry, {"manipulator"});
  window.show();
  CHECK(until([&] { return window.model().robots().size() == 2; }));
  const auto look_at = [&](const std::string& app) {
    for (const auto& name : window.model().robots()) if (name.starts_with(app)) window.model().set_focus_robot(name);
  };
  auto* slider = window.findChildren<QSlider*>().at(0);
  for (int i = 0; i < 20; ++i) {
    look_at("robot1");
    CHECK(!until([] { return false; }, 300));
    const int before = to_one;
    slider->setValue(i % 2 == 0 ? 150 : -150);
    CHECK(until([&] { return to_one > before + 2; }));
    CHECK(!until([] { return false; }, 7 * i));
    look_at("robot2");
    CHECK(!until([&] { return to_two > 0; }, 200));
  }
}

int main(int argc, char** argv) {
  setenv("LC_ALL", "C", 1);
  setenv("XDG_CONFIG_HOME", "/tmp/srf_manipulation_viz_moveit_qt_tests_config", 1);  // 사용자의 설정 (~/.config/srf/viz.conf) 을 안 쓴다
  setenv("QT_QPA_PLATFORM", "offscreen", 1);
  QApplication app(argc, argv);
  return srf_viz::testing::run_all(argc > 1 ? argv[1] : "") == 0 ? 0 : 1;
}
