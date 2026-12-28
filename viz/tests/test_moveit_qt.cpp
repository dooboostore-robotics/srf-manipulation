// Qt MoveIt 패널 (offscreen, 진짜 연결 건너의 로봇): 플래너 상자는 앱이 지금 쓰는 것을 보이고, 고르면 앱의 것을 바꾼다. 거절되면 까닭을 보이고 되돌아간다
#include <QApplication>
#include <QComboBox>
#include <QLabel>

#include <chrono>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/node.hpp"
#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_manipulation_qt_plugins.hpp"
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
      std::lock_guard<std::mutex> lock(mutex);
      return msgs::String{R"({"current":")" + planner + R"(","loaded":[],"available":[{"type":"arm/Broken","description":"none"},{"type":"arm/Cartesian","description":"a line"},{"type":"arm/RRTConnect","description":"a tree"}]})"};
    });
    node.create_service<msgs::String, msgs::String>("moveit_planner/set_plugin", [this](const msgs::String& request) {
      if (request.data == "arm/Broken") return msgs::String{R"({"ok":false,"error":"no such device"})"};
      std::lock_guard<std::mutex> lock(mutex);
      planner = request.data;
      return msgs::String{R"({"ok":true})"};
    });
    node.create_timer(0.1, [this] {
      node.publish("odom", msgs::Odometry{});
      node.publish("moveit_state", msgs::String{"tcp=0.2,0,0.1;pitch=0;grip=10;points=0;index=0;executing=0;has_plan=0;err=0;touch="});
    });
  }
  template <class Read>
  auto locked(Read read) {
    std::lock_guard<std::mutex> lock(mutex);
    return read();
  }
  std::mutex mutex;
  std::string planner;
  std::vector<manip::MoveGroupGoal> goals;
  srf_engine::Context context;
  srf_engine::Node node{context, "arm"};
  srf_engine::ActionServer<manip::MoveGroupGoal, manip::MoveGroupFeedback, manip::MoveGroupResult> action{context, manip::MOVE_ACTION, [this](auto& handle) {
    std::lock_guard<std::mutex> lock(mutex);
    goals.push_back(handle.goal());
    return manip::MoveGroupResult{};
  }};
};

template <class Pred>
bool until(Pred pred, int ms = 8000) {
  for (const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms); std::chrono::steady_clock::now() < end; std::this_thread::sleep_for(std::chrono::milliseconds(5))) {
    QApplication::processEvents();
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

int main(int argc, char** argv) {
  setenv("LC_ALL", "C", 1);
  setenv("XDG_CONFIG_HOME", "/tmp/srf_manipulation_viz_moveit_qt_tests_config", 1);  // 사용자의 설정 (~/.config/srf/viz.conf) 을 안 쓴다
  setenv("QT_QPA_PLATFORM", "offscreen", 1);
  QApplication app(argc, argv);
  return srf_viz::testing::run_all(argc > 1 ? argv[1] : "") == 0 ? 0 : 1;
}
