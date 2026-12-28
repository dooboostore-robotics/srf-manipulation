// Qt arm panel (offscreen, a robot on a real connection): the answer to "Stop arm" stays long enough to read, and the torque cannot be switched off while the E-STOP is on
#include <QApplication>
#include <QLabel>
#include <QPushButton>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <string>
#include <thread>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_manipulation_qt_plugins.hpp"
#include "srf_viz/core/i18n.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_window.hpp"
#include "support/check.hpp"

namespace {
namespace msgs = srf_engine::msgs;

srf_engine::Context::Options options(const char* name) {
  srf_engine::Context::Options o;
  o.name = o.network.name = name, o.network.host = "127.0.0.1", o.network.port = 0, o.network.announce = false, o.network.security = false;
  return o;
}

struct Fixture {
  srf_engine::Context robot{options("robot1")};
  srf_engine::Node node{robot, "arm"};
  srf_engine::Context viz;
  srf_viz::qt::VizWindow window;
  Fixture() : viz([this] { auto o = options("viz"); o.network.add_server("127.0.0.1", robot.peer_network()->port()); return o; }()), window(viz) {
    srf_viz::qt::VizPluginRegistry registry;
    srf_manipulation::viz::register_qt_plugins(registry, {"manipulator"});
    window.load_plugins(registry, {"manipulator"});
    window.show();
    node.subscribe<msgs::Twist>("cmd_vel", [](const msgs::Twist&) {});
    node.create_timer(0.1, [this] { node.publish("odom", msgs::Odometry{}); });
    CHECK(until([&] { return window.model().focus_robot() == "robot1"; }));
  }
  template <class Pred>
  bool until(Pred pred, int ms = 5000) {
    for (const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms); std::chrono::steady_clock::now() < end; std::this_thread::sleep_for(std::chrono::milliseconds(5))) {
      QApplication::processEvents();
      if (pred()) return true;
    }
    return false;
  }
  QPushButton* button(const QString& text) {
    for (auto* one : window.findChildren<QPushButton*>()) if (one->text() == text) return one;
    return nullptr;
  }
  bool shows(const char* text) {
    for (auto* label : window.findChildren<QLabel*>()) if (label->text().contains(QString::fromUtf8(text))) return true;
    return false;
  }
};
}  // namespace

TEST(qt_stop_arm_tells_the_answer_long_enough_to_read) {
  Fixture f;
  std::atomic<int> events{0};
  f.node.subscribe<msgs::String>("trajectory_execution_event", [&](const msgs::String& event) { events += event.data == "stop" ? 1 : 0; });
  f.node.create_service<msgs::TriggerRequest, msgs::TriggerResponse>("arm/stop", [](const msgs::TriggerRequest&) { return msgs::TriggerResponse{true, "held"}; });
  CHECK(!f.until([] { return false; }, 500));  // until the viewer knows them
  f.button("Stop arm")->click();
  CHECK(f.until([&] { return f.shows("Stop arm: held") && events == 1; }));
  CHECK(!f.until([&] { return !f.shows("Stop arm: held"); }, 1000));
}

TEST(qt_stop_arm_does_not_hold_up_the_window) {
  Fixture f;
  std::atomic<bool> silent{true};
  std::atomic<int> events{0};
  f.node.subscribe<msgs::String>("trajectory_execution_event", [&](const msgs::String& event) { events += event.data == "stop" ? 1 : 0; });
  f.node.create_service<msgs::TriggerRequest, msgs::TriggerResponse>("arm/stop", [&](const msgs::TriggerRequest&) {
    while (silent) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    return msgs::TriggerResponse{true, "held"};
  });
  CHECK(!f.until([] { return false; }, 500));
  const srf_viz::testing::Waited pressed;
  f.button("Stop arm")->click();
  CHECK(pressed.ms() < 100.0);
  CHECK(f.until([&] { return events == 1; }, 1000));  // 멈추라는 말은 답을 기다리지 않고 나간다
  silent = false;
  CHECK(f.until([&] { return f.shows("Stop arm: held"); }));
}

TEST(qt_torque_cannot_be_switched_off_while_the_e_stop_is_on) {
  Fixture f;
  std::atomic<bool> on{true}, tells{true};
  f.node.create_timer(0.1, [&] { if (tells) f.node.publish("hardware/e_stop", msgs::Bool{on}, srf_engine::QOS_LATCHED); });  // not from this thread: the window has set for it to whom it publishes
  f.node.create_service<msgs::SetBoolRequest, msgs::SetBoolResponse>("arm/set_torque", [&](const msgs::SetBoolRequest& request) {
    if (request.data || !on) return msgs::SetBoolResponse{true, ""};
    return msgs::SetBoolResponse{false, "Not while the E-STOP is on: reset it first. Without torque the arm falls and the wheels roll freely"};  // opencr_srf::TORQUE_REFUSED
  });
  auto* torque = f.button("Torque on");
  CHECK(f.until([&] { return !torque->isEnabled(); }));
  CHECK(!torque->toolTip().isEmpty());
  tells = false;  // the screen does not know (yet), the robot refuses
  CHECK(f.until([&] { return torque->isEnabled(); }));
  srf_viz::i18n::set_language("ko");
  torque->click();
  CHECK(f.until([&] { return f.shows("E-STOP이 걸린 동안은 안 된다"); }));
  srf_viz::i18n::set_language("en");
  on = false, tells = true;
  CHECK(f.until([&] { return torque->isEnabled(); }));
}

int main(int argc, char** argv) {
  setenv("LC_ALL", "C", 1);
  setenv("XDG_CONFIG_HOME", "/tmp/srf_manipulation_viz_qt_tests_config", 1);  // not the settings of the user (~/.config/srf/viz.conf)
  setenv("QT_QPA_PLATFORM", "offscreen", 1);
  QApplication app(argc, argv);
  return srf_viz::testing::run_all(argc > 1 ? argv[1] : "") == 0 ? 0 : 1;
}
