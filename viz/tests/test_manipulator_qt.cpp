// Qt arm panel (offscreen, a robot on a real connection): the answer to "Stop arm" stays long enough to read, and the torque cannot be switched off while the E-STOP holds it, nor on while the E-STOP has taken it
#include <QApplication>
#include <QLabel>
#include <QPushButton>
#include <QSlider>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/msgs/controller_manager_msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/i18n/language.hpp"
#include "srf_manipulation/codecs.hpp"
#include "srf_manipulation/msgs.hpp"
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
  CHECK(pressed.ms() < 500.0);
  CHECK(f.until([&] { return events == 1; }, 1000));  // 멈추라는 말은 답을 기다리지 않고 나간다
  silent = false;
  CHECK(f.until([&] { return f.shows("Stop arm: held"); }));
}

TEST(qt_torque_cannot_be_switched_while_the_robot_is_stopped) {
  Fixture f;
  std::atomic<bool> on{true}, tells{true}, released{false};
  f.node.create_timer(0.1, [&] { if (tells) f.node.publish("hardware/e_stop_level", msgs::String{released ? "0" : on ? "1" : ""}, srf_engine::QOS_LATCHED); });  // not from this thread: the window has set for it to whom it publishes
  f.node.create_service<msgs::SetBoolRequest, msgs::SetBoolResponse>("arm/set_torque", [&](const msgs::SetBoolRequest& request) {
    if (request.data || !on) return msgs::SetBoolResponse{true, ""};
    return msgs::SetBoolResponse{false, "Not while the E-STOP is on: reset it first"};  // opencr_srf::TORQUE_REFUSED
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
  released = true;  // it has taken the torque
  CHECK(f.until([&] { return !torque->isEnabled() && torque->text() == "Torque off"; }));
  released = false;
  CHECK(f.until([&] { return torque->isEnabled() && torque->text() == "Torque on"; }));
}

// 로봇이 답하지 않는 동안에도 창이 멎지 않는다. 슬라이더는 채비를 한 번만 하고 그 뒤에 가장 새 목표로, 멈추기는 바로 나가고 남은 것을 하지 않는다
TEST(qt_arm_buttons_do_not_hold_up_the_window) {
  namespace cm = msgs::controller_manager_msgs;
  Fixture f;
  std::atomic<bool> silent{true};
  std::atomic<int> switches{0}, torques{0}, stops{0}, commands{0};
  std::atomic<double> joint1{0.0};
  srf_engine::Node stopper{f.robot, "stopper"};  // 노드 하나는 콜백을 하나씩 한다: 막힌 서비스가 토픽까지 막지 않게
  const auto wait = [&] { while (silent) std::this_thread::sleep_for(std::chrono::milliseconds(5)); };
  f.node.create_service<cm::SwitchControllerRequest, cm::SwitchControllerResponse>("controller_manager/switch_controller", [&](const cm::SwitchControllerRequest&) {
    ++switches;
    wait();
    return cm::SwitchControllerResponse{true, ""};
  });
  f.node.create_service<msgs::SetBoolRequest, msgs::SetBoolResponse>("arm/set_torque", [&](const msgs::SetBoolRequest&) {
    ++torques;
    wait();
    return msgs::SetBoolResponse{true, ""};
  });
  stopper.create_service<msgs::TriggerRequest, msgs::TriggerResponse>("arm/stop", [&](const msgs::TriggerRequest&) { return msgs::TriggerResponse{true, "held"}; });
  stopper.subscribe<msgs::String>("trajectory_execution_event", [&](const msgs::String& event) { stops += event.data == "stop" ? 1 : 0; });
  stopper.subscribe<msgs::JointState>("arm_joint_command", [&](const msgs::JointState& command) { ++commands, joint1 = command.position.at(0); });
  f.node.create_timer(0.05, [&] {
    msgs::JointState now;
    now.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}, now.position = {0.0, 0.0, 0.0, 0.0, 0.0};
    f.node.publish("joint_states", now);
  });
  CHECK(!f.until([] { return false; }, 700));
  double worst = 0.0;
  const auto timed = [&](auto what) {
    const srf_viz::testing::Waited pressed;
    what();
    worst = std::max(worst, pressed.ms());
  };
  auto* slider = f.window.findChildren<QSlider*>().at(0);
  for (int degrees = 1; degrees <= 20; ++degrees) timed([&] { slider->setValue(degrees); QApplication::processEvents(); });
  CHECK(f.until([&] { return switches == 1; }));
  for (int degrees = 21; degrees <= 30; ++degrees) timed([&] { slider->setValue(degrees); QApplication::processEvents(); });
  CHECK(!f.until([&] { return switches > 1 || commands > 0; }, 400));  // 컨트롤러를 바꾸기 전에는 보내지 않는다
  CHECK(slider->value() == 30);                                       // joint_states 가 되돌리지 않는다
  silent = false;
  CHECK(f.until([&] { return joint1 > 0.5; }));  // 30° = 0.52 rad
  CHECK(switches.load() == 1);

  silent = true;  // 자세 (토크 → 컨트롤러 → 목표) 대신 토크: 답 없는 중에 멈춘다
  timed([&] { f.button("Torque on")->click(); });
  CHECK(f.until([&] { return torques == 1; }));
  timed([&] { slider->setValue(60); });
  const int before = commands;
  timed([&] { f.button("Stop arm")->click(); });
  CHECK(f.until([&] { return stops == 1; }, 1000));
  silent = false;
  CHECK(f.until([&] { return f.shows("Stop arm: held"); }));  // 이 로봇은 서비스를 하나씩 한다
  CHECK(!f.until([&] { return commands != before; }, 500));  // 멈춘 뒤 앞의 슬라이더로 움직이지 않는다
  std::printf("worst %.1f ms\n", worst);
  CHECK(worst < 500.0);
}

// 구동기를 다시 켜면 토크가 꺼져 있다: 그 사이 팔 멈추기를 눌러도 토크는 다시 켠다 (팔이 늘어지지 않게)
TEST(qt_reset_switches_the_torque_on_again_after_stop_arm) {
  srf_manipulation::register_codecs();
  Fixture f;
  std::atomic<bool> silent{true};
  std::atomic<int> resets{0}, torques{0};
  srf_engine::Node other{f.robot, "other"};
  f.node.create_service<srf_manipulation::ArmResetRequest, srf_manipulation::ArmResetResponse>("arm/reset", [&](const srf_manipulation::ArmResetRequest&) {
    ++resets;
    while (silent) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    return srf_manipulation::ArmResetResponse{true, "arm reset"};
  });
  other.create_service<msgs::SetBoolRequest, msgs::SetBoolResponse>("arm/set_torque", [&](const msgs::SetBoolRequest& request) {
    torques += request.data ? 1 : 0;
    return msgs::SetBoolResponse{true, ""};
  });
  CHECK(!f.until([] { return false; }, 500));
  f.button("Reset (AR)")->click();
  CHECK(f.until([&] { return resets == 1; }));
  f.button("Stop arm")->click();
  silent = false;
  CHECK(!f.until([&] { return torques > 0; }, 1000));  // 다시 켜지는 2 초
  CHECK(f.until([&] { return torques == 1 && f.button("Reset (AR)")->isEnabled(); }));
}

// 슬라이더로 가는 중에 E-STOP 이 걸렸다가 바로 풀려도 남은 길을 이어 가지 않는다. 걸린 동안 끌어도 시작하지 않는다
TEST(qt_sliders_do_not_go_on_after_the_e_stop_is_released) {
  Fixture f;
  std::atomic<int> commands{0};
  std::atomic<double> joint1{0.0};
  f.node.subscribe<msgs::JointState>("arm_joint_command", [&](const msgs::JointState& command) { ++commands, joint1 = command.position.at(0); });
  f.node.create_timer(0.05, [&] {
    msgs::JointState now;
    now.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}, now.position = {joint1, 0.0, 0.0, 0.0, 0.0};
    f.node.publish("joint_states", now);
  });
  const auto e_stop = [&](bool on) { std::thread([&] { f.node.publish("hardware/e_stop_level", msgs::String{on ? "0" : ""}, srf_engine::QOS_LATCHED); }).join(); };  // 이 스레드에서 내면 ★ 에게만 간다
  auto* slider = f.window.findChildren<QSlider*>().at(0);
  CHECK(!f.until([] { return false; }, 700));
  slider->setValue(120);
  CHECK(f.until([&] { return commands > 5; }));
  e_stop(true);
  CHECK(!f.until([] { return false; }, 100));
  e_stop(false);
  CHECK(!f.until([] { return false; }, 300));  // 벌써 보낸 것
  int before = commands;
  CHECK(!f.until([&] { return commands != before; }, 1000));
  CHECK(joint1 < 1.5);  // 120° = 2.1 rad 에 닿지 않았다

  e_stop(true);
  CHECK(!f.until([] { return false; }, 200));
  slider->setValue(-60);
  CHECK(!f.until([&] { return commands != before; }, 500));
  e_stop(false);
  CHECK(!f.until([&] { return commands != before; }, 700));
  slider->setValue(-30);  // 푼 뒤에 끌면 간다
  CHECK(f.until([&] { return commands > before; }));
}

// 로봇이 토크 켜기를 거절하면 까닭을 보이고 "켜짐" 으로 두지 않는다. 슬라이더도 토크 없이 목표를 보내지 않는다
TEST(qt_torque_that_the_robot_refuses_is_not_shown_as_on) {
  Fixture f;
  std::atomic<int> asked{0}, commands{0};
  f.node.create_service<msgs::SetBoolRequest, msgs::SetBoolResponse>("arm/set_torque", [&](const msgs::SetBoolRequest& request) {
    asked += request.data ? 1 : 0;
    return request.data ? msgs::SetBoolResponse{false, "joint2 is unknown"} : msgs::SetBoolResponse{true, ""};
  });
  f.node.subscribe<msgs::JointState>("arm_joint_command", [&](const msgs::JointState&) { ++commands; });
  f.node.create_timer(0.05, [&] {
    msgs::JointState now;
    now.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}, now.position = {0.0, 0.0, 0.0, 0.0, 0.0};
    f.node.publish("joint_states", now);
  });
  CHECK(!f.until([] { return false; }, 700));
  f.button("Torque on")->click();
  CHECK(f.until([&] { return f.button("Torque off") != nullptr && f.button("Torque off")->isEnabled(); }));
  f.button("Torque off")->click();
  CHECK(f.until([&] { return asked == 1 && f.shows("joint2 is unknown"); }));
  CHECK(f.button("Torque off") != nullptr);
  f.window.findChildren<QSlider*>().at(0)->setValue(40);
  CHECK(f.until([&] { return asked == 2; }));
  CHECK(!f.until([&] { return asked > 2 || commands > 0; }, 700));
  CHECK(f.button("Torque off") != nullptr);
}

int main(int argc, char** argv) {
  setenv("LC_ALL", "C", 1);
  setenv("XDG_CONFIG_HOME", "/tmp/srf_manipulation_viz_qt_tests_config", 1);  // not the settings of the user (~/.config/srf/viz.conf)
  setenv("QT_QPA_PLATFORM", "offscreen", 1);
  QApplication app(argc, argv);
  return srf_viz::testing::run_all(argc > 1 ? argv[1] : "") == 0 ? 0 : 1;
}
