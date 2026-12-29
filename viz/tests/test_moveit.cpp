// MoveIt 화면 시험: 글 규칙 (moveit_state · 상태 뜻 · 옆면 반지름) · 화면 시나리오 (플래너 고르기 · 계획만 · 실행 · 취소 · 실패 까닭 · 둘러보기는 먼저 묻는다 · 정지)
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>
#include <tuple>
#include <vector>

#include "core/moveit_text.hpp"
#include "tui/moveit_plugin.hpp"
#include "srf_engine/action/action_server.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/qos.hpp"
#include "srf_manipulation/msgs.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/testing/tui_driver.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
namespace msgs = srf_engine::msgs;
namespace rcl = srf_engine::msgs::rcl_interfaces;
namespace manip = srf_manipulation;

SRF_TEST(moveit_state_is_read_like_the_web_panel) {
  const auto state = manip::viz::parse_state("tcp=0.2,-0.1,0.15;pitch=-12.5;grip=10;points=3;index=1;executing=1;has_plan=1;err=0;touch=");
  CHECK(state.tcp.has_value());
  CHECK(std::abs((*state.tcp)[1] + 0.1) < 1e-9);
  CHECK(std::abs(state.pitch + 12.5) < 1e-9);
  CHECK(state.executing && state.has_plan && !state.error);
  CHECK_EQ(3, state.points);
  CHECK(!manip::viz::parse_state("tcp=-;executing=0").tcp.has_value());  // 손끝을 아직 모른다
  CHECK(!manip::viz::parse_state("tcp=nan,nan,nan;pitch=nan").tcp.has_value());
  CHECK(!state.rpy && state.frame == "base_link");
  const auto free = manip::viz::parse_state("tcp=0.2,-0.1,0.15;pitch=90;rpy=10,-20,30;frame=arm_base;grip=10");  // 관절이 4 개가 아닌 팔
  CHECK(free.rpy && (*free.rpy)[0] == 10.0 && (*free.rpy)[2] == 30.0);
  CHECK(free.pitch == -20.0 && free.frame == "arm_base");
}

SRF_TEST(moveit_status_tone_and_side_radius) {
  CHECK(manip::viz::status_tone("Plan failed: no IK") == srf_viz::core::Tone::Error);
  CHECK(manip::viz::status_tone("Plan OK: 61 pts") == srf_viz::core::Tone::Good);
  CHECK(manip::viz::status_tone("Waiting for joint_states") == srf_viz::core::Tone::Warn);
  // 목표가 (0.3, 0.4) 방향이면 그 방향의 거리는 0.5 · 방향에 수직인 0.5 만큼 옆은 거리 0
  const double yaw = std::atan2(0.4, 0.3);
  CHECK(std::abs(manip::viz::radius_along(0.3, 0.4, yaw) - 0.5) < 1e-9);
  CHECK(std::abs(manip::viz::radius_along(-0.4, 0.3, yaw)) < 1e-9);
}

// 가짜 앱 (move_group): move_action (목표를 기록 · 실패 · 오래 걸림 · 취소를 시험이 고른다), 플래너 목록, 3D 지도를 읽는지, 둘러보기, 정지
class FakeMoveGroup {
 public:
  explicit FakeMoveGroup(srf_engine::Context& context)
      : node_(context, "fake_app", {{"node_diagnostics_period", 0.0}}),
        action_(context, manip::MOVE_ACTION,
                [this](auto& handle) {
                  {
                    std::lock_guard<std::mutex> lock(mutex_);
                    goals_.push_back(handle.goal());
                  }
                  manip::MoveGroupResult result;
                  if (fail_next.exchange(false)) {
                    result.error_code = manip::MoveGroupResult::PLANNING_FAILED;
                    result.error_msg = "target out of reach";
                    return result;
                  }
                  if (hang && !handle.goal().plan_only) {
                    ++running;
                    while (!handle.is_cancel_requested() && !stop) std::this_thread::sleep_for(5ms);
                    --running;
                    result.error_code = manip::MoveGroupResult::CANCELLED;
                    result.error_msg = "cancelled by the test";
                  }
                  return result;
                }),
        planners_(node_.create_service<msgs::String, msgs::String>("moveit_planner/list_plugins", [this](const msgs::String&) {
          std::lock_guard<std::mutex> lock(mutex_);
          return msgs::String{R"({"current":")" + planner_ + R"(","loaded":[],"available":[{"type":"arm/ByLine","description":"a line"},{"type":"arm/RRTConnect","description":"a tree"},{"type":"arm/Broken","description":"none"}]})"};
        })),
        set_planner_(node_.create_service<msgs::String, msgs::String>("moveit_planner/set_plugin", [this](const msgs::String& request) {
          if (request.data == "arm/Broken") return msgs::String{R"({"ok":false,"error":"no such device"})"};
          choose(request.data);
          return msgs::String{R"({"ok":true})"};
        })),
        params_(node_.create_service<rcl::GetParametersRequest, rcl::GetParametersResponse>("moveit_planner/get_parameters", [](const rcl::GetParametersRequest&) {
          rcl::ParameterValue poses;
          poses.string_array_value = {"home"};
          rcl::ParameterValue world;
          world.bool_value = true;  // 3D 지도를 읽는다 → 둘러보기가 보인다
          return rcl::GetParametersResponse{{poses, world}};
        })),
        look_(node_.create_service<msgs::SetBoolRequest, msgs::SetBoolResponse>("move_group/look_around", [this](const msgs::SetBoolRequest& request) {
          std::lock_guard<std::mutex> lock(mutex_);
          looks_.push_back(request.data);
          return msgs::SetBoolResponse{true, "started"};
        })),
        arm_stop_(node_.create_service<msgs::TriggerRequest, msgs::TriggerResponse>("arm/stop", [this](const msgs::TriggerRequest&) {
          ++stops;
          return msgs::TriggerResponse{true, "held"};
        })) {
    node_.subscribe<msgs::String>("trajectory_execution_event", [this](const msgs::String&) { ++events; });
  }
  ~FakeMoveGroup() { stop = true; }

  std::vector<manip::MoveGroupGoal> goals() {
    std::lock_guard<std::mutex> lock(mutex_);
    return goals_;
  }
  std::vector<bool> looks() {
    std::lock_guard<std::mutex> lock(mutex_);
    return looks_;
  }
  std::string planner() {
    std::lock_guard<std::mutex> lock(mutex_);
    return planner_;
  }
  void choose(const std::string& type) {  // 다른 화면이 바꾼 것도 이것
    std::lock_guard<std::mutex> lock(mutex_);
    planner_ = type;
  }
  void publish_state(const std::string& text) { node_.publish("moveit_state", msgs::String{text}, srf_engine::QOS_DEFAULT); }  // 앱이 내는 QoS 와 같다 (웹 · Qt 패널도 기본)

  std::atomic<bool> hang{false}, stop{false}, fail_next{false};
  std::atomic<int> running{0}, stops{0}, events{0};  // events: trajectory_execution_event

 private:
  srf_engine::Node node_;
  srf_engine::ActionServer<manip::MoveGroupGoal, manip::MoveGroupFeedback, manip::MoveGroupResult> action_;
  std::mutex mutex_;
  std::string planner_ = "arm/ByLine";
  srf_engine::ServiceServer planners_, set_planner_, params_, look_, arm_stop_;
  std::vector<manip::MoveGroupGoal> goals_;
  std::vector<bool> looks_;
};

template <class Pred>
bool until(srf_viz::tui::TuiDriver& drive, Pred pred) {
  for (int i = 0; i < 400; ++i) {
    drive.draw();
    if (pred()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

SRF_TEST(moveit_screen_plans_executes_cancels_and_asks_before_looking_around) {
  srf_engine::Context context;
  FakeMoveGroup fake(context);
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<manip::viz::MoveitTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 170, 40);  // 상태 칸의 값이 잘리지 않게 넓게
  const std::string idle_state = "tcp=0.2,0,0.1;pitch=0;grip=10;points=0;index=0;executing=0;has_plan=0;err=0;touch=";
  drive.open_tab("m");  // 팔 계획 화면 (상태 칸은 이 화면에서만 그려진다)
  CHECK(until(drive, [&] { return drive.shows("Arm planning") && drive.shows("Look around the arm"); }));  // 둘러보기는 3D 지도를 읽는 앱에만
  // 앱과 이어지기 전에 보낸 것은 버려지니 보일 때까지 되풀이한다. 목표는 손끝에서 시작
  CHECK(until(drive, [&] { fake.publish_state(idle_state); return drive.shows("0.20 0.00 0.10 m"); }));  // 목표는 손끝에서 시작

  CHECK(until(drive, [&] { return drive.shows("ByLine"); }));  // 지금 것은 앱이 말한다
  drive.press("p").press("down").press("enter");  // 플래너: ByLine (지금 것) · RRTConnect · Broken → 앱의 것을 바꾼다
  CHECK(until(drive, [&] { return fake.planner() == "arm/RRTConnect" && drive.shows("RRTConnect"); }));

  drive.press("m");  // 계획만: 실행은 안 한다
  CHECK(until(drive, [&] { return fake.goals().size() == 1; }));
  auto goal = fake.goals().back();
  CHECK(goal.plan_only);
  CHECK(goal.planner_id.empty());  // 앱이 지금 쓰는 플래너로
  CHECK(std::abs(goal.target_pose.pose.position.x - 0.2) < 1e-9);
  CHECK(std::abs(goal.target_pose.pose.position.z - 0.1) < 1e-9);
  CHECK(goal.cartesian && goal.grip < 0.0 && std::abs(goal.speed - 1.0) < 1e-9);
  CHECK(until(drive, [&] { return drive.shows("plan ready"); }));

  drive.press("e");  // 목표 · 설정 창: x 를 0.3 으로
  CHECK(until(drive, [&] { return drive.shows("Target and settings"); }));
  for (int i = 0; i < 3; ++i) drive.press("backspace");
  drive.type("0.3").press("enter");
  CHECK(until(drive, [&] { return drive.shows("0.30 0.00 0.10 m"); }));

  drive.press("g");  // 실행: 계획 + 움직임을 한 goal 로 (plan_only 거짓)
  CHECK(until(drive, [&] { return fake.goals().size() == 2; }));
  goal = fake.goals().back();
  CHECK(!goal.plan_only);
  CHECK(std::abs(goal.target_pose.pose.position.x - 0.3) < 1e-9);
  CHECK(goal.planner_id.empty());  // 앱이 지금 쓰는 플래너로
  CHECK(until(drive, [&] { return drive.shows("Motion done"); }));

  fake.hang = true;  // 오래 걸리는 실행 → 취소
  drive.press("g");
  CHECK(until(drive, [&] { return fake.running.load() == 1; }));
  drive.press("u");
  CHECK(until(drive, [&] { return drive.shows("cancelled by the test"); }));
  CHECK(drive.shows("error_code 5"));
  fake.hang = false;

  fake.fail_next = true;  // 실패한 까닭이 보인다
  drive.press("m");
  CHECK(until(drive, [&] { return drive.shows("target out of reach"); }));
  CHECK(drive.shows("error_code 3"));

  drive.press("w");  // 둘러보기: 먼저 묻는다
  CHECK(until(drive, [&] { return drive.shows("The arm will move"); }));
  drive.press("n");
  std::this_thread::sleep_for(50ms);
  CHECK(fake.looks().empty());  // 아니오 → 가지 않는다
  drive.press("w").press("y");
  CHECK(until(drive, [&] { return fake.looks().size() == 1; }));
  CHECK(fake.looks().front());

  drive.press("x");  // 정지: stop 토픽 + arm/stop
  CHECK(until(drive, [&] { return drive.shows("Stop sent"); }));
  CHECK_EQ(1, fake.stops.load());
}

// 관절이 7 개인 팔: 비틀기 · 좌우도 고르고, 목표는 그 팔의 틀로 간다
SRF_TEST(moveit_screen_turns_the_tip_of_an_arm_that_turns_any_way) {
  srf_engine::Context context;
  FakeMoveGroup fake(context);
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<manip::viz::MoveitTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 170, 40);
  drive.open_tab("m");
  CHECK(until(drive, [&] { return drive.shows("Arm planning"); }));
  drive.press("m");  // 팔이 말하기 전: 보내지 않는다
  CHECK(until(drive, [&] { return drive.shows("waiting for the TCP"); }));
  CHECK(fake.goals().empty());
  CHECK(until(drive, [&] { fake.publish_state("tcp=0.2,0.3,0.1;pitch=20;rpy=10,20,-60;frame=arm_base;grip=10;points=0;index=0;executing=0;has_plan=0;err=0;touch="); return drive.shows("10° 20° -60°"); }));
  drive.press("e");
  CHECK(until(drive, [&] { return drive.shows("Roll (°)") && drive.shows("Yaw (°)"); }));
  drive.press("esc").press("m");
  CHECK(until(drive, [&] { return fake.goals().size() == 1; }));
  if (fake.goals().empty()) return;
  const auto goal = fake.goals().back();
  CHECK_EQ(std::string("arm_base"), goal.target_pose.header.frame_id);
  const auto want = srf_engine::math::from_rpy(10 * manip::viz::kPi / 180, 20 * manip::viz::kPi / 180, -60 * manip::viz::kPi / 180);
  const auto& got = goal.target_pose.pose.orientation;
  CHECK(std::abs(got.x * want.x + got.y * want.y + got.z * want.z + got.w * want.w) > 1.0 - 1e-6);
}

SRF_TEST(moveit_screen_shows_the_planner_the_app_uses) {
  srf_engine::Context context;
  FakeMoveGroup fake(context);
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<manip::viz::MoveitTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 170, 40);
  drive.open_tab("m");
  CHECK(until(drive, [&] { return drive.shows("ByLine") && !drive.shows("RRTConnect"); }));
  drive.press("p").press("down").press("down").press("enter");  // Broken: 거절되면 까닭이 보이고 지금 것이 남는다
  CHECK(until(drive, [&] { return drive.shows("Not switched: no such device"); }));
  CHECK_EQ(std::string("arm/ByLine"), fake.planner());
  fake.choose("arm/RRTConnect");  // 다른 화면이 바꿨다
  CHECK(until(drive, [&] { return drive.shows("RRTConnect"); }));
}

// 팔 달린 App 이 둘: 정지는 기준 ★ 에게만 가고, 앞 팔에 적은 목표는 다음 팔에게 가지 않는다
SRF_TEST(moveit_screen_stops_the_arm_of_the_reference_app) {
  const auto options = [](const char* name) {
    srf_engine::Context::Options o;
    o.name = o.network.name = name, o.network.host = "127.0.0.1", o.network.port = 0, o.network.announce = false, o.network.security = false;
    return o;
  };
  srf_engine::Context one(options("robot1")), two(options("robot2"));
  FakeMoveGroup first(one), second(two);
  auto o = options("viz");
  o.network.add_server("127.0.0.1", one.peer_network()->port());
  o.network.add_server("127.0.0.1", two.peer_network()->port());
  srf_engine::Context context(o);
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<manip::viz::MoveitTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 170, 40);
  drive.open_tab("m");
  CHECK(until(drive, [&] { first.publish_state("tcp=0.2,0,0.1"), second.publish_state("tcp=0.2,0,0.1"); return app.robots().names().size() == 2; }));
  for (const auto& [name, fake, other] : {std::tuple{"robot1", &first, &second}, {"robot2", &second, &first}}) {
    for (const auto& known : app.robots().names()) if (known.starts_with(name)) app.robots().set_focus(known);
    const int stops = fake->stops, events = fake->events, other_stops = other->stops, other_events = other->events;
    drive.press("x");
    CHECK(until(drive, [&, fake = fake] { return fake->stops == stops + 1 && fake->events == events + 1; }));
    std::this_thread::sleep_for(200ms);
    CHECK_EQ(other_stops, other->stops.load());
    CHECK_EQ(other_events, other->events.load());
  }

  const auto look_at = [&](const std::string& name) { for (const auto& known : app.robots().names()) if (known.starts_with(name)) app.robots().set_focus(known); };
  look_at("robot1");
  drive.press("c").press("e");  // robot1 의 목표를 고친다
  CHECK(until(drive, [&] { return drive.shows("Target and settings"); }));
  for (int i = 0; i < 3; ++i) drive.press("backspace");
  drive.type("0.3").press("enter");
  CHECK(until(drive, [&] { return drive.shows("0.30 0.00 0.10 m"); }));
  look_at("robot2");
  drive.press("g");  // 바꾸자마자: robot2 의 지금 자리거나, 아직 모르면 아무것도 안 간다
  CHECK(until(drive, [&] {
    second.publish_state("tcp=0.12,0,0.1");
    if (second.goals().empty()) drive.press("g");
    return !second.goals().empty();
  }));
  CHECK(first.goals().empty());
  for (const auto& goal : second.goals()) CHECK(std::abs(goal.target_pose.pose.position.x - 0.3) > 0.05);
}
