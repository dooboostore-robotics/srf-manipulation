// 두 팔이 서로 닿나: 가는 길의 가운데에서도, 틈 안에서 시작해도
#include <stdexcept>
#include <string>

#include "srf_manipulation/self_collision.hpp"
#include "test_framework.hpp"

namespace {
using srf_manipulation::Pose;
using srf_manipulation::SelfCollision;

// 40 cm 떨어진 두 어깨에서 30 cm 막대가 수평으로 돈다. 0 이면 둘 다 앞으로 (나란히), 서로 안으로 돌면 부딪힌다. slide: 오른팔을 옆으로 민다
const std::string kUrdf = R"(<robot name="two"><link name="base"><collision><geometry><box size="0.05 0.3 0.05"/></geometry></collision></link>
  <link name="left"><collision><origin xyz="0.2 0 0"/><geometry><box size="0.3 0.04 0.04"/></geometry></collision></link>
  <link name="rail"/><link name="right"><collision><origin xyz="0.2 0 0"/><geometry><box size="0.3 0.04 0.04"/></geometry></collision></link>
  <joint name="l" type="revolute"><parent link="base"/><child link="left"/><origin xyz="0 0.2 0"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint>
  <joint name="slide" type="prismatic"><parent link="base"/><child link="rail"/><origin xyz="0 -0.2 0"/><axis xyz="0 1 0"/><limit lower="0" upper="0.4"/></joint>
  <joint name="r" type="revolute"><parent link="rail"/><child link="right"/><axis xyz="0 0 1"/><limit lower="-3" upper="3"/></joint></robot>)";
const SelfCollision& two() {
  static const SelfCollision body(kUrdf, "", {}, {.all = 0.02, .pairs = {}});
  return body;
}
std::string go(const Pose& from, const Pose& to) {
  SelfCollision::Watch watch(two(), from);
  return SelfCollision::along(watch, from, to);
}
}  // namespace

SRF_TEST(self_collision_finds_the_other_arm_on_the_way) {
  CHECK_EQ(std::string(), go({{"l", 0}, {"r", 0}}, {{"l", 1.0}, {"r", -1.0}}));  // 밖으로
  CHECK(go({{"l", 0}, {"r", 0}}, {{"l", -1.0}, {"r", 1.0}}).find("left") != std::string::npos);
  // 끝은 둘 다 비었는데 가는 길에 부딪힌다: 오른팔이 안쪽으로 누워 있다
  CHECK_EQ(std::string(), go({{"l", 1.0}, {"r", 0.9}}, {{"l", 0.9}, {"r", 0.9}}));
  CHECK(!go({{"l", 1.0}, {"r", 0.9}}, {{"l", -2.6}, {"r", 0.9}}).empty());
}

SRF_TEST(self_collision_keeps_the_gap_and_lets_an_arm_only_leave_it) {
  // 나란한 두 막대 (굵기 4 cm): 가운데 사이가 40 cm - slide
  CHECK_EQ(std::string(), go({{"slide", 0.0}}, {{"slide", 0.33}}));          // 틈 3 cm
  CHECK(go({{"slide", 0.33}}, {{"slide", 0.35}}).find("mm") != std::string::npos);  // 1 cm
  CHECK_EQ(std::string(), go({{"slide", 0.35}}, {{"slide", 0.30}}));         // 틈 안에서 시작해 떨어진다
  CHECK(!go({{"slide", 0.345}}, {{"slide", 0.36}}).empty());                 // 더 다가가지는 못한다
  SelfCollision::Watch watch(two(), {{"slide", 0.35}});
  CHECK_EQ(std::string(), SelfCollision::along(watch, {{"slide", 0.35}}, {{"slide", 0.30}}));
  CHECK(!SelfCollision::along(watch, {{"slide", 0.30}}, {{"slide", 0.35}}).empty());  // 떨어진 뒤에는 처음 자리로도 못 돌아온다
}

// 떨어진 팔이 다른 팔에 기대어 있을 때: 겹친 틈은 늘 0 이라 틈만 보면 끝없이 밀 수 있다
SRF_TEST(self_collision_lets_arms_that_touch_only_come_apart) {
  CHECK_EQ(std::string(), go({{"slide", 0.365}}, {{"slide", 0.30}}));                            // 5 mm 겹친 데서 떨어진다
  CHECK(go({{"slide", 0.365}}, {{"slide", 0.40}}).find("come apart") != std::string::npos);      // 더 민다
  CHECK(!go({{"slide", 0.355}}, {{"slide", 0.40}}).empty());                                     // 닿을 듯한 데서 시작해도
  CHECK_EQ(std::string(), go({{"slide", 0.365}}, {{"slide", 0.365}, {"l", 0.0}}));               // 가만히 있는 것은 된다
  // 서로 닿은 채 두 원점이 거의 안 움직이는 회전: 오른쪽 막대가 왼쪽 막대의 축 옆에서 돈다
  CHECK(go({{"slide", 0.398}}, {{"slide", 0.398}, {"r", 0.5}}).find("come apart") != std::string::npos);
  SelfCollision::Watch watch(two(), {{"slide", 0.365}});  // 매 바퀴 조금씩 밀어도 모인다
  std::string why;
  for (double slide = 0.365; slide < 0.40 && why.empty(); slide += 0.0005) why = watch.step({{"slide", slide}});
  CHECK(!why.empty());
}

SRF_TEST(self_collision_refuses_a_body_with_holes) {
  const std::string mesh = R"(<robot name="x"><link name="a"><collision><geometry><mesh filename="package://none/a.stl"/></geometry></collision></link><link name="b"/>
    <joint name="j" type="revolute"><parent link="a"/><child link="b"/><limit lower="0" upper="1"/></joint></robot>)";
  CHECK_THROWS_AS(SelfCollision(mesh, "", {}), std::runtime_error);
  CHECK_THROWS_AS(SelfCollision(R"(<robot name="x"><link name="a"/><link name="b"/><joint name="j" type="revolute"><parent link="a"/><child link="b"/><limit lower="0" upper="1"/></joint></robot>)", "", {}), std::runtime_error);
}
