#pragma once
// 계획 장면 (MoveIt PlanningScene 의 축소판): 팔이 이 자세로 있어도 되나 — 3D 지도 (ESDF 의 칸) · 못 본 곳 · 제 몸.
//   칸을 가르는 차례 (tests/arm-planning 에서 잰 규칙 그대로):
//     ① 지금 몸 (속까지) 과 둘레 1 칸 = 비었다  ② 물체 칸과 그 둘레 padding = 막힘 (전에 지나온 곳이어도)
//     ③ 못 본 칸 = unseen 대로: kFree 면 비었다 (막는 것은 본 물체뿐), kSweptFree 면 로봇 몸이 지나온 칸과 둘레 1 칸만 비었다, kBlocked 면 막힘
//   allowed 상자 안의 칸은 손 (SRDF 의 end_effector) 에게만 비었다 — 집을 물건. 상자 밖 물체의 여유는 상자 안에서도 막는다
//   쥔 물체는 모른다 (몸은 URDF 의 collision 뿐)
#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "srf_engine/math.hpp"
#include "srf_engine/urdf.hpp"
#include "srf_manipulation/joints.hpp"

namespace srf_manipulation {

// 제 몸의 링크끼리 두는 틈 (m, 4 mm 칸으로 올린다). 0 이면 겹칠 때만 닿은 것
struct SelfPadding {
  double all = 0.004;
  std::map<std::pair<std::string, std::string>, double> pairs;  // 이 쌍만 다르게 (이름의 차례는 상관없다)
};

// 궤적 최적화가 읽는 장면: 자세 하나의 충돌 비용을 GPU 에서도 구할 수 있게 납작하게 늘어놓은 것. 좌표는 지도 상자의 구석에서 잰다 (world 의 원점은 멀 수 있어 float 가 모자란다)
struct CollisionModel {
  std::vector<float> joints;     // 팔 관절마다 6: 팔 관절이 모두 0 일 때의 축 · 축 위의 점
  std::vector<float> spheres;    // 겉면 점 한 묶음마다 5: 가운데 · 반지름 · 팔 관절 몇 개를 따라 움직이나
  std::vector<float> grids;      // 거리장마다 19: distances 의 시작 · 칸 수 3 · 칸 크기 · 따라 움직이는 관절 수 · (팔 관절 0 의 좌표 → 칸 번호) 3 x 4 · 상자 밖이 막혔나. 0 번이 지도 (닿아도 되는 물체가 있으면 1 번은 손이 보는 지도)
  std::vector<float> distances;  // 막힌 데까지 (m, 속은 음수), x 가 먼저
  std::vector<float> pairs;      // 볼 것마다 4: 공 · 거리장 · 두어야 할 틈 · 그 앞에서부터 밀어내는 거리
};

// 로봇 겉면의 점 (URDF collision, 간격 4 mm 안팎) 과 링크마다의 속 (제 몸끼리 닿는지)
class RobotBody {
 public:
  // packages: package:// 를 푸는 표 (Context::packages()), srdf: robot_description_semantic 의 글 — disable_collisions 쌍은 보지 않는다. 못 읽은 메시는 warnings 에. self_padding 에 없는 링크 이름이 있으면 던진다
  RobotBody(const srf_engine::UrdfRobot& robot, const std::map<std::string, std::string>& packages, const std::string& srdf, const std::vector<std::string>& arm_joints, std::string& warnings, const SelfPadding& self_padding = {});

  using Matrix = std::array<double, 12>;  // 3 x 4, 행 먼저
  // 관절값: 이름 → 값을 이 몸의 차례로. 없는 관절은 0, 그리퍼 오른쪽 (없으면) 은 왼쪽과 같이
  [[nodiscard]] std::vector<double> values(const std::map<std::string, double>& joints) const;
  void set_arm(std::vector<double>& values, const Joints& q) const;
  [[nodiscard]] std::size_t arm_size() const { return arm_.size(); }
  [[nodiscard]] std::vector<Matrix> place(const srf_engine::msgs::Transform& world_from_root, const std::vector<double>& values) const;
  // f(점, 링크 번호) 가 false 면 그만둔다. arm_only: 팔 관절을 따라 움직이는 링크만.
  //   skip(가운데): 거기서 kGroupRadius 안의 점들 (한 묶음) 을 볼 것도 없으면 true
  static constexpr double kGroupRadius = 0.0261;  // 3 cm 정육면체의 반 대각선
  template <typename F, typename Skip>
  bool each(const std::vector<Matrix>& placed, bool arm_only, const F& f, const Skip& skip) const {
    for (std::size_t i = 0; i < links_.size(); ++i) {
      if (arm_only && !links_[i].moves) continue;
      for (const auto& g : links_[i].groups) {
        if (skip(moved(placed[i], g.center))) continue;
        for (std::size_t k = g.begin; k < g.end; ++k)
          if (const auto& p = links_[i].points[k]; !f(moved(placed[i], {p[0], p[1], p[2]}), i)) return false;
      }
    }
    return true;
  }
  template <typename F>
  bool each(const std::vector<Matrix>& placed, bool arm_only, const F& f) const {
    return each(placed, arm_only, f, [](const std::array<double, 3>&) { return false; });
  }
  [[nodiscard]] static std::array<double, 3> moved(const Matrix& m, const std::array<double, 3>& p) {
    return {m[0] * p[0] + m[1] * p[1] + m[2] * p[2] + m[3], m[4] * p[0] + m[5] * p[1] + m[6] * p[2] + m[7], m[8] * p[0] + m[9] * p[1] + m[10] * p[2] + m[11]};
  }
  [[nodiscard]] const std::string& link_name(std::size_t i) const { return links_[i].name; }
  [[nodiscard]] const std::string& root() const { return links_.front().name; }
  using Pairs = std::vector<std::pair<std::size_t, std::size_t>>;
  // 닿은 링크 쌍. padded: 틈 (SelfPadding) 안까지 든 것도 (명령과 실제 관절이 조금 다르다), allowed: 보지 않을 쌍, first_only: 하나만 찾으면 된다
  [[nodiscard]] Pairs self_contacts(const std::vector<Matrix>& placed, bool padded, const Pairs& allowed = {}, bool first_only = false) const;
  // 두 링크 사이의 틈 (m, 4 mm 칸): 겹치면 0, 그 쌍의 SelfPadding 밖이면 그보다 크다
  [[nodiscard]] double gap(const std::vector<Matrix>& placed, const std::pair<std::size_t, std::size_t>& pair) const;
  // SRDF 의 end_effector 의 parent_link 와 그 group 의 링크인가 (물건을 집을 때 닿는 것)
  [[nodiscard]] bool is_hand(std::size_t i) const { return links_[i].hand; }
  [[nodiscard]] bool has_hand() const;
  // 공 · 관절 · 제 몸의 거리장 (지도의 거리장은 부르는 쪽이 grids 에 먼저 넣는다: 하나, 또는 손의 것까지 둘). placed: 팔 관절이 모두 0 인 자세, corner: 좌표의 원점, skip: 보지 않을 쌍
  void add_to(CollisionModel& model, const std::vector<Matrix>& placed, const std::array<double, 3>& corner, const Pairs& skip) const;

 private:
  struct Link {
    std::string name;
    int parent = -1, joint = -1;  // joint: values 의 번호 (고정이면 -1)
    bool prismatic = false, moves = false, hand = false;
    srf_engine::msgs::Transform origin;
    srf_engine::msgs::Vector3 axis;
    std::vector<std::array<float, 3>> points;  // 묶음 (3 cm 칸) 차례로
    struct Group {
      std::array<double, 3> center;
      std::size_t begin, end;
    };
    std::vector<Group> groups;
    // 속까지 찬 칸 (링크 좌표)
    std::array<int, 3> low{}, size{};
    std::vector<std::vector<std::uint8_t>> inside;  // [0] 속, [n] 속에서 n 칸 안까지
    std::array<double, 3> center{};
    double radius = 0.0;
  };
  [[nodiscard]] bool touches(const Link& a, const Matrix& from_a, const Link& b, const Matrix& from_b, std::size_t padding) const;
  std::vector<Link> links_;  // 부모가 먼저
  std::vector<std::string> joints_;
  std::vector<int> arm_;
  Pairs pairs_;
  std::vector<std::size_t> paddings_;  // pairs_ 의 차례로, 칸
};

// 로봇 몸이 지나온 칸 (world 좌표 / 칸 크기)
class SweptCells {
 public:
  explicit SweptCells(double voxel_size) : voxel_size_(voxel_size) {}
  void add(const std::array<double, 3>& p);
  void clear() { cells_.clear(); }
  void forget_beyond(const std::array<double, 3>& center, double radius);
  [[nodiscard]] std::size_t size() const { return cells_.size(); }
  [[nodiscard]] double voxel_size() const { return voxel_size_; }
  template <typename F>
  void each(const F& f) const {
    for (const auto key : cells_) f(cell(key));
  }

 private:
  [[nodiscard]] static std::array<int, 3> cell(std::uint64_t key);
  double voxel_size_;
  std::unordered_set<std::uint64_t> cells_;
};

class PlanningScene {
 public:
  enum class Cell : std::uint8_t { kUnseen, kFree, kOccupied };
  struct Map {  // 팔 둘레의 상자: 칸 번호 low 부터 size 개씩 (x 가 먼저), 번호 = floor(world 좌표 / voxel_size)
    std::array<int, 3> low{}, size{};
    double voxel_size = 0.01;
    std::vector<Cell> cells;
  };
  struct Box {  // world 좌표의 상자: 가운데 · 온 길이 (m)
    srf_engine::msgs::Transform center;
    std::array<double, 3> size{};
  };
  enum class Unseen { kBlocked, kSweptFree, kFree };

  PlanningScene(std::shared_ptr<const RobotBody> body, const Map& map, const SweptCells& swept, const srf_engine::msgs::Transform& world_from_root, std::vector<double> values, Unseen unseen, double padding, const std::vector<Box>& allowed = {});
  // 이 자세면 안 되는 까닭 (빈 글 = 된다). 시작 자세에 이미 닿아 있던 제 몸의 쌍은 허락한다
  [[nodiscard]] std::string why_invalid(const Joints& q) const;
  // 같은 규칙으로 막힌 칸까지의 거리와 몸 (공으로 줄인 것이라 why_invalid 와 조금 다르다: 길을 고르는 데만 쓰고 마지막은 why_invalid 로 본다)
  [[nodiscard]] CollisionModel collision_model() const;

 private:
  enum : std::uint8_t { kOpen, kObject, kUnseen };
  std::shared_ptr<const RobotBody> body_;
  std::array<int, 3> low_{}, size_{};
  double voxel_size_;
  std::vector<std::uint8_t> blocked_, near_;  // near_: 막힌 칸에서 reach_ 칸 안
  std::vector<std::uint8_t> hand_blocked_;    // 손이 보는 칸 (blocked_ 의 일부만 막혔다). 닿아도 되는 물체가 없으면 비었다
  int reach_;
  srf_engine::msgs::Transform world_from_root_;
  std::vector<double> values_;
  RobotBody::Pairs allowed_, close_;  // 시작 자세에 이미 닿아 있던 쌍 · 여유 안에 들어 있던 쌍 (이것은 여유 없이 본다)
};

}  // namespace srf_manipulation
