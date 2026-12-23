#pragma once
// 계획 장면 (MoveIt PlanningScene 의 축소판): 팔이 이 자세로 있어도 되나 — 3D 지도 (ESDF 의 칸) · 못 본 곳 · 제 몸.
//   칸을 가르는 차례 (tests/arm-planning 에서 잰 규칙 그대로):
//     ① 지금 몸 (속까지) 과 둘레 1 칸 = 비었다  ② 물체 칸과 그 둘레 padding = 막힘 (전에 지나온 곳이어도)
//     ③ 못 본 칸 = 막힘. unseen = kSweptFree 면 로봇 몸이 지나온 칸과 둘레 1 칸만 비었다고 본다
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

namespace srf_manipulation {

// 제 몸의 링크끼리 두는 틈 (m, 4 mm 칸으로 올린다). 0 이면 겹칠 때만 닿은 것
struct SelfPadding {
  double all = 0.004;
  std::map<std::pair<std::string, std::string>, double> pairs;  // 이 쌍만 다르게 (이름의 차례는 상관없다)
};

// 로봇 겉면의 점 (URDF collision, 간격 4 mm 안팎) 과 링크마다의 속 (제 몸끼리 닿는지)
class RobotBody {
 public:
  // packages: package:// 를 푸는 표 (Context::packages()), srdf: robot_description_semantic 의 글 — disable_collisions 쌍은 보지 않는다. 못 읽은 메시는 warnings 에. self_padding 에 없는 링크 이름이 있으면 던진다
  RobotBody(const srf_engine::UrdfRobot& robot, const std::map<std::string, std::string>& packages, const std::string& srdf, const std::vector<std::string>& arm_joints, std::string& warnings, const SelfPadding& self_padding = {});

  using Matrix = std::array<double, 12>;  // 3 x 4, 행 먼저
  // 관절값: 이름 → 값을 이 몸의 차례로. 없는 관절은 0, 그리퍼 오른쪽 (없으면) 은 왼쪽과 같이
  [[nodiscard]] std::vector<double> values(const std::map<std::string, double>& joints) const;
  void set_arm(std::vector<double>& values, const std::array<double, 4>& q) const;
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

 private:
  struct Link {
    std::string name;
    int parent = -1, joint = -1;  // joint: values 의 번호 (고정이면 -1)
    bool prismatic = false, moves = false;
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
  std::array<int, 4> arm_{};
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
  enum class Unseen { kBlocked, kSweptFree, kIgnored };  // kIgnored: 둘러보기만 쓴다 (못 본 곳을 지나야 볼 수 있다)

  PlanningScene(std::shared_ptr<const RobotBody> body, const Map& map, const SweptCells& swept, const srf_engine::msgs::Transform& world_from_root, std::vector<double> values, Unseen unseen, double padding);
  // 이 자세면 안 되는 까닭 (빈 글 = 된다). 시작 자세에 이미 닿아 있던 제 몸의 쌍은 허락한다
  [[nodiscard]] std::string why_invalid(const std::array<double, 4>& q) const;

 private:
  enum : std::uint8_t { kOpen, kObject, kUnseen };
  std::shared_ptr<const RobotBody> body_;
  std::array<int, 3> low_{}, size_{};
  double voxel_size_;
  std::vector<std::uint8_t> blocked_, near_;  // near_: 막힌 칸에서 reach_ 칸 안
  int reach_;
  srf_engine::msgs::Transform world_from_root_;
  std::vector<double> values_;
  RobotBody::Pairs allowed_, close_;  // 시작 자세에 이미 닿아 있던 쌍 · 여유 안에 들어 있던 쌍 (이것은 여유 없이 본다)
};

}  // namespace srf_manipulation
