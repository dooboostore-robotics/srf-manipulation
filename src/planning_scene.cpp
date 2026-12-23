#include "srf_manipulation/planning_scene.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

#include "srf_engine/app_config.hpp"

namespace srf_manipulation {
namespace {

using V3 = std::array<double, 3>;
using Triangle = std::array<V3, 3>;
constexpr double kInside = 0.004;  // 링크마다의 속을 담는 칸 (m)
constexpr double kGroup = 0.03;    // 점을 묶는 칸 (m) — RobotBody::kGroupRadius

// STL (binary · ASCII). 못 읽으면 빈 것
std::vector<Triangle> read_stl(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  const std::string data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  std::vector<Triangle> out;
  std::uint32_t n = 0;
  if (data.size() >= 84) std::memcpy(&n, data.data() + 80, 4);
  if (data.size() >= 84 && data.size() == 84 + std::size_t{n} * 50) {
    for (std::uint32_t i = 0; i < n; ++i) {
      float f[9];
      std::memcpy(f, data.data() + 84 + std::size_t{i} * 50 + 12, sizeof(f));
      out.push_back({V3{f[0], f[1], f[2]}, V3{f[3], f[4], f[5]}, V3{f[6], f[7], f[8]}});
    }
    return out;
  }
  std::istringstream text(data);
  std::string word;
  std::vector<V3> v;
  while (text >> word)
    if (word == "vertex") {
      V3 p{};
      if (text >> p[0] >> p[1] >> p[2]) v.push_back(p);
      if (v.size() == 3) out.push_back({v[0], v[1], v[2]}), v.clear();
    }
  return out;
}

void add_quad(std::vector<Triangle>& out, const V3& a, const V3& b, const V3& c, const V3& d) { out.push_back({a, b, c}), out.push_back({a, c, d}); }

std::vector<Triangle> triangles_of(const srf_engine::UrdfGeometry& g, const std::map<std::string, std::string>& packages, std::string& warnings) {
  using G = srf_engine::UrdfGeometryType;
  std::vector<Triangle> out;
  if (g.type == G::Mesh) {
    const auto path = srf_engine::resolve_package_uri(packages, g.filename);
    if (path) out = read_stl(*path);
    if (out.empty()) warnings += "mesh " + g.filename + (path ? " 를 못 읽었다; " : " 의 패키지가 packages 에 없다; ");
    for (auto& t : out)
      for (auto& p : t)
        for (std::size_t k = 0; k < 3; ++k) p[k] *= g.scale[k];
  } else if (g.type == G::Box) {
    const double x = g.size[0] / 2, y = g.size[1] / 2, z = g.size[2] / 2;
    for (const double s : {-1.0, 1.0}) {
      add_quad(out, {s * x, -y, -z}, {s * x, y, -z}, {s * x, y, z}, {s * x, -y, z});
      add_quad(out, {-x, s * y, -z}, {x, s * y, -z}, {x, s * y, z}, {-x, s * y, z});
      add_quad(out, {-x, -y, s * z}, {x, -y, s * z}, {x, y, s * z}, {-x, y, s * z});
    }
  } else if (g.type == G::Cylinder || g.type == G::Sphere) {  // 층마다 고리: 원기둥은 두 층, 구는 위도 13 층
    constexpr int kAround = 24;
    std::vector<std::pair<double, double>> rings;  // 반지름 · 높이
    if (g.type == G::Cylinder) rings = {{0.0, -g.length / 2}, {g.radius, -g.length / 2}, {g.radius, g.length / 2}, {0.0, g.length / 2}};
    else for (int i = 0; i <= 12; ++i) rings.emplace_back(g.radius * std::sin(srf_engine::math::kPi * i / 12), -g.radius * std::cos(srf_engine::math::kPi * i / 12));
    const auto at = [&](std::size_t r, int a) { const double t = 2.0 * srf_engine::math::kPi * a / kAround; return V3{rings[r].first * std::cos(t), rings[r].first * std::sin(t), rings[r].second}; };
    for (std::size_t r = 0; r + 1 < rings.size(); ++r)
      for (int a = 0; a < kAround; ++a) add_quad(out, at(r, a), at(r, a + 1), at(r + 1, a + 1), at(r + 1, a));
  }
  return out;
}

// 삼각형 위의 점을 spacing 이하 간격으로
template <typename F>
void sample(const Triangle& t, double spacing, const F& f) {
  const auto side = [&](std::size_t k) { return std::hypot(t[(k + 1) % 3][0] - t[k][0], t[(k + 1) % 3][1] - t[k][1], t[(k + 1) % 3][2] - t[k][2]); };
  const int n = 1 + static_cast<int>(std::max({side(0), side(1), side(2)}) / spacing);
  for (int u = 0; u <= n; ++u)
    for (int v = 0; u + v <= n; ++v) {
      const double s = static_cast<double>(u) / n, r = static_cast<double>(v) / n, q = 1.0 - s - r;
      f(V3{q * t[0][0] + s * t[1][0] + r * t[2][0], q * t[0][1] + s * t[1][1] + r * t[2][1], q * t[0][2] + s * t[1][2] + r * t[2][2]});
    }
}

std::size_t index_of(const std::array<int, 3>& size, int x, int y, int z) { return static_cast<std::size_t>(x) + static_cast<std::size_t>(size[0]) * (static_cast<std::size_t>(y) + static_cast<std::size_t>(size[1]) * static_cast<std::size_t>(z)); }
bool within(const std::array<int, 3>& size, int x, int y, int z) { return x >= 0 && y >= 0 && z >= 0 && x < size[0] && y < size[1] && z < size[2]; }

// 겉면 칸으로 둘러싸인 속까지 채운다
std::vector<std::uint8_t> filled(const std::vector<std::uint8_t>& shell, const std::array<int, 3>& size) {
  std::vector<std::uint8_t> out(shell.size(), 1);
  std::vector<std::array<int, 3>> queue;
  const auto visit = [&](int x, int y, int z) {
    if (!within(size, x, y, z)) return;
    const auto i = index_of(size, x, y, z);
    if (!shell[i] && out[i]) out[i] = 0, queue.push_back({x, y, z});
  };
  for (int z = 0; z < size[2]; ++z)
    for (int y = 0; y < size[1]; ++y)
      for (int x = 0; x < size[0]; ++x)
        if (x == 0 || y == 0 || z == 0 || x + 1 == size[0] || y + 1 == size[1] || z + 1 == size[2]) visit(x, y, z);
  for (std::size_t k = 0; k < queue.size(); ++k) {
    const auto c = queue[k];
    visit(c[0] - 1, c[1], c[2]), visit(c[0] + 1, c[1], c[2]), visit(c[0], c[1] - 1, c[2]), visit(c[0], c[1] + 1, c[2]), visit(c[0], c[1], c[2] - 1), visit(c[0], c[1], c[2] + 1);
  }
  return out;
}

// 축마다 cells 칸씩 부풀린다 (1 이면 26 이웃까지)
std::vector<std::uint8_t> grown(std::vector<std::uint8_t> mask, const std::array<int, 3>& size, int cells) {
  const std::array<std::size_t, 3> n{static_cast<std::size_t>(size[0]), static_cast<std::size_t>(size[1]), static_cast<std::size_t>(size[2])}, step{1, n[0], n[0] * n[1]};
  for (int k = 0; k < cells; ++k)
    for (std::size_t axis = 0; axis < 3; ++axis) {
      const auto in = mask;
      for (std::size_t i = 0; i < in.size(); ++i) {
        if (!in[i]) continue;
        const std::size_t at = i / step[axis] % n[axis];
        if (at > 0) mask[i - step[axis]] = 1;
        if (at + 1 < n[axis]) mask[i + step[axis]] = 1;
      }
    }
  return mask;
}

RobotBody::Matrix matrix(const srf_engine::msgs::Transform& t) {
  const auto x = srf_engine::math::rotate(t.rotation, {1, 0, 0}), y = srf_engine::math::rotate(t.rotation, {0, 1, 0}), z = srf_engine::math::rotate(t.rotation, {0, 0, 1});
  return {x.x, y.x, z.x, t.translation.x, x.y, y.y, z.y, t.translation.y, x.z, y.z, z.z, t.translation.z};
}

}  // namespace

RobotBody::RobotBody(const srf_engine::UrdfRobot& robot, const std::map<std::string, std::string>& packages, const std::string& srdf, const std::vector<std::string>& arm_joints, std::string& warnings, const SelfPadding& self_padding) {
  const auto cells_of = [](double padding) {
    if (!(padding >= 0.0 && padding <= 0.05)) throw std::invalid_argument("제 몸의 틈은 0 – 0.05 m 여야 한다");
    return static_cast<std::size_t>(std::ceil(padding / kInside - 1e-6));
  };
  std::size_t widest = cells_of(self_padding.all);
  std::map<std::pair<std::string, std::string>, std::size_t> paddings;
  for (const auto& [names, padding] : self_padding.pairs) {
    for (const auto& name : {names.first, names.second})
      if (robot.find_link(name) == nullptr) throw std::invalid_argument("제 몸의 틈: URDF 에 링크가 없다: " + name);
    widest = std::max(widest, paddings[std::minmax(names.first, names.second)] = cells_of(padding));
  }
  // 부모가 먼저 오게 늘어놓는다
  Link root;
  root.name = robot.root;
  links_.push_back(root);
  for (std::size_t i = 0; i < links_.size(); ++i)
    for (const auto& j : robot.joints) {
      if (j.parent != links_[i].name) continue;
      Link link;
      link.name = j.child, link.parent = static_cast<int>(i);
      link.origin = {{j.xyz[0], j.xyz[1], j.xyz[2]}, srf_engine::math::from_rpy(j.rpy[0], j.rpy[1], j.rpy[2])};
      link.axis = {j.axis[0], j.axis[1], j.axis[2]};
      link.prismatic = j.type == "prismatic";
      if (j.movable()) link.joint = static_cast<int>(joints_.size()), joints_.push_back(j.name);
      link.moves = links_[i].moves || std::find(arm_joints.begin(), arm_joints.end(), j.name) != arm_joints.end();
      links_.push_back(std::move(link));
    }
  if (arm_joints.size() != 4) throw std::invalid_argument("팔 관절은 4 개여야 한다");
  for (std::size_t k = 0; k < 4; ++k) {
    const auto at = std::find(joints_.begin(), joints_.end(), arm_joints[k]);
    if (at == joints_.end()) throw std::invalid_argument("URDF 에 관절이 없다: " + arm_joints[k]);
    arm_[k] = static_cast<int>(at - joints_.begin());
  }

  for (auto& link : links_) {
    std::vector<Triangle> shape;
    for (const auto& c : robot.find_link(link.name)->collisions) {
      const auto place = matrix({{c.xyz[0], c.xyz[1], c.xyz[2]}, srf_engine::math::from_rpy(c.rpy[0], c.rpy[1], c.rpy[2])});
      for (auto t : triangles_of(c.geometry, packages, warnings)) {
        for (auto& p : t) p = moved(place, p);
        shape.push_back(t);
      }
    }
    if (shape.empty()) continue;
    V3 low{1e9, 1e9, 1e9}, high{-1e9, -1e9, -1e9};
    std::set<std::array<int, 3>> taken;  // 4 mm 칸마다 점 하나
    std::map<std::array<int, 3>, std::vector<std::array<float, 3>>> groups;
    for (const auto& t : shape) {
      for (const auto& p : t)
        for (std::size_t k = 0; k < 3; ++k) low[k] = std::min(low[k], p[k]), high[k] = std::max(high[k], p[k]);
      sample(t, 0.003, [&](const V3& p) {
        if (taken.insert({static_cast<int>(std::floor(p[0] / 0.004)), static_cast<int>(std::floor(p[1] / 0.004)), static_cast<int>(std::floor(p[2] / 0.004))}).second)
          groups[{static_cast<int>(std::floor(p[0] / kGroup)), static_cast<int>(std::floor(p[1] / kGroup)), static_cast<int>(std::floor(p[2] / kGroup))}].push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
      });
    }
    for (const auto& [c, points] : groups) {
      link.groups.push_back({{(c[0] + 0.5) * kGroup, (c[1] + 0.5) * kGroup, (c[2] + 0.5) * kGroup}, link.points.size(), link.points.size() + points.size()});
      link.points.insert(link.points.end(), points.begin(), points.end());
    }
    for (std::size_t k = 0; k < 3; ++k) link.low[k] = static_cast<int>(std::floor(low[k] / kInside)) - 1 - static_cast<int>(widest), link.size[k] = static_cast<int>(std::floor(high[k] / kInside)) + 2 + static_cast<int>(widest) - link.low[k], link.center[k] = (low[k] + high[k]) / 2;
    link.radius = std::hypot(high[0] - low[0], high[1] - low[1], high[2] - low[2]) / 2;
    std::vector<std::uint8_t> shell(index_of(link.size, 0, 0, link.size[2]), 0);
    for (const auto& t : shape)
      sample(t, 0.002, [&](const V3& p) { shell[index_of(link.size, static_cast<int>(std::floor(p[0] / kInside)) - link.low[0], static_cast<int>(std::floor(p[1] / kInside)) - link.low[1], static_cast<int>(std::floor(p[2] / kInside)) - link.low[2])] = 1; });
    link.inside.push_back(filled(shell, link.size));
    for (std::size_t n = 0; n < widest; ++n) link.inside.push_back(grown(link.inside.back(), link.size, 1));
  }

  std::set<std::pair<std::string, std::string>> disabled;
  static const std::regex pattern(R"re(<disable_collisions\s+link1="([^"]+)"\s+link2="([^"]+)")re");
  for (auto it = std::sregex_iterator(srdf.begin(), srdf.end(), pattern); it != std::sregex_iterator(); ++it) disabled.insert(std::minmax(std::string((*it)[1]), std::string((*it)[2])));
  for (std::size_t i = 0; i < links_.size(); ++i)
    for (std::size_t j = i + 1; j < links_.size(); ++j)
      if ((links_[i].moves || links_[j].moves) && !links_[i].points.empty() && !links_[j].points.empty() && disabled.count(std::minmax(links_[i].name, links_[j].name)) == 0) {
        const auto own = paddings.find(std::minmax(links_[i].name, links_[j].name));
        pairs_.emplace_back(i, j), paddings_.push_back(own != paddings.end() ? own->second : cells_of(self_padding.all));
      }
}

std::vector<double> RobotBody::values(const std::map<std::string, double>& joints) const {
  std::vector<double> out(joints_.size(), 0.0);
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    auto at = joints.find(joints_[i]);
    if (at == joints.end() && joints_[i] == "gripper_right_joint") at = joints.find("gripper_left_joint");
    if (at != joints.end()) out[i] = at->second;
  }
  return out;
}

void RobotBody::set_arm(std::vector<double>& values, const std::array<double, 4>& q) const {
  for (std::size_t k = 0; k < 4; ++k) values[static_cast<std::size_t>(arm_[k])] = q[k];
}

std::vector<RobotBody::Matrix> RobotBody::place(const srf_engine::msgs::Transform& world_from_root, const std::vector<double>& values) const {
  std::vector<srf_engine::msgs::Transform> at(links_.size());
  std::vector<Matrix> out(links_.size());
  at[0] = world_from_root;
  for (std::size_t i = 0; i < links_.size(); ++i) {
    const auto& link = links_[i];
    if (link.parent >= 0) {
      at[i] = srf_engine::math::compose(at[static_cast<std::size_t>(link.parent)], link.origin);
      if (link.joint >= 0) {
        const double v = values[static_cast<std::size_t>(link.joint)];
        at[i] = srf_engine::math::compose(at[i], link.prismatic ? srf_engine::msgs::Transform{{link.axis.x * v, link.axis.y * v, link.axis.z * v}, {}} : srf_engine::msgs::Transform{{}, srf_engine::math::from_axis_angle(link.axis, v)});
      }
    }
    out[i] = matrix(at[i]);
  }
  return out;
}

bool RobotBody::touches(const Link& a, const Matrix& from_a, const Link& b, const Matrix& from_b, std::size_t padding) const {
  const auto& inside = b.inside[padding];
  // a 의 겉면 점이 b 의 속에. 묶음마다 b 의 상자에서 먼 것은 건너뛴다
  Matrix m;  // a 의 좌표 → b 의 좌표
  for (std::size_t r = 0; r < 3; ++r)
    for (std::size_t c = 0; c < 4; ++c) m[4 * r + c] = from_b[r] * (from_a[c] - (c == 3 ? from_b[3] : 0.0)) + from_b[4 + r] * (from_a[4 + c] - (c == 3 ? from_b[7] : 0.0)) + from_b[8 + r] * (from_a[8 + c] - (c == 3 ? from_b[11] : 0.0));
  for (const auto& g : a.groups) {
    const V3 center = moved(m, g.center);
    bool far = false;
    for (std::size_t k = 0; k < 3; ++k) far = far || center[k] + kGroupRadius < b.low[k] * kInside || center[k] - kGroupRadius > (b.low[k] + b.size[k]) * kInside;
    if (far) continue;
    for (std::size_t n = g.begin; n < g.end; ++n) {
      const V3 p = moved(m, {a.points[n][0], a.points[n][1], a.points[n][2]});
      const int x = static_cast<int>(std::floor(p[0] / kInside)) - b.low[0], y = static_cast<int>(std::floor(p[1] / kInside)) - b.low[1], z = static_cast<int>(std::floor(p[2] / kInside)) - b.low[2];
      if (within(b.size, x, y, z) && inside[index_of(b.size, x, y, z)]) return true;
    }
  }
  return false;
}

RobotBody::Pairs RobotBody::self_contacts(const std::vector<Matrix>& placed, bool padded, const Pairs& allowed, bool first_only) const {
  Pairs out;
  for (std::size_t i = 0; i < pairs_.size(); ++i) {
    const auto& pair = pairs_[i];
    const std::size_t padding = padded ? paddings_[i] : 0;
    if (std::find(allowed.begin(), allowed.end(), pair) != allowed.end()) continue;
    const auto &a = links_[pair.first], &b = links_[pair.second];
    const auto &ma = placed[pair.first], &mb = placed[pair.second];
    const V3 ca = moved(ma, a.center), cb = moved(mb, b.center);
    if (std::hypot(ca[0] - cb[0], ca[1] - cb[1], ca[2] - cb[2]) > a.radius + b.radius + 2.0 * (1.0 + static_cast<double>(padding)) * kInside) continue;
    if (!touches(a, ma, b, mb, padding) && !touches(b, mb, a, ma, padding)) continue;
    out.push_back(pair);
    if (first_only) break;
  }
  return out;
}

void SweptCells::add(const std::array<double, 3>& p) {
  std::uint64_t key = 0;  // 축마다 21 비트
  for (const double v : p) key = key << 21U | (static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / voxel_size_)) + (1 << 20)) & 0x1FFFFFU);
  cells_.insert(key);
}
std::array<int, 3> SweptCells::cell(std::uint64_t key) {
  const auto part = [key](unsigned shift) { return static_cast<int>(key >> shift & 0x1FFFFFU) - (1 << 20); };
  return {part(42), part(21), part(0)};
}
void SweptCells::forget_beyond(const std::array<double, 3>& center, double radius) {
  std::erase_if(cells_, [&](std::uint64_t key) {
    const auto c = cell(key);
    return std::hypot(c[0] * voxel_size_ - center[0], c[1] * voxel_size_ - center[1], c[2] * voxel_size_ - center[2]) > radius;
  });
}

PlanningScene::PlanningScene(std::shared_ptr<const RobotBody> body, const Map& map, const SweptCells& swept, const srf_engine::msgs::Transform& world_from_root, std::vector<double> values, Unseen unseen, double padding)
    : body_(std::move(body)), low_(map.low), size_(map.size), voxel_size_(map.voxel_size), blocked_(map.cells.size(), kOpen), reach_(static_cast<int>(std::ceil(RobotBody::kGroupRadius / map.voxel_size))), world_from_root_(world_from_root), values_(std::move(values)) {
  const auto placed = body_->place(world_from_root_, values_);
  allowed_ = body_->self_contacts(placed, false), close_ = body_->self_contacts(placed, true);
  std::vector<std::uint8_t> mask(map.cells.size(), 0);
  const auto mark = [&](int x, int y, int z) {
    if (within(size_, x - low_[0], y - low_[1], z - low_[2])) mask[index_of(size_, x - low_[0], y - low_[1], z - low_[2])] = 1;
  };
  body_->each(placed, false, [&](const V3& p, std::size_t) {
    mark(static_cast<int>(std::floor(p[0] / voxel_size_)), static_cast<int>(std::floor(p[1] / voxel_size_)), static_cast<int>(std::floor(p[2] / voxel_size_)));
    return true;
  });
  const auto own = grown(filled(mask, size_), size_, 1);
  for (std::size_t i = 0; i < mask.size(); ++i) mask[i] = !own[i] && map.cells[i] == Cell::kOccupied;
  const auto objects = grown(mask, size_, static_cast<int>(std::ceil(padding / voxel_size_ - 1e-6)));
  std::fill(mask.begin(), mask.end(), unseen == Unseen::kIgnored ? 1 : 0);
  if (unseen == Unseen::kSweptFree) {
    swept.each([&](const std::array<int, 3>& c) { mark(c[0], c[1], c[2]); });
    mask = grown(mask, size_, 1);
  }
  for (std::size_t i = 0; i < mask.size(); ++i)
    if (!own[i]) blocked_[i] = objects[i] ? kObject : map.cells[i] == Cell::kUnseen && !mask[i] ? kUnseen : kOpen;
  near_ = grown(blocked_, size_, reach_);
}

std::string PlanningScene::why_invalid(const std::array<double, 4>& q) const {
  auto values = values_;
  body_->set_arm(values, q);
  const auto placed = body_->place(world_from_root_, values);
  std::string why;
  const double scale = 1.0 / voxel_size_;
  body_->each(placed, true, [&](const V3& p, std::size_t link) {
    const int x = static_cast<int>(std::floor(p[0] * scale)) - low_[0], y = static_cast<int>(std::floor(p[1] * scale)) - low_[1], z = static_cast<int>(std::floor(p[2] * scale)) - low_[2];
    const bool inside = within(size_, x, y, z);
    const auto cell = inside ? blocked_[index_of(size_, x, y, z)] : static_cast<std::uint8_t>(kUnseen);
    if (cell == kOpen) return true;
    why = body_->link_name(link) + (!inside ? " 이 지도 상자 밖으로 나간다 (grid_size_m)" : cell == kObject ? " 이 물체에 닿는다" : " 이 못 본 곳을 지난다 — 다른 각도에서 더 봐야 한다");
    return false;
  }, [&](const V3& p) {  // 묶음 둘레가 다 비었다
    const int x = static_cast<int>(std::floor(p[0] * scale)) - low_[0], y = static_cast<int>(std::floor(p[1] * scale)) - low_[1], z = static_cast<int>(std::floor(p[2] * scale)) - low_[2];
    return within(size_, x - reach_, y - reach_, z - reach_) && within(size_, x + reach_, y + reach_, z + reach_) && !near_[index_of(size_, x, y, z)];
  });
  if (!why.empty()) return why;
  auto contacts = body_->self_contacts(placed, true, close_, true);
  if (contacts.empty() && close_.size() > allowed_.size()) contacts = body_->self_contacts(placed, false, allowed_, true);
  return contacts.empty() ? "" : "제 몸에 닿는다 (" + body_->link_name(contacts[0].first) + " ↔ " + body_->link_name(contacts[0].second) + ")";
}

}  // namespace srf_manipulation
