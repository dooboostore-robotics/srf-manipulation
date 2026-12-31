#include "srf_manipulation/planning_scene.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>

#include "srf_engine/app_config.hpp"
#include "srf_engine/util/i18n/text.hpp"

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
    if (out.empty()) warnings += "mesh " + g.filename + (path ? " cannot be read; " : " is of a package that is not in packages; ");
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

// mask 가 value 인 칸까지의 거리² (칸 수). 축마다 포물선의 아래 싸개 (Felzenszwalb · Huttenlocher 2012)
std::vector<float> squared_distance(const std::vector<std::uint8_t>& mask, bool value, const std::array<int, 3>& size) {
  constexpr float kFar = 1e10F;
  std::vector<float> d(mask.size());
  for (std::size_t i = 0; i < d.size(); ++i) d[i] = (mask[i] != 0) == value ? 0.0F : kFar;
  std::size_t step = 1;
  for (const int length : size) {
    const auto n = static_cast<std::size_t>(length);
    std::vector<float> f(n), edge(n + 1);
    std::vector<std::size_t> top(n);
    for (std::size_t start = 0; start < d.size(); ++start) {
      if (start / step % n != 0) continue;
      std::size_t k = 0;
      bool any = false;
      for (std::size_t i = 0; i < n; ++i) {
        f[i] = d[start + i * step];
        if (f[i] >= kFar) continue;
        const auto x = static_cast<float>(i);
        float s = -kFar;
        for (; any; --k) {
          const auto v = static_cast<float>(top[k]);
          s = ((f[i] + x * x) - (f[top[k]] + v * v)) / (2.0F * (x - v));
          if (s > edge[k]) break;
          if (k == 0) { any = false; break; }
        }
        k = any ? k + 1 : 0;
        top[k] = i, edge[k] = any ? s : -kFar, edge[k + 1] = kFar, any = true;
      }
      if (!any) continue;
      k = 0;
      for (std::size_t i = 0; i < n; ++i) {
        while (edge[k + 1] < static_cast<float>(i)) ++k;
        const float away = static_cast<float>(i) - static_cast<float>(top[k]);
        d[start + i * step] = away * away + f[top[k]];
      }
    }
    step *= n;
  }
  return d;
}

// 막힌 칸 (0 이 아닌 것) 까지의 거리를 model 에 (m, 칸의 경계에서 0, 속은 음수). to_cell: 그 좌표 → 칸 번호 (칸 가운데가 정수)
void add_grid(CollisionModel& model, const std::vector<std::uint8_t>& mask, const std::array<int, 3>& size, double voxel, int depth, const RobotBody::Matrix& to_cell, bool outside_blocked) {
  for (const double v : {static_cast<double>(model.distances.size()), static_cast<double>(size[0]), static_cast<double>(size[1]), static_cast<double>(size[2]), voxel, static_cast<double>(depth)}) model.grids.push_back(static_cast<float>(v));
  for (const double v : to_cell) model.grids.push_back(static_cast<float>(v));
  model.grids.push_back(outside_blocked ? 1.0F : 0.0F);
  const auto out = squared_distance(mask, true, size), in = squared_distance(mask, false, size);
  for (std::size_t i = 0; i < mask.size(); ++i) {
    float d = mask[i] != 0 ? 0.5F - std::sqrt(in[i]) : std::sqrt(out[i]) - 0.5F;
    if (outside_blocked && mask[i] == 0) {  // 상자 밖이 막혔다: 가장 가까운 벽까지
      const auto x = static_cast<int>(i % static_cast<std::size_t>(size[0])), y = static_cast<int>(i / static_cast<std::size_t>(size[0]) % static_cast<std::size_t>(size[1])), z = static_cast<int>(i / static_cast<std::size_t>(size[0]) / static_cast<std::size_t>(size[1]));
      d = std::min(d, static_cast<float>(std::min({x, y, z, size[0] - 1 - x, size[1] - 1 - y, size[2] - 1 - z})) + 0.5F);
    }
    model.distances.push_back(std::clamp(d, -1000.0F, 1000.0F) * static_cast<float>(voxel));
  }
}

RobotBody::Matrix matrix(const srf_engine::msgs::Transform& t) {
  const auto x = srf_engine::math::rotate(t.rotation, {1, 0, 0}), y = srf_engine::math::rotate(t.rotation, {0, 1, 0}), z = srf_engine::math::rotate(t.rotation, {0, 0, 1});
  return {x.x, y.x, z.x, t.translation.x, x.y, y.y, z.y, t.translation.y, x.z, y.z, z.z, t.translation.z};
}

}  // namespace

RobotBody::RobotBody(const srf_engine::UrdfRobot& robot, const std::map<std::string, std::string>& packages, const std::string& srdf, const std::vector<std::string>& arm_joints, std::string& warnings, const SelfPadding& self_padding) {
  const auto cells_of = [](double padding) {
    if (!(padding >= 0.0 && padding <= 0.05)) throw std::invalid_argument("the padding of its own body has to be 0 – 0.05 m");
    return static_cast<std::size_t>(std::ceil(padding / kInside - 1e-6));
  };
  std::size_t widest = cells_of(self_padding.all);
  std::map<std::pair<std::string, std::string>, std::size_t> paddings;
  for (const auto& [names, padding] : self_padding.pairs) {
    for (const auto& name : {names.first, names.second})
      if (robot.find_link(name) == nullptr) throw std::invalid_argument("the padding of its own body: no such link in the URDF: " + name);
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
  if (arm_joints.empty()) throw std::invalid_argument("the arm has no joints");
  arm_.resize(arm_joints.size());
  for (std::size_t k = 0; k < arm_.size(); ++k) {
    const auto at = std::find(joints_.begin(), joints_.end(), arm_joints[k]);
    if (at == joints_.end()) throw std::invalid_argument("no such joint in the URDF: " + arm_joints[k]);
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

  // 손: <end_effector parent_link group> 과 그 <group> 안의 link · joint 의 자식. 주석 안의 것은 아니다
  static const std::regex comment("<!--[\\s\\S]*?-->"), effector("<end_effector\\s[^>]*>"), member("<(link|joint|passive_joint)\\s+name=\"([^\"]+)\"");
  const std::string text = std::regex_replace(srdf, comment, "");
  const auto attribute = [](const std::string& tag, const std::string& name) {
    const auto at = tag.find(" " + name + "=\"");
    const auto begin = at + name.size() + 3;
    return at == std::string::npos ? std::string() : tag.substr(begin, tag.find('"', begin) - begin);
  };
  std::set<std::string> hand;
  for (auto it = std::sregex_iterator(text.begin(), text.end(), effector); it != std::sregex_iterator(); ++it) {
    hand.insert(attribute(it->str(), "parent_link"));
    const auto begin = text.find("<group name=\"" + attribute(it->str(), "group") + "\"");
    if (begin == std::string::npos) continue;
    const std::string group = text.substr(begin, text.find("</group>", begin) - begin);
    for (auto m = std::sregex_iterator(group.begin(), group.end(), member); m != std::sregex_iterator(); ++m)
      if ((*m)[1] == "link") hand.insert((*m)[2]);
      else for (const auto& j : robot.joints)
        if (j.name == (*m)[2]) hand.insert(j.child);
  }
  for (auto& link : links_) link.hand = hand.count(link.name) != 0;
}

bool RobotBody::has_hand() const {
  return std::any_of(links_.begin(), links_.end(), [](const Link& link) { return link.hand; });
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

void RobotBody::set_arm(std::vector<double>& values, const Joints& q) const {
  for (std::size_t k = 0; k < arm_.size(); ++k) values[static_cast<std::size_t>(arm_[k])] = q.at(k);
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

double RobotBody::gap(const std::vector<Matrix>& placed, const std::pair<std::size_t, std::size_t>& pair) const {
  const auto at = std::find(pairs_.begin(), pairs_.end(), pair);
  if (at == pairs_.end()) throw std::invalid_argument("RobotBody::gap: this pair is not looked at");
  const std::size_t widest = paddings_[static_cast<std::size_t>(at - pairs_.begin())];
  const auto &a = links_[pair.first], &b = links_[pair.second];
  std::size_t n = 0;
  while (n <= widest && !touches(a, placed[pair.first], b, placed[pair.second], n) && !touches(b, placed[pair.second], a, placed[pair.first], n)) ++n;
  return static_cast<double>(n) * kInside;
}

void RobotBody::add_to(CollisionModel& model, const std::vector<Matrix>& placed, const std::array<double, 3>& corner, const Pairs& skip) const {
  constexpr double kSphere = 0.015, kMargin = 0.03, kSelfMargin = 0.008;  // 점을 묶는 칸 · 밀어내기 시작하는 거리 (cuRobo 논문 2310.17274 의 η = 3 cm) · 제 몸끼리의 그것 (m)
  constexpr int kRoom = 4;  // 제 몸 거리장의 둘레 (칸)
  std::vector<int> depth(links_.size(), 0);
  for (std::size_t i = 1; i < links_.size(); ++i) {
    depth[i] = depth[static_cast<std::size_t>(links_[i].parent)];
    for (const int joint : arm_)
      if (joint == links_[i].joint) {
        ++depth[i];
        const auto& m = placed[i];
        const auto& a = links_[i].axis;
        for (std::size_t r = 0; r < 3; ++r) model.joints.push_back(static_cast<float>(m[4 * r] * a.x + m[4 * r + 1] * a.y + m[4 * r + 2] * a.z));
        for (std::size_t r = 0; r < 3; ++r) model.joints.push_back(static_cast<float>(m[4 * r + 3] - corner[r]));
      }
  }
  const float hand_grid = model.grids.size() > 19 ? 1.0F : 0.0F;
  std::vector<std::pair<std::size_t, std::size_t>> balls(links_.size());  // 링크마다 공의 처음 · 끝
  for (std::size_t i = 0; i < links_.size(); ++i) {
    balls[i].first = model.spheres.size() / 5;
    if (links_[i].moves) {
      std::map<std::array<int, 3>, std::vector<V3>> cells;
      for (const auto& p : links_[i].points) cells[{static_cast<int>(std::floor(p[0] / kSphere)), static_cast<int>(std::floor(p[1] / kSphere)), static_cast<int>(std::floor(p[2] / kSphere))}].push_back({p[0], p[1], p[2]});
      for (const auto& [cell, points] : cells) {
        V3 middle{};
        double radius = 0.0;
        for (const auto& p : points)
          for (std::size_t k = 0; k < 3; ++k) middle[k] += p[k] / static_cast<double>(points.size());
        for (const auto& p : points) radius = std::max(radius, std::hypot(p[0] - middle[0], p[1] - middle[1], p[2] - middle[2]));
        const V3 at = moved(placed[i], middle);
        const auto ball = static_cast<float>(model.spheres.size() / 5);
        for (std::size_t k = 0; k < 3; ++k) model.spheres.push_back(static_cast<float>(at[k] - corner[k]));
        model.spheres.push_back(static_cast<float>(radius)), model.spheres.push_back(static_cast<float>(depth[i]));
        for (const float v : {ball, links_[i].hand ? hand_grid : 0.0F, 0.0F, static_cast<float>(kMargin)}) model.pairs.push_back(v);
      }
    }
    balls[i].second = model.spheres.size() / 5;
  }
  std::map<std::size_t, float> grid_of;
  for (std::size_t n = 0; n < pairs_.size(); ++n) {
    if (std::find(skip.begin(), skip.end(), pairs_[n]) != skip.end()) continue;
    auto [b, a] = pairs_[n];  // a 의 공을 b 의 거리장에서 본다
    if (depth[a] < depth[b]) std::swap(a, b);
    if (depth[a] == depth[b]) continue;  // 사이가 안 변한다
    if (!grid_of.count(b)) {
      grid_of[b] = static_cast<float>(model.grids.size() / 19);
      const auto& link = links_[b];
      const std::array<int, 3> size{link.size[0] + 2 * kRoom, link.size[1] + 2 * kRoom, link.size[2] + 2 * kRoom};
      std::vector<std::uint8_t> mask(index_of(size, 0, 0, size[2]), 0);
      for (int z = 0; z < link.size[2]; ++z)
        for (int y = 0; y < link.size[1]; ++y)
          for (int x = 0; x < link.size[0]; ++x) mask[index_of(size, x + kRoom, y + kRoom, z + kRoom)] = link.inside[0][index_of(link.size, x, y, z)];
      Matrix to_cell;  // 칸 = Rᵀ (p + corner − t) / 칸 크기 − low + 둘레 − 0.5
      const auto& m = placed[b];
      for (std::size_t r = 0; r < 3; ++r) {
        double at = 0.0;
        for (std::size_t c = 0; c < 3; ++c) to_cell[4 * r + c] = m[4 * c + r] / kInside, at += m[4 * c + r] * (corner[c] - m[4 * c + 3]) / kInside;
        to_cell[4 * r + 3] = at - link.low[r] + kRoom - 0.5;
      }
      add_grid(model, mask, size, kInside, depth[b], to_cell, false);
    }
    for (std::size_t ball = balls[a].first; ball < balls[a].second; ++ball)
      for (const float v : {static_cast<float>(ball), grid_of[b], static_cast<float>(static_cast<double>(paddings_[n]) * kInside), static_cast<float>(kSelfMargin)}) model.pairs.push_back(v);
  }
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

PlanningScene::PlanningScene(std::shared_ptr<const RobotBody> body, const Map& map, const SweptCells& swept, const srf_engine::msgs::Transform& world_from_root, std::vector<double> values, Unseen unseen, double padding, const std::vector<Box>& allowed)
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
  const auto objects_but = [&](const std::vector<std::uint8_t>& skip) {
    std::vector<std::uint8_t> out(map.cells.size());
    for (std::size_t i = 0; i < out.size(); ++i) out[i] = !own[i] && !skip[i] && map.cells[i] == Cell::kOccupied;
    return grown(std::move(out), size_, static_cast<int>(std::ceil(padding / voxel_size_ - 1e-6)));
  };
  std::fill(mask.begin(), mask.end(), unseen == Unseen::kFree ? 1 : 0);
  if (unseen == Unseen::kSweptFree) {
    swept.each([&](const std::array<int, 3>& c) { mark(c[0], c[1], c[2]); });
    mask = grown(mask, size_, 1);
  }
  std::vector<std::uint8_t> touchable(map.cells.size(), 0);
  const auto block = [&](std::vector<std::uint8_t>& out) {
    const auto objects = objects_but(touchable);
    for (std::size_t i = 0; i < mask.size(); ++i)
      if (!own[i]) out[i] = objects[i] ? kObject : map.cells[i] == Cell::kUnseen && !mask[i] && !touchable[i] ? kUnseen : kOpen;
  };
  block(blocked_);
  if (!allowed.empty()) {
    for (const auto& box : allowed) {
      const auto from_world = srf_engine::math::inverse(box.center);
      for (std::size_t i = 0; i < touchable.size(); ++i) {
        const auto nx = static_cast<std::size_t>(size_[0]), ny = static_cast<std::size_t>(size_[1]);
        const auto middle = [&](std::size_t c, std::size_t axis) { return (static_cast<double>(c) + low_[axis] + 0.5) * voxel_size_; };
        const auto p = srf_engine::math::apply(from_world, srf_engine::msgs::Vector3{middle(i % nx, 0), middle(i / nx % ny, 1), middle(i / nx / ny, 2)});
        if (2 * std::abs(p.x) <= box.size[0] && 2 * std::abs(p.y) <= box.size[1] && 2 * std::abs(p.z) <= box.size[2]) touchable[i] = 1;
      }
    }
    hand_blocked_.assign(blocked_.size(), kOpen);
    block(hand_blocked_);
  }
  near_ = grown(blocked_, size_, reach_);
}

CollisionModel PlanningScene::collision_model() const {
  CollisionModel model;
  const double s = 1.0 / voxel_size_;
  add_grid(model, blocked_, size_, voxel_size_, 0, {s, 0, 0, -0.5, 0, s, 0, -0.5, 0, 0, s, -0.5}, true);
  if (!hand_blocked_.empty()) add_grid(model, hand_blocked_, size_, voxel_size_, 0, {s, 0, 0, -0.5, 0, s, 0, -0.5, 0, 0, s, -0.5}, true);
  auto values = values_;
  body_->set_arm(values, Joints(body_->arm_size()));
  body_->add_to(model, body_->place(world_from_root_, values), {low_[0] * voxel_size_, low_[1] * voxel_size_, low_[2] * voxel_size_}, close_);
  return model;
}

std::string PlanningScene::why_invalid(const Joints& q) const {
  auto values = values_;
  body_->set_arm(values, q);
  const auto placed = body_->place(world_from_root_, values);
  std::string why;
  const double scale = 1.0 / voxel_size_;
  body_->each(placed, true, [&](const V3& p, std::size_t link) {
    const int x = static_cast<int>(std::floor(p[0] * scale)) - low_[0], y = static_cast<int>(std::floor(p[1] * scale)) - low_[1], z = static_cast<int>(std::floor(p[2] * scale)) - low_[2];
    const bool inside = within(size_, x, y, z);
    const auto& blocked = hand_blocked_.empty() || !body_->is_hand(link) ? blocked_ : hand_blocked_;
    const auto cell = inside ? blocked[index_of(size_, x, y, z)] : static_cast<std::uint8_t>(kUnseen);
    if (cell == kOpen) return true;
    why = body_->link_name(link) + ": " + (!inside ? srf_engine::i18n::english("srf-manipulation.scene.outside_the_map") : cell == kObject ? srf_engine::i18n::english("srf-manipulation.scene.touches_an_object") : srf_engine::i18n::english("srf-manipulation.scene.not_seen"));
    if (inside) {  // 어디인가: 집을 물건 · 바닥 · 다른 물체를 가른다
      const auto at = srf_engine::math::apply(srf_engine::math::inverse(world_from_root_), srf_engine::msgs::Vector3{p[0], p[1], p[2]});
      char where[96];
      std::snprintf(where, sizeof(where), " (%s %.2f, %.2f, %.2f)", body_->root().c_str(), at.x, at.y, at.z);
      why += where;
    }
    return false;
  }, [&](const V3& p) {  // 묶음 둘레가 다 비었다
    const int x = static_cast<int>(std::floor(p[0] * scale)) - low_[0], y = static_cast<int>(std::floor(p[1] * scale)) - low_[1], z = static_cast<int>(std::floor(p[2] * scale)) - low_[2];
    return within(size_, x - reach_, y - reach_, z - reach_) && within(size_, x + reach_, y + reach_, z + reach_) && !near_[index_of(size_, x, y, z)];
  });
  if (!why.empty()) return why;
  auto contacts = body_->self_contacts(placed, true, close_, true);
  if (contacts.empty() && close_.size() > allowed_.size()) contacts = body_->self_contacts(placed, false, allowed_, true);
  return contacts.empty() ? "" : std::string(srf_engine::i18n::english("srf-manipulation.scene.touches_itself")) + " (" + body_->link_name(contacts[0].first) + " ↔ " + body_->link_name(contacts[0].second) + ")";
}

}  // namespace srf_manipulation
