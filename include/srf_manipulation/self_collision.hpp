#pragma once
// 로봇이 제 몸 (다른 팔도 제 몸이다) 에 닿나를 지도 없이: 궤적을 보내기 전에 끝까지 대 보거나, 움직이는 내내 자세마다 본다. 자세 하나에 0.1 ms 안팎.
//   URDF 의 collision 만 안다: 사람 · 책상 · 쥔 물체는 모른다
#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_manipulation/planning_scene.hpp"

namespace srf_manipulation {

using Pose = std::map<std::string, double>;  // 관절 → 값. 없는 관절은 0

class SelfCollision {
 public:
  // urdf · srdf: 파일의 글. 메시를 하나라도 못 읽으면 std::runtime_error: 구멍 난 몸은 닿는 것을 못 본다
  SelfCollision(const std::string& urdf, const std::string& srdf, const std::map<std::string, std::string>& packages, const SelfPadding& padding = {});

  // 움직임 하나를 지켜본다. 처음부터 틈 안에 있던 쌍은 떨어질 수만 있고 (4 mm 칸 하나까지 봐 준다), 다른 쌍은 틈 안에 들면 안 된다.
  // 겹친 쌍은 얼마나 깊은지 모른다: 서로 2 cm 움직이거나 0.2 rad 돌기 전에 떨어져야 한다. 아니면 미는 것이다
  class Watch {
   public:
    static constexpr double kCell = 0.004;  // m: RobotBody 의 칸. 틈은 이만큼씩 잰다
    // nearer: 이미 틈 안에 있는 쌍이 이만큼은 더 다가가도 된다. 0: 멀어지기만 한다
    Watch(const SelfCollision& body, const Pose& start, double nearer = kCell);
    [[nodiscard]] std::string step(const Pose& pose);  // 빈 글, 또는 까닭 (영어)

   private:
    using Between = std::array<double, 15>;  // 서로의 좌표로 본 상대의 원점 둘 (6), 상대의 회전 (9)
    struct Near {                           // 틈 안에 있는 쌍
      double least;                         // 이보다 가까워지면 안 된다
      std::optional<Between> touched;       // 겹친 동안: 처음 겹쳤을 때의 자리
    };
    static Between between(const std::vector<RobotBody::Matrix>& placed, const std::pair<std::size_t, std::size_t>& pair);

    const SelfCollision& body_;
    double nearer_;
    std::map<std::pair<std::size_t, std::size_t>, Near> near_;
  };

  // from 에서 to 까지 곧게 (관절값으로) 갈 때. 관절마다 0.02 rad (m) 넘게 건너뛰지 않는다
  [[nodiscard]] static std::string along(Watch& watch, const Pose& from, const Pose& to);

 private:
  std::unique_ptr<const RobotBody> body_;
};

}  // namespace srf_manipulation
