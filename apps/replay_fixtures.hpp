#pragma once

#include "nav_goal/footprint.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>

namespace replay {
using namespace nav_goal;

struct Mission {
  Pose start, goal;
  std::size_t forced_steps;
};

inline Mission mission(const std::string& scene) {
  constexpr double north = kPi / 2;
  if (scene == "A") return {{4.1, 14.1, 0}, {24.1, 14.1, 0}, 0};
  if (scene == "B") return {{22.1, 12.1, kPi}, {8.1, 12.1, kPi}, 0};
  if (scene == "C" || scene == "C_no_bay")
    return {{14.9, 24.1, north}, {14.9, 4.1, -north}, 0};
  if (scene == "U") return {{14.9, 12.1, north}, {14.9, 24.1, north}, 0};
  if (scene == "D" || scene == "D_free" || scene == "sealed")
    return {{14.9, 6.1, north}, {32.9, 36.1, north}, scene == "D_free" ? 0u : 10u};
  throw std::invalid_argument("unknown replay scene: " + scene);
}

// Only the sensor and the independent execution check receive this map.
// D and D_free differ solely in the mission's forced observation prefix.
class Truth final : public TerrainMap {
 public:
  Truth(const std::string& scene, std::uint32_t seed)
      : base_(base_scene(scene), seed), u_shape_(scene == "U") {
    if (scene == "B") slope_.emplace(SceneId::B, seed);
  }

  double resolution_m() const override { return Scene::kResolutionM; }
  int cells_per_meter() const override { return Scene::kCellsPerMeter; }

  TerrainQuery at(int i, int j) const override {
    auto q = base_.at(i, j);
    if (q.status == TerrainStatus::OutOfBounds) return q;
    // Integer, half-open cell rectangles at five cells per meter.
    if (slope_ && i >= 50 && i < 100 && j >= 40 && j < 80) return slope_->at(i, j);
    const bool wall = u_shape_ && i >= 50 && i < 100 && j >= 40 && j < 100 &&
                      (i < 65 || i >= 85 || j >= 90);
    // D already has a solid perimeter. Close the other fixtures as well
    // so space outside the experiment cannot generate exploration targets.
    if (wall || i == 0 || j == 0 || i == base_.width() - 1 || j == base_.height() - 1) {
      q.status = TerrainStatus::HardObstacle;
      q.cell.hard_obstacle = true;
      q.cell.score.fill(0);
      q.pivot_allowed = false;
    }
    return q;
  }

 private:
  static SceneId base_scene(const std::string& scene) {
    if (scene == "A") return SceneId::ANoisy;
    if (scene == "B" || scene == "U") return SceneId::A;
    if (scene == "C") return SceneId::C;
    if (scene == "C_no_bay") return SceneId::CNoBay;
    if (scene == "D" || scene == "D_free") return SceneId::D;
    if (scene == "sealed") return SceneId::DSealed;
    throw std::invalid_argument("unknown replay scene: " + scene);
  }

  Scene base_;
  bool u_shape_;
  std::optional<Scene> slope_;
};

}  // namespace replay
