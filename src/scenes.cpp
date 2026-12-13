#include "nav_goal/scenes.hpp"

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace nav_goal {
namespace {

int side_cells(SceneId id) {
  if (id == SceneId::Probes) return 2;
  if (id == SceneId::D || id == SceneId::DSealed) return 200;
  return 150;
}

// Only called with bounded nonnegative coordinates. Multiplication can round
// the double just below a grid line (e.g. 15.8 m) up to an integer.
int index_of(double meters) {
  const int i = static_cast<int>(meters * Scene::kCellsPerMeter);
  return meters < static_cast<double>(i) / Scene::kCellsPerMeter ? i - 1 : i;
}

TerrainQuery known(double score) {
  TerrainQuery q;
  q.status = TerrainStatus::Known;
  q.source = TerrainSource::Synthetic;
  q.cell.visit = Visit::Scanned;
  q.cell.score.fill(score);
  q.cell.precision.fill(100);
  return q;
}

}  // namespace

Scene::Scene(SceneId id, std::uint32_t seed)
    : width_(side_cells(id)), height_(width_), seed_(seed), cells_(width_ * height_) {
  auto grass = known(.90);
  grass.pivot_allowed = true;
  auto wall = known(0);
  wall.status = TerrainStatus::HardObstacle;
  wall.cell.hard_obstacle = true;

  // Paint half-open rectangles in meters. Queries need no scene identifier.
  const auto paint = [&](double x0, double y0, double x1, double y1, const TerrainQuery& q) {
    const int left = index_of(x0), right = index_of(x1);
    const int bottom = index_of(y0), top = index_of(y1);
    for (int j = bottom; j < top; ++j) {
      auto row = cells_.begin() + j * width_;
      std::fill(row + left, row + right, q);
    }
  };

  switch (id) {
    case SceneId::A:
    case SceneId::ANoisy:
    case SceneId::B:
    case SceneId::BNoWestLimit: {
      std::fill(cells_.begin(), cells_.end(), grass);
      if (id == SceneId::ANoisy) {
        // One isotropic score per cell. Use raw engine output for portable replay.
        std::mt19937 random(seed_);
        for (auto& q : cells_) q.cell.score.fill((85 + random() % 11) / 100.0);
      } else if (id != SceneId::A) {
        auto slope = known(0);
        slope.cell.score = {.75, .10, .05, .10, .10, .10, .05, .10};
        slope.forbid_westward = id == SceneId::B;
        paint(10, 0, 20, 30, slope);
      }
      break;
    }
    case SceneId::CExit:
    case SceneId::CNoBay:
    case SceneId::C:
    case SceneId::D:
    case SceneId::DSealed: {
      std::fill(cells_.begin(), cells_.end(), wall);
      auto valley = known(0);
      valley.cell.score[2] = valley.cell.score[6] = .80;
      const bool branch = id == SceneId::D || id == SceneId::DSealed;
      // Keep both endpoint poses valid while narrowing the southern exit
      // or removing the entire turning area for the static controls.
      paint(14.2, 2, 15.8, branch ? 34 : 26, valley);
      if (id != SceneId::CNoBay) paint(10, id == SceneId::CExit ? 6 : 2, 20, 10, grass);
      if (branch) {
        paint(20, 4, 28, 8, grass);    // East branch
        paint(28, 2, 36, 10, grass);   // Widened corner
        paint(30, 10, 34, id == SceneId::DSealed ? 30 : 32, grass);
        paint(28, 32, 36, 38, grass);  // Goal room
      }
      break;
    }
    case SceneId::Probes:
      cells_[0] = known(0);
      // (1, 0) retains the default unknown sample.
      cells_[2] = known(.35);
      cells_[3] = wall;
      break;
    default:
      throw std::invalid_argument("invalid scene id");
  }
}

TerrainQuery Scene::at(int i, int j) const {
  if (i < 0 || i >= width_ || j < 0 || j >= height_) return {TerrainStatus::OutOfBounds};
  return cells_[j * width_ + i];
}

TerrainQuery Scene::query(double x_m, double y_m) const {
  if (!std::isfinite(x_m) || !std::isfinite(y_m)) return {TerrainStatus::Invalid};
  if (x_m < 0 || y_m < 0 || x_m >= width_ * kResolutionM || y_m >= height_ * kResolutionM)
    return {TerrainStatus::OutOfBounds};
  return at(index_of(x_m), index_of(y_m));
}

}  // namespace nav_goal
