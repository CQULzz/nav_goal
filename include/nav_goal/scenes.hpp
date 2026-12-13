#pragma once

#include "nav_goal/model.hpp"

#include <vector>

namespace nav_goal {

enum class SceneId { A, B, C, D, ANoisy, BNoWestLimit, DSealed, Probes, CExit, CNoBay };
enum class TerrainStatus { Unknown, Known, HardObstacle, OutOfBounds, Invalid };
enum class TerrainSource { None, Synthetic, Observation };

struct TerrainQuery {
  TerrainStatus status{TerrainStatus::Unknown};
  Cell cell{};
  TerrainSource source{TerrainSource::None};
  // Terrain permissions only. Vehicle capability and swept clearance are separate.
  bool pivot_allowed{false};
  bool forbid_westward{false};  // Displacement dx < 0, independent of body yaw.
};

// Immutable synthetic truth. Only static tests, sensors and evaluators read it.
// Origin (0, 0) is the southwest corner. Cells and map bounds are half-open.
class Scene {
 public:
  static constexpr int kCellsPerMeter = 5;
  static constexpr double kResolutionM = 1.0 / kCellsPerMeter;

  // Only ANoisy varies with seed. The reference fixtures have fixed geometry and scores.
  explicit Scene(SceneId id, std::uint32_t seed = 42);

  int width() const { return width_; }
  int height() const { return height_; }
  std::uint32_t seed() const { return seed_; }

  TerrainQuery at(int i, int j) const;
  TerrainQuery query(double x_m, double y_m) const;

 private:
  int width_, height_;
  std::uint32_t seed_;
  std::vector<TerrainQuery> cells_;
};

}  // namespace nav_goal
