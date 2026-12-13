#pragma once

#include "nav_goal/map.hpp"

#include <optional>

namespace nav_goal {

struct FusionConfig {
  double sigma0{1.0};
  double beta{.05};
  double gamma{1.0};
  double precision_cap{1e6};
};

struct FusionUpdate {
  bool accepted{}, changed{};  // Duplicate IDs are ignored, empty frames can be accepted.
  std::uint64_t version{};
};

// Access the same confidence-adjusted score as T2. A wall is a known veto
// (score zero); missing evidence has no score. Raw means stay in the map.
std::optional<double> risk_score(const TerrainQuery& q, std::size_t heading,
                                 const FootprintConfig& cfg = {});

// Integrate frames in delivery order. Positive input precision marks channel
// support; the calibrated distance model supplies measurement precision.
class FusionMap {
 public:
  explicit FusionMap(const FusionConfig& cfg = {}, double resolution_m = .2,
                     double origin_x_m = 0, double origin_y_m = 0);
  FusionUpdate integrate(const ObservationFrame& frame);
  // Visits come from executed motion, never from a simulated sensor's truth.
  bool mark_visited(const std::vector<CellIndex>& cells);
  MapSnapshot snapshot() const { return map_.snapshot(); }
  MapChanges consume() { return map_.consume(); }

 private:
  FusionConfig cfg_;
  TileMap map_;
  std::set<std::uint64_t> seen_;
};

}  // namespace nav_goal
