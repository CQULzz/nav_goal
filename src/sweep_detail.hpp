#pragma once

#include "nav_goal/footprint.hpp"

namespace nav_goal::detail {

// Internal bridge for exact curved samples. Reuse T2's grid conversion,
// heading score, sampling budget and dependency collection without re-querying.
struct CenterSample {
  CellIndex index{};
  double risk_score{};
  bool forbid_westward{};
};

struct MotionSweep {
  const TerrainMap& map;
  const Vehicle& vehicle;
  const FootprintConfig& config;
  SweepResult result{};
  std::vector<CellIndex> scratch{};

  bool valid() const;
  bool travel_steps(const Pose& start, double length, double delta, std::size_t& steps);
  bool sample(const Pose& pose, CenterSample& center);
  bool pivot(const Pose& start, double delta, std::vector<Pose>& samples);
  void finish();
};

}  // namespace nav_goal::detail
