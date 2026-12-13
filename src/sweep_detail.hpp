#pragma once

#include "nav_goal/motion.hpp"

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
  bool collect_cells{true};
  SweepResult result{};
  std::vector<CellIndex> scratch{};

  bool valid() const;
  bool travel_steps(const Pose& start, double length, double delta, std::size_t& steps);
  bool sample(const Pose& pose, CenterSample& center);
  bool pivot(const Pose& start, double delta, std::vector<Pose>& samples);
  void finish();
};

// Search candidates use the same T3 sweep and price as executable edges.
// Only collecting and sorting the dependency union is optional.
MotionResult evaluate_candidate(const TerrainMap& map, const Vehicle& vehicle, const Pose& start,
                                const std::vector<MotionPrimitive>& commands, Gear incoming,
                                const MotionConfig& config, std::optional<Pose> goal,
                                bool collect_cells);

}  // namespace nav_goal::detail
