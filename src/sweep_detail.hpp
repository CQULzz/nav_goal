#pragma once

#include "nav_goal/motion.hpp"

namespace nav_goal::detail {

// Same half-open boundaries and index range for registration and footprint checks.
bool world_to_cell(const TerrainMap& map, double x, double y, CellIndex& out);

// Shared scoring for a known cell. Missing precision never means a zero score.
SweepFailure heading_risk(const Cell& cell, std::size_t bin, const FootprintConfig& config,
                          double& risk);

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

bool valid_motion_config(const MotionSweep& sweep, const MotionConfig& config);

// Search candidates use the same T3 sweep and price as executable edges.
// Only collecting and sorting the dependency union is optional.
MotionResult evaluate_candidate(const TerrainMap& map, const Vehicle& vehicle, const Pose& start,
                                const std::vector<MotionPrimitive>& commands, Gear incoming,
                                const MotionConfig& config, std::optional<Pose> goal,
                                bool collect_cells);

// All checked T3 alternatives, including failures. A more expensive arrival
// in a different gear may save a later shift. Always returns at least one result.
std::vector<MotionResult> local_candidates(const TerrainMap& map, const Vehicle& vehicle,
                                           const Pose& start, const Pose& goal, Gear incoming,
                                           const MotionConfig& config, bool collect_cells);

}  // namespace nav_goal::detail
