#pragma once

#include "nav_goal/footprint.hpp"

#include <optional>
#include <vector>

namespace nav_goal {

// Last engaged travel gear. A pivot preserves it, including None at the start.
enum class Gear { None, Forward, Reverse };

// For either travel direction length_m is positive arc length and delta_yaw_rad
// is the signed change of BODY yaw (CCW positive). Zero yaw change is straight.
// A pivot has zero length and a nonzero signed angle, including explicit long arcs.
struct MotionPrimitive {
  Action action{Action::Forward};
  double length_m{};
  double delta_yaw_rad{};
};

struct MotionConfig {
  FootprintConfig footprint{};
  double reverse_factor{2.0};
  double terrain_weight{1.0};
  double switch_cost{1.0};
  double pivot_cost_per_rad{1.0};
};

struct MotionCost {
  double travel{};   // Gear-weighted length
  double terrain{};  // Additional cost from center-cell risk scores
  double gear_change{};
  double pivot{};
  std::size_t switches{};

  double total() const { return travel + terrain + gear_change + pivot; }
};

struct MotionSegment {
  MotionPrimitive primitive;
  std::vector<Pose> samples;  // Includes both endpoints, in execution order.
  MotionCost cost;
};

enum class MotionFailure {
  None, InvalidInput, Sweep, RadiusTooSmall, WestwardForbidden, ZeroTravelScore,
  EndpointMismatch, NoLocalConnection
};

struct MotionResult {
  Verdict verdict{Verdict::Invalid};
  MotionFailure failure{MotionFailure::InvalidInput};
  SweepFailure sweep_failure{SweepFailure::None};
  std::optional<CellIndex> failure_cell;
  Pose end{};  // Actual end, or the pose at rejection. Never snapped to the goal.
  Gear gear_in{Gear::None}, gear_out{Gear::None};
  std::size_t samples_checked{};
  std::vector<CellIndex> affected_cells;  // Sorted, unique, includes failed checks.
  // Only successful edges carry executable segments and charges.
  std::vector<MotionSegment> segments;
  MotionCost cost;

  bool ok() const { return verdict == Verdict::Feasible; }
  const char* reason() const;
};

// Replay exactly the supplied commands. An empty sequence checks the start pose.
// max_samples covers the whole edge, counting both endpoints of each command.
// An optional required goal is checked within 1e-8 m and 1e-9 rad.
MotionResult evaluate_motion(const TerrainMap& map, const Vehicle& vehicle, const Pose& start,
                             const std::vector<MotionPrimitive>& commands,
                             Gear incoming = Gear::None, const MotionConfig& config = {},
                             std::optional<Pose> goal = std::nullopt);

// Try a finite set of direct, tangent and pivot-assisted connections. Each
// candidate is checked independently. Failure does not prove global infeasibility.
MotionResult connect_local(const TerrainMap& map, const Vehicle& vehicle, const Pose& start,
                           const Pose& goal, Gear incoming = Gear::None,
                           const MotionConfig& config = {});

inline MotionResult evaluate_motion(const Scene& scene, const Vehicle& vehicle, const Pose& start,
                                    const std::vector<MotionPrimitive>& commands,
                                    Gear incoming = Gear::None, const MotionConfig& config = {},
                                    std::optional<Pose> goal = std::nullopt) {
  return evaluate_motion(SceneMap(scene), vehicle, start, commands, incoming, config, goal);
}

inline MotionResult connect_local(const Scene& scene, const Vehicle& vehicle, const Pose& start,
                                  const Pose& goal, Gear incoming = Gear::None,
                                  const MotionConfig& config = {}) {
  return connect_local(SceneMap(scene), vehicle, start, goal, incoming, config);
}

}  // namespace nav_goal
