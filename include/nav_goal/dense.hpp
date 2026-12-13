#pragma once

#include "nav_goal/motion.hpp"

#include <cstddef>
#include <limits>
#include <vector>

namespace nav_goal {

enum class DenseAlgorithm { Dijkstra, AStar };

struct DenseConfig {
  DenseAlgorithm algorithm{DenseAlgorithm::AStar};
  double spacing_m{1.0};
  std::size_t max_expansions{1000000};
  MotionConfig motion{};
  bool cardinal_only{};  // Only axial straight moves and pivots. Require on-grid goals.
};

// Half-open world bounds for lattice vertices. Sweeps always use the actual
// map. This explicit window also makes searches on unbounded snapshots finite.
struct DenseBounds {
  double min_x_m, min_y_m, max_x_m, max_y_m;
};

enum class DenseFailure {
  None, InvalidInput, StartRejected, GoalRejected, ExpansionLimit, SampleLimit,
  UnknownTerrain, NoPath, ReplayMismatch
};

struct DenseResult {
  Verdict verdict{Verdict::Invalid};
  DenseFailure failure{DenseFailure::InvalidInput};
  Gear gear_in{Gear::None}, gear_out{Gear::None};
  std::size_t expanded{};  // Non-stale, non-goal states whose successors were requested.
  std::size_t evaluated{};  // Candidate motion checks, excluding final replay.
  double cost{std::numeric_limits<double>::infinity()};  // Sum of the fixed graph edge costs.
  // On success, a checked start followed by one actual endpoint per T3 edge.
  // Replay each edge from its first sample for identical cell-boundary pricing.
  // Joints and a second, continuously integrated trace must both pass T3
  // (1e-8 m and 1e-9 rad). No integrated endpoint is overwritten.
  std::vector<Pose> poses;
  std::vector<MotionResult> edges;

  bool ok() const { return verdict == Verdict::Feasible; }
  const char* reason() const;
};

// The lattice is anchored at start. Headings are spaced by pi/4, with the
// axes rotated by the offset from start yaw to its nearest world heading.
// Off-lattice goals use a checked local connector within one cell diagonal.
// Goal gear is unconstrained. No accepted endpoint is snapped to the lattice.
DenseResult search_dense(const TerrainMap& map, const DenseBounds& bounds,
                         const Vehicle& vehicle, const Pose& start, const Pose& goal,
                         Gear incoming = Gear::None, const DenseConfig& config = {});

inline DenseResult search_dense(const Scene& scene, const Vehicle& vehicle, const Pose& start,
                                const Pose& goal, Gear incoming = Gear::None,
                                const DenseConfig& config = {}) {
  return search_dense(SceneMap(scene), {0, 0, scene.width() * Scene::kResolutionM,
                                      scene.height() * Scene::kResolutionM},
                      vehicle, start, goal, incoming, config);
}

}  // namespace nav_goal
