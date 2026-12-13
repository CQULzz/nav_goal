#pragma once

#include "nav_goal/motion.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace nav_goal {

using HeadingMask = std::uint8_t;

// One directed 45-degree pivot. Endpoints are heading bins, not component IDs.
struct RotationArc {
  std::size_t from, to;
  double cost;

  MotionPrimitive command() const;
};

struct RotationComponent {
  HeadingMask mask{};
  std::vector<RotationArc> outgoing;  // Original arcs to other components only.
};

struct RotationPath {
  double cost{};
  std::vector<RotationArc> steps;  // Ordered original endpoints and individual costs.

  // For T3 replay with the incoming gear unchanged.
  std::vector<MotionPrimitive> commands() const;
};

// Graph-only analysis of an explicitly supplied set of feasible headings and
// directed arcs. The caller must validate terrain before admitting an arc.
// Rejects inactive endpoints, non-neighbors, duplicates and invalid costs.
class RotationGraph {
 public:
  RotationGraph(HeadingMask feasible, std::vector<RotationArc> arcs);

  HeadingMask feasible_mask() const { return feasible_; }
  const std::vector<RotationArc>& arcs() const { return arcs_; }
  // Ordered by smallest heading in each component.
  const std::vector<RotationComponent>& components() const { return components_; }

  // All ordered pairs, including one-way paths across components. Inactive or
  // unreachable pairs have infinite cost and no path. A valid self path is empty.
  // Both accessors throw std::out_of_range for bins outside [0, kHeadings).
  double cost(std::size_t entry, std::size_t exit) const;
  std::optional<RotationPath> path(std::size_t entry, std::size_t exit) const;

 private:
  HeadingMask feasible_;
  std::vector<RotationArc> arcs_;
  std::vector<RotationComponent> components_;
  std::array<std::array<double, kHeadings>, kHeadings> cost_{};
  std::array<std::array<std::uint8_t, kHeadings>, kHeadings> predecessor_arc_{};
};

struct RotationRejection {
  std::size_t from, to;  // Equal for a failed standing pose.
  SweepFailure reason;
};

struct LocalRotations {
  double x_m, y_m;
  RotationGraph graph;
  std::vector<RotationRejection> rejected;
  // All cells queried while building this site, including rejected checks.
  std::vector<CellIndex> affected_cells;
};

// Check standing poses first, then sweep each directed adjacent turn with T2.
// The sampling budget applies independently to each sweep.
LocalRotations build_rotations(const TerrainMap& map, const Vehicle& vehicle,
                               double x_m, double y_m, const MotionConfig& config = {});

inline LocalRotations build_rotations(const Scene& scene, const Vehicle& vehicle,
                                      double x_m, double y_m, const MotionConfig& config = {}) {
  return build_rotations(SceneMap(scene), vehicle, x_m, y_m, config);
}

}  // namespace nav_goal
