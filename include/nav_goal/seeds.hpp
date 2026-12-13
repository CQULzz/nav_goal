#pragma once

#include "nav_goal/rotation.hpp"

#include <set>
#include <vector>

namespace nav_goal {

enum class SeedRole { Bottleneck, Directional, Portal, Turnaround };
enum class SeedReason {
  SideWalls, NarrowHeadings, TurnLocked, OppositeGap, OneExit, Opening, ReachableTurn
};

// From the restricted entrance, travel to the seed and turn to the
// opposite heading there. No reverse connection is implied.
struct TurnLink {
  Pose entrance;
  HeadingMask component;
  std::vector<MotionPrimitive> commands;
};

struct Seed {
  CellIndex cell;
  Pose pose;  // Representative heading in this T4 component.
  HeadingMask component{};
  std::set<SeedRole> roles;
  std::set<SeedReason> reasons;
  double opposite_gap{};  // Strongest enabled, above-threshold advantage.
  std::vector<TurnLink> links;  // All retained entrances sharing this turn site.

  bool protected_anchor() const;
  int priority() const;
};

// Deterministic T6 order, also used when admitting precomputed candidates.
bool seed_precedes(const Seed& a, const Seed& b);

struct SeedConfig {
  MotionConfig motion{};
  double side_widths{0.8};       // Lateral probe distance in vehicle widths.
  bool use_opposite_gap{true};
  double min_opposite_gap{0.3};
  double spacing_m{2.0};        // Thin repeated evidence. Zero for exact deduplication only.
  double turn_search_m{5.0};    // Along each opening, in grid steps.
};

// Inspect candidate cell centers on a single read-only snapshot. Reordering
// or duplicating input cells does not change the result. Probes, sweeps and
// linked turn sites may lie outside the supplied set of centers.
std::vector<Seed> find_seeds(const TerrainMap& map, const Vehicle& vehicle,
                             std::vector<CellIndex> cells, const SeedConfig& config = {});

// Scan all centers of a static scene.
std::vector<Seed> find_seeds(const Scene& scene, const Vehicle& vehicle,
                             const SeedConfig& config = {});

}  // namespace nav_goal
