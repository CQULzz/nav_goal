#pragma once

#include "nav_goal/repair.hpp"
#include "nav_goal/route.hpp"

namespace nav_goal {

enum class RiskPolicy { Reject, Penalize };
struct FrontierConfig {
  RouteConfig route{};
  RiskPolicy risk{RiskPolicy::Penalize};
  double penalty{25}, distance_weight{1}, alignment_weight{1}, return_weight{.1};
  double probe_m{1.5};  // T12 default. Bounded to 512 cells like T11.
  HeadingMask headings{0xff};
  // Optional replacement for all outbound queries. Return-risk labels still
  // use the same verified directed roads for every method.
  using Solver = RouteResult (*)(const TerrainMap&, const Roadmap&, const Vehicle&,
                                 const Pose&, const Pose&, Gear, const RouteConfig&);
  Solver solve{search_route};
};

struct FrontierCandidate {
  HubId hub{};
  Pose pose{};
  bool reachable{}, risky{};  // Risk evaluated only for nonempty real prefixes.
  Gear arrival{Gear::None};  // Gear used to price the return from this prefix.
  // Distance (m) and alignment (rad) are raw. Return cost includes
  // turning around at the anchor, or infinity when no proof is available.
  double outbound{}, distance{}, alignment{}, return_cost{}, penalty{};
  std::optional<HubId> anchor;  // Local to the supplied view.
  double score{std::numeric_limits<double>::infinity()};
};

enum class PlanKind { Goal, Frontier, NoFrontier, Unreachable, Unsafe, Invalid };
struct FrontierPlan {
  PlanKind kind{PlanKind::Invalid};
  RouteFailure goal_failure{RouteFailure::InvalidInput};
  RouteResult prefix;  // Only verified T8 legs. No virtual commands.
  std::vector<FrontierCandidate> candidates;
  std::optional<std::size_t> selected;  // Index in candidates, only for Frontier.
  const char* reason() const;
};

// Try the actual goal first. Inspect only current frontier hubs, never
// attaching virtual edges to the input graph. Exclusions are world cells.
FrontierPlan plan_frontier(const MapSnapshot& map, const RepairView& view, const Vehicle& car,
                           Pose start, Pose goal, Gear gear = Gear::None,
                           const FrontierConfig& config = {},
                           const std::set<CellIndex>& excluded = {});

}  // namespace nav_goal
