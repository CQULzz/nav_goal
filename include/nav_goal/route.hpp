#pragma once

#include "nav_goal/roadmap.hpp"

#include <limits>
#include <optional>
#include <vector>

namespace nav_goal {

struct RouteConfig {
  double radius_m{5.0};  // Query connections, including a possible direct motion.
  std::size_t max_expansions{1000000};
  MotionConfig motion{};
};

enum class RouteFailure {
  None, InvalidInput, StartRejected, GoalRejected, StartDisconnected, GoalDisconnected,
  ExpansionLimit, SampleLimit, UnknownTerrain, NoPath, ReplayMismatch
};

struct RouteLeg {
  // Missing endpoints denote the query start / goal. Equal hub IDs denote
  // a turn inside one SCC. Only a stored road has a persistent edge index.
  std::optional<HubId> from, to;
  std::optional<std::size_t> edge_index;
  MotionResult motion;  // Chained from the actual previous end with its gear.
};

struct RouteResult {
  Verdict verdict{Verdict::Invalid};
  RouteFailure failure{RouteFailure::InvalidInput};
  Gear gear_in{Gear::None}, gear_out{Gear::None};
  Pose end{};
  std::size_t expanded{};  // Settled hub states whose outgoing roads were examined.
  std::size_t start_links{}, goal_links{}, direct_links{};
  double cost{std::numeric_limits<double>::infinity()};  // Continuous replay.
  // Fixed-edge optimum. A sample on a grid boundary may price differently
  // when integrating all the way from the query start (see D13).
  double graph_cost{std::numeric_limits<double>::infinity()};
  std::vector<RouteLeg> legs;

  bool ok() const { return verdict == Verdict::Feasible; }
  const char* reason() const;
  std::vector<MotionPrimitive> commands() const;
};

// Use the graph's snapshot, vehicle and motion prices. Start and goal are
// arbitrary poses. Terminal gear is free. NoPath refers only to this graph
// and the verified local connections within radius, never the whole terrain.
RouteResult search_route(const TerrainMap& map, const Roadmap& graph, const Vehicle& vehicle,
                         const Pose& start, const Pose& goal, Gear incoming = Gear::None,
                         const RouteConfig& config = {});

inline RouteResult search_route(const Scene& scene, const Roadmap& graph, const Vehicle& vehicle,
                                const Pose& start, const Pose& goal, Gear incoming = Gear::None,
                                const RouteConfig& config = {}) {
  return search_route(SceneMap(scene), graph, vehicle, start, goal, incoming, config);
}

}  // namespace nav_goal
