#include "nav_goal/baselines.hpp"
#include "nav_goal/dense.hpp"

#include <algorithm>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace nav_goal {
namespace {
RouteFailure convert(DenseFailure f) {
  switch (f) {
    case DenseFailure::None: return RouteFailure::None;
    case DenseFailure::StartRejected: return RouteFailure::StartRejected;
    case DenseFailure::GoalRejected: return RouteFailure::GoalRejected;
    case DenseFailure::ExpansionLimit: return RouteFailure::ExpansionLimit;
    case DenseFailure::SampleLimit: return RouteFailure::SampleLimit;
    case DenseFailure::UnknownTerrain: return RouteFailure::UnknownTerrain;
    case DenseFailure::NoPath: return RouteFailure::NoPath;
    case DenseFailure::ReplayMismatch: return RouteFailure::ReplayMismatch;
    case DenseFailure::InvalidInput: return RouteFailure::InvalidInput;
  }
  return RouteFailure::InvalidInput;
}

// This window is fixed across scenes and contains no information about
// observed extents. Search still rejects every unknown footprint.
RouteResult dense_route(const TerrainMap& map, const Roadmap&, const Vehicle& car,
                        const Pose& start, const Pose& goal, Gear gear, const RouteConfig& cfg) {
  DenseConfig settings{DenseAlgorithm::AStar, 2, cfg.max_expansions, cfg.motion, true};
  auto path = search_dense(map, {-512,-512,512,512}, car, start, goal, gear, settings);
  RouteResult out;
  out.gear_in = out.gear_out = gear;
  out.verdict = path.verdict;
  out.failure = convert(path.failure);
  out.expanded = path.expanded;
  out.end = start;
  if (!path.ok()) return out;
  out.graph_cost = path.cost;
  out.cost = 0;
  for (const auto& edge : path.edges) {
    std::vector<MotionPrimitive> commands;
    for (const auto& segment : edge.segments) commands.push_back(segment.primitive);
    auto m = evaluate_motion(map, car, out.end, commands, out.gear_out, cfg.motion, edge.end);
    if (!m.ok()) throw std::logic_error("dense route lost continuity");
    out.cost += m.cost.total();
    out.end = m.end;
    out.gear_out = m.gear_out;
    out.legs.push_back({{}, {}, {}, std::move(m)});
  }
  return out;
}
}  // namespace

ObservedLattice::SiteFilter site_filter(Baseline method, CellIndex start, CellIndex goal) {
  if (method == Baseline::Dense || method == Baseline::XYTheta) return {};
  return [=](CellIndex cell, const TerrainQuery& q) {
    if (q.status != TerrainStatus::Known || q.cell.hard_obstacle) return false;
    if (cell == start || cell == goal) return true;
    for (double precision : q.cell.precision) if (precision <= 0) return false;
    const auto& v = q.cell.score;
    const double scalar = method == Baseline::Max2D ? *std::max_element(v.begin(), v.end())
                          : std::accumulate(v.begin(), v.end(), 0.) / v.size();
    return scalar >= .35;
  };
}

NavigationConfig baseline_config(Baseline method, std::size_t expansions) {
  NavigationConfig cfg;
  cfg.frontier.route.radius_m = 0;
  cfg.frontier.route.max_expansions = expansions;
  cfg.frontier.headings = 0x55;
  cfg.frontier.rear_observation = true;  // T17 uses a full-circle sensor.
  cfg.frontier.distance_weight = 1.6;
  if (method == Baseline::Dense) cfg.frontier.solve = dense_route;
  return cfg;
}
}  // namespace nav_goal
