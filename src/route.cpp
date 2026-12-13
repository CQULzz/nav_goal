#include "nav_goal/route.hpp"
#include "sweep_detail.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <queue>
#include <tuple>
#include <utility>

namespace nav_goal {
namespace {

double distance(const Pose& a, const Pose& b) {
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m);
}

bool aligned(const Pose& a, const Pose& b) {
  return distance(a, b) <= 1e-8 && std::abs(shortest_yaw_delta(a.yaw_rad, b.yaw_rad)) <= 1e-9;
}

// Temporary IDs n and n+1 stand for the exact query poses. Their heading
// fields are unused. The graph and these vectors are immutable during search.
struct Connections {
  std::vector<DirectedEdge> entries;
  std::vector<std::vector<DirectedEdge>> exits;  // exits[n] goes directly to the goal.
  bool timeout{}, unknown{}, invalid{};

  Connections(const TerrainMap& map, const Roadmap& graph, const Vehicle& vehicle,
              const Pose& start, const Pose& goal, const RouteConfig& cfg)
      : exits(graph.hubs().size() + 1) {
    const HubId source = graph.hubs().size(), sink = source + 1;
    const auto link = [&](HubId from, HubId to, std::size_t departure, std::size_t arrival,
                          const Pose& a, const Pose& b, std::vector<DirectedEdge>& links) {
      auto motions = detail::local_candidates(map, vehicle, a, b, Gear::None, cfg.motion, false);
      for (auto& m : motions) {
        if (m.ok()) links.push_back({from, to, departure, arrival, std::move(m)});
        else if (m.verdict == Verdict::Timeout) timeout = true;
        else if (m.verdict == Verdict::Unknown) unknown = true;
        else if (m.verdict == Verdict::Invalid) invalid = true;
      }
    };
    const auto nearby = [&](const Pose& p, const Pose& q) {
      return distance(p, q) <= cfg.radius_m + 1e-10;
    };
    if (nearby(start, goal)) link(source, sink, 0, 0, start, goal, exits[source]);

    // At an exact discrete pose attach to its own heading. The graph must
    // supply all changes of heading there, including any crossing of SCCs.
    const auto attach = [&](const Pose& p, bool entry) {
      const auto bin = heading_bin(p.yaw_rad);
      const bool discrete = std::abs(shortest_yaw_delta(p.yaw_rad, bin * kPi / 4)) <= 1e-9;
      for (HubId i = 0; i < source; ++i) {
        const auto& hub = graph.hubs()[i];
        if (!nearby(p, hub.seed.pose)) continue;
        const bool exact = discrete && distance(p, hub.seed.pose) <= 1e-8;
        for (std::size_t h = 0; h < kHeadings; ++h) {
          if (!(hub.seed.component & (1u << h)) || (exact && h != bin)) continue;
          if (entry) link(source, i, 0, h, p, hub.pose(h), entries);
          else link(i, sink, h, 0, hub.pose(h), p, exits[i]);
        }
      }
    };
    attach(start, true);
    attach(goal, false);
  }
};

using State = std::tuple<HubId, std::size_t, Gear>;

struct Step {
  State parent;
  const DirectedEdge* edge{};
  std::optional<std::size_t> index;  // Present only for persistent edges.
};

struct Label {
  double cost{std::numeric_limits<double>::infinity()};
  Step via{};
};

struct Path {
  Label best;
  std::vector<Step> steps;
};

// Collapse only turns *within* one SCC. Charge the exact entry-to-departure
// transition before each road or goal link. A turn never resets the gear.
bool shortest(const Roadmap& graph, const Connections& links, Gear incoming,
              std::size_t limit, std::size_t& expanded, Path& path) {
  using Item = std::pair<double, State>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
  std::map<State, Label> labels;
  const HubId source = graph.hubs().size();
  const State root{source, 0, incoming};
  const auto relax = [&](State parent, double cost, const DirectedEdge& e,
                         std::optional<std::size_t> index = {}) {
    const auto [id, heading, gear] = parent;
    if (id != source) cost += graph.hubs()[id].site.graph.cost(heading, e.departure);
    cost += e.cost(gear, graph.switch_cost());
    if (cost >= path.best.cost) return;
    const Label next{cost, {parent, &e, index}};
    if (e.to == source + 1) {
      path.best = next;
      return;
    }
    const State dest{e.to, e.arrival, e.exit_gear(gear)};
    auto& label = labels[dest];
    if (cost < label.cost) {
      label = next;
      queue.emplace(cost, dest);
    }
  };
  for (const auto& e : links.exits[source]) relax(root, 0, e);
  for (const auto& e : links.entries) relax(root, 0, e);

  while (!queue.empty()) {
    const auto [cost, state] = queue.top();
    queue.pop();
    if (cost >= path.best.cost) break;
    if (cost != labels.at(state).cost) continue;
    const auto id = std::get<0>(state);
    for (const auto& e : links.exits[id]) relax(state, cost, e);
    if (cost >= path.best.cost) break;
    if (expanded == limit) return false;
    ++expanded;
    for (auto index : graph.outgoing(id)) relax(state, cost, graph.edges()[index], index);
  }

  if (path.best.via.edge) {
    for (Step step = path.best.via;; step = labels.at(step.parent).via) {
      path.steps.push_back(step);
      if (step.parent == root) break;
    }
    std::reverse(path.steps.begin(), path.steps.end());
  }
  return true;
}

RouteFailure classify(Verdict verdict, RouteFailure fallback) {
  if (verdict == Verdict::Timeout) return RouteFailure::SampleLimit;
  if (verdict == Verdict::Unknown) return RouteFailure::UnknownTerrain;
  return fallback;
}

// Check each stored price from its canonical pose, then drive the commands
// from the actual previous endpoint. Never snap that endpoint to the hub.
RouteFailure replay(const TerrainMap& map, const Roadmap& graph, const Vehicle& vehicle,
                    const Pose& start, const Pose& goal, const MotionConfig& cfg,
                    const Path& path, RouteResult& result) {
  Pose actual = start;
  Gear gear = result.gear_in;
  double cost = 0, fixed_cost = 0;
  std::vector<RouteLeg> legs;
  const auto append = [&](const Pose& from, const Pose& target,
                          const std::vector<MotionPrimitive>& commands, Gear exit, double price,
                          std::optional<HubId> u, std::optional<HubId> v,
                          std::optional<std::size_t> index) {
    if (!aligned(actual, from)) return RouteFailure::ReplayMismatch;
    auto checked = evaluate_motion(map, vehicle, actual, commands, gear, cfg, target);
    if (!checked.ok()) return classify(checked.verdict, RouteFailure::ReplayMismatch);
    if (checked.gear_out != exit) return RouteFailure::ReplayMismatch;
    double fixed = checked.cost.total();
    if (actual.x_m != from.x_m || actual.y_m != from.y_m || actual.yaw_rad != from.yaw_rad) {
      const auto canonical = detail::evaluate_candidate(map, vehicle, from, commands, gear,
                                                        cfg, target, false);
      if (!canonical.ok()) return classify(canonical.verdict, RouteFailure::ReplayMismatch);
      fixed = canonical.cost.total();
    }
    if (std::abs(fixed - price) > 1e-9 * std::max(1.0, price)) return RouteFailure::ReplayMismatch;
    actual = checked.end;
    gear = checked.gear_out;
    cost += checked.cost.total();
    fixed_cost += fixed;
    if (!commands.empty()) legs.push_back({u, v, index, std::move(checked)});
    return RouteFailure::None;
  };

  for (const auto& step : path.steps) {
    const auto [id, heading, incoming] = step.parent;
    const auto& edge = *step.edge;
    if (gear != incoming) return RouteFailure::ReplayMismatch;
    std::optional<HubId> u, v;
    Pose from = start, target = goal;
    if (id < graph.hubs().size()) {
      u = id;
      const auto& hub = graph.hubs()[id];
      const auto turns = hub.site.graph.path(heading, edge.departure);
      if (!turns) return RouteFailure::ReplayMismatch;
      for (const auto& turn : turns->steps) {
        const auto failure = append(hub.pose(turn.from), hub.pose(turn.to), {turn.command()},
                                    gear, turn.cost, u, u, {});
        if (failure != RouteFailure::None) return failure;
      }
      from = hub.pose(edge.departure);
    }
    if (edge.to < graph.hubs().size()) {
      v = edge.to;
      target = graph.hubs()[edge.to].pose(edge.arrival);
    }
    std::vector<MotionPrimitive> commands;
    for (const auto& seg : edge.motion.segments) commands.push_back(seg.primitive);
    const auto failure = append(from, target, commands, edge.exit_gear(gear),
                                edge.cost(gear, cfg.switch_cost), u, v, step.index);
    if (failure != RouteFailure::None) return failure;
  }
  if (!aligned(actual, goal) || !std::isfinite(cost) ||
      std::abs(fixed_cost - path.best.cost) > 1e-9 * std::max(1.0, path.best.cost))
    return RouteFailure::ReplayMismatch;
  result.legs = std::move(legs);
  result.cost = cost;
  result.graph_cost = path.best.cost;
  result.end = actual;
  result.gear_out = gear;
  return RouteFailure::None;
}

}  // namespace

const char* RouteResult::reason() const {
  switch (failure) {
    case RouteFailure::None: return "none";
    case RouteFailure::InvalidInput: return "invalid_input";
    case RouteFailure::StartRejected: return "start_rejected";
    case RouteFailure::GoalRejected: return "goal_rejected";
    case RouteFailure::StartDisconnected: return "start_disconnected";
    case RouteFailure::GoalDisconnected: return "goal_disconnected";
    case RouteFailure::ExpansionLimit: return "expansion_limit";
    case RouteFailure::SampleLimit: return "sample_limit";
    case RouteFailure::UnknownTerrain: return "unknown_terrain";
    case RouteFailure::NoPath: return "no_path";
    case RouteFailure::ReplayMismatch: return "replay_mismatch";
  }
  return "invalid_input";
}

std::vector<MotionPrimitive> RouteResult::commands() const {
  std::vector<MotionPrimitive> commands;
  for (const auto& leg : legs)
    for (const auto& segment : leg.motion.segments) commands.push_back(segment.primitive);
  return commands;
}

RouteResult search_route(const TerrainMap& map, const Roadmap& graph, const Vehicle& vehicle,
                         const Pose& start, const Pose& goal, Gear incoming,
                         const RouteConfig& config) {
  RouteResult result;
  result.end = start;
  result.gear_in = result.gear_out = incoming;
  const auto fail = [&](RouteFailure failure) {
    result.failure = failure;
    switch (failure) {
      case RouteFailure::UnknownTerrain: result.verdict = Verdict::Unknown; break;
      case RouteFailure::ExpansionLimit:
      case RouteFailure::SampleLimit: result.verdict = Verdict::Timeout; break;
      case RouteFailure::InvalidInput:
      case RouteFailure::ReplayMismatch: result.verdict = Verdict::Invalid; break;
      default: result.verdict = Verdict::Blocked; break;
    }
    return result;
  };
  const auto& cfg = config.motion;
  if (!std::isfinite(config.radius_m) || config.radius_m < 0 ||
      graph.switch_cost() != cfg.switch_cost) return result;
  const auto first = evaluate_motion(map, vehicle, start, {}, incoming, cfg);
  if (first.verdict == Verdict::Invalid) return result;
  if (!first.ok()) return fail(classify(first.verdict, RouteFailure::StartRejected));
  const auto last = evaluate_motion(map, vehicle, goal, {}, incoming, cfg);
  if (last.verdict == Verdict::Invalid) return result;
  if (!last.ok()) return fail(classify(last.verdict, RouteFailure::GoalRejected));

  const Connections links(map, graph, vehicle, first.end, last.end, config);
  result.start_links = links.entries.size();
  result.direct_links = links.exits.back().size();
  for (HubId i = 0; i < graph.hubs().size(); ++i) result.goal_links += links.exits[i].size();
  if (links.invalid) return result;
  const auto unavailable = [&](RouteFailure fallback) {
    if (links.timeout) return fail(RouteFailure::SampleLimit);
    if (links.unknown) return fail(RouteFailure::UnknownTerrain);
    return fail(fallback);
  };
  if (!result.direct_links && !result.start_links) return unavailable(RouteFailure::StartDisconnected);
  if (!result.direct_links && !result.goal_links) return unavailable(RouteFailure::GoalDisconnected);

  Path path;
  if (!shortest(graph, links, incoming, config.max_expansions, result.expanded, path))
    return fail(RouteFailure::ExpansionLimit);
  if (path.steps.empty()) return unavailable(RouteFailure::NoPath);
  const auto failure = replay(map, graph, vehicle, first.end, last.end, cfg, path, result);
  if (failure != RouteFailure::None) return fail(failure);
  result.verdict = Verdict::Feasible;
  result.failure = RouteFailure::None;
  return result;
}

}  // namespace nav_goal
