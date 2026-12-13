#include "nav_goal/frontier.hpp"

#include <cmath>
#include <functional>
#include <queue>
#include <tuple>
#include <utility>

namespace nav_goal {
namespace {

constexpr double inf = std::numeric_limits<double>::infinity();
constexpr Gear gears[] = {Gear::None, Gear::Forward, Gear::Reverse};

struct Return {
  double cost{inf};
  std::optional<HubId> anchor;
};
using Returns = std::vector<std::array<std::array<Return, 3>, kHeadings>>;

// Reverse the T8 state transitions, not the motions. The reverse of an
// edge may have several predecessor gears, each with its own switch fee.
Returns return_paths(const Roadmap& graph) {
  Returns result(graph.hubs().size());
  std::vector<std::vector<const DirectedEdge*>> incoming(result.size());
  for (const auto& edge : graph.edges()) incoming[edge.to].push_back(&edge);
  using Item = std::tuple<double, HubId, std::size_t, Gear>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
  const auto relax = [&](HubId id, std::size_t k, Gear gear, double price, HubId anchor) {
    auto& label = result[id][k][static_cast<unsigned>(gear)];
    if (price < label.cost) {
      label = {price, anchor};
      queue.emplace(price, id, k, gear);
    }
  };

  for (HubId id = 0; id < result.size(); ++id) {
    const auto& hub = graph.hubs()[id];
    if (!hub.seed.roles.count(SeedRole::Turnaround)) continue;
    for (std::size_t k = 0; k < kHeadings; ++k) {
      const auto opposite = (k + 4) % kHeadings;
      if (!(hub.seed.component & (1u << k)) || !(hub.seed.component & (1u << opposite))) continue;
      for (Gear gear : gears) relax(id, k, gear, hub.site.graph.cost(k, opposite), id);
    }
  }
  while (!queue.empty()) {
    const auto [cost, id, k, gear] = queue.top();
    queue.pop();
    const auto& here = result[id][k][static_cast<unsigned>(gear)];
    if (here.cost != cost) continue;
    for (const auto* e : incoming[id]) {
      if (e->arrival != k) continue;
      const auto& from = graph.hubs()[e->from];
      for (Gear before : gears) {
        if (e->exit_gear(before) != gear) continue;
        const double base = cost + e->cost(before, graph.switch_cost());
        for (std::size_t h = 0; h < kHeadings; ++h)
          if (from.seed.component & (1u << h))
            relax(e->from, h, before, base + from.site.graph.cost(h, e->departure), *here.anchor);
      }
    }
  }
  return result;
}

// T12 marks whole components. Recheck the actual direction and skip
// unknown cells hidden immediately behind a known hard surface.
bool faces_unknown(const MapSnapshot& map, Pose p, double probe) {
  const auto sample = [&](double d) {
    const auto cell = map.index(p.x_m + d * std::cos(p.yaw_rad),
                                p.y_m + d * std::sin(p.yaw_rad));
    return map.at(cell.i, cell.j).status;
  };
  if (sample(probe) != TerrainStatus::Unknown) return false;
  for (double d = map.resolution_m() / 2; d < probe; d += map.resolution_m() / 2)
    if (sample(d) == TerrainStatus::HardObstacle) return false;
  return true;
}

}  // namespace

const char* FrontierPlan::reason() const {
  switch (kind) {
    case PlanKind::Goal: return "goal_route";
    case PlanKind::Frontier:
      return selected && candidates[*selected].rear_probe ? "rear_frontier" : "frontier";
    case PlanKind::NoFrontier: return "no_frontier";
    case PlanKind::Unreachable: return "no_reachable_frontier";
    case PlanKind::Unsafe: return "no_known_return";
    case PlanKind::Invalid: return "invalid_input";
    case PlanKind::Timeout: return "search_timeout";
  }
  return "invalid_input";
}

FrontierPlan plan_frontier(const MapSnapshot& map, const RepairView& view, const Vehicle& car,
                           Pose start, Pose goal, Gear gear, const FrontierConfig& cfg,
                           const std::set<CellIndex>& excluded) {
  FrontierPlan plan;
  if (!cfg.solve || map.version() != view.version || !std::isfinite(cfg.probe_m) || cfg.probe_m <= 0 ||
      cfg.probe_m > 512 * map.resolution_m() ||
      (!view.frontiers.empty() && *view.frontiers.rbegin() >= view.graph.hubs().size()))
    return plan;
  for (double weight : {cfg.penalty, cfg.distance_weight, cfg.alignment_weight, cfg.return_weight})
    if (!std::isfinite(weight) || weight < 0) return plan;

  plan.prefix = cfg.solve(map, view.graph, car, start, goal, gear, cfg.route);
  plan.goal_failure = plan.prefix.failure;
  if (plan.prefix.ok()) {
    plan.kind = PlanKind::Goal;
    return plan;
  }
  if (plan.prefix.verdict == Verdict::Timeout) {
    plan.kind = PlanKind::Timeout;
    return plan;
  }
  if (plan.prefix.verdict == Verdict::Invalid || plan.goal_failure == RouteFailure::StartRejected)
    return plan;
  plan.kind = PlanKind::NoFrontier;
  if (view.frontiers.empty() && !cfg.rear_observation) return plan;
  const auto returns = return_paths(view.graph);
  double best = inf;
  std::optional<PlanKind> incomplete;
  const auto consider = [&](HubId id, bool rear) {
    const auto& hub = view.graph.hubs()[id];
    if (excluded.count(hub.seed.cell)) return;
    for (std::size_t k = 0; k < kHeadings; ++k) {
      if (!(hub.seed.component & cfg.headings & (1u << k))) continue;
      const auto p = hub.pose(k);
      auto ray = p;
      if (rear) ray.yaw_rad = motion_yaw(p.yaw_rad, Action::Reverse);
      if (!faces_unknown(map, ray, cfg.probe_m)) continue;
      auto& c = plan.candidates.emplace_back();
      c.hub = id;
      c.pose = p;
      c.rear_probe = rear;
      const double dx = goal.x_m - p.x_m, dy = goal.y_m - p.y_m;
      c.distance = std::hypot(dx, dy);
      c.alignment = std::abs(shortest_yaw_delta(ray.yaw_rad,
          c.distance > 1e-8 ? std::atan2(dy, dx) : goal.yaw_rad));
      auto route = cfg.solve(map, view.graph, car, start, p, gear, cfg.route);
      if (route.verdict == Verdict::Invalid) incomplete = PlanKind::Invalid;
      if (route.verdict == Verdict::Timeout && !incomplete) incomplete = PlanKind::Timeout;
      c.outbound = route.cost;
      c.return_cost = inf;
      c.reachable = route.ok();
      c.arrival = route.gear_out;
      if (plan.kind == PlanKind::NoFrontier) plan.kind = PlanKind::Unreachable;
      if (!c.reachable || route.legs.empty()) continue;
      // A pivot in place reveals nothing to a panoramic scanner. Require
      // real progress behind the vehicle and a verified reverse arrival.
      if (rear && (route.gear_out != Gear::Reverse ||
                   (p.x_m - start.x_m) * std::cos(ray.yaw_rad) +
                   (p.y_m - start.y_m) * std::sin(ray.yaw_rad) <= 1e-8)) continue;
      const auto& back = returns[id][k][static_cast<unsigned>(route.gear_out)];
      c.return_cost = back.cost;
      c.anchor = back.anchor;
      c.risky = !c.anchor;
      c.penalty = c.risky ? cfg.penalty : 0;
      if (c.risky && cfg.risk == RiskPolicy::Reject) {
        if (!plan.selected) plan.kind = PlanKind::Unsafe;
        continue;
      }
      c.score = c.outbound + cfg.distance_weight * c.distance + cfg.alignment_weight * c.alignment +
                (c.risky ? c.penalty : cfg.return_weight * c.return_cost);
      if (c.score < best) {
        best = c.score;
        plan.selected = plan.candidates.size() - 1;
        plan.prefix = std::move(route);
        plan.kind = PlanKind::Frontier;
      }
    }
  };
  for (const auto id : view.frontiers) consider(id, false);
  // T12's forward-facing flag may belong to a different, unreachable
  // rotation component. Never borrow that component or its return price.
  if (cfg.rear_observation && !incomplete &&
      (plan.kind == PlanKind::NoFrontier || plan.kind == PlanKind::Unreachable)) {
    for (HubId id = 0; id < view.graph.hubs().size(); ++id) consider(id, true);
  }
  // An exhausted budget is not evidence that the frontier is unreachable.
  if (!plan.selected && incomplete) plan.kind = *incomplete;
  return plan;
}

}  // namespace nav_goal
