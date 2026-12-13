#include "nav_goal/dense.hpp"
#include "sweep_detail.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <queue>
#include <tuple>
#include <utility>

namespace nav_goal {
namespace {

constexpr double kStep = kPi / 4;
constexpr double kInf = std::numeric_limits<double>::infinity();

struct State {
  int i{}, j{}, heading{};
  Gear gear{Gear::None};

  auto key() const { return std::tie(i, j, heading, gear); }
  bool operator<(const State& b) const { return key() < b.key(); }
  bool operator!=(const State& b) const { return key() != b.key(); }
};

struct Move {
  int di, dj, heading;
  std::vector<MotionPrimitive> commands;
};

using Library = std::array<std::vector<Move>, kHeadings>;

// A circular fillet consumes R*tan(22.5 degrees) of each tangent. Extend
// each tangent to an integral number of axial or diagonal lattice steps.
// This gives exact lattice endpoints without rounding a driven arc.
Library make_moves(const Vehicle& car, double spacing, bool cardinal_only) {
  constexpr int dx[] = {1, 1, 0, -1, -1, -1, 0, 1};
  constexpr int dy[] = {0, 1, 1, 1, 0, -1, -1, -1};
  const double tangent = car.min_turn_radius_m * std::tan(kStep / 2);
  const auto stride = [spacing](int k) { return (k % 2 ? std::sqrt(2.) : 1.) * spacing; };
  Library moves;
  for (int k = 0; k < 8; ++k) {
    for (int sign : {1, -1}) {
      if (cardinal_only && k % 2) continue;
      const auto action = sign > 0 ? Action::Forward : Action::Reverse;
      moves[k].push_back({sign * dx[k], sign * dy[k], k, {{action, stride(k), 0}}});
      if (cardinal_only) continue;
      for (int turn : {1, -1}) {
        const int h = (k + turn + 8) % 8;
        const int a = static_cast<int>(std::ceil(tangent / stride(k)));
        const int b = static_cast<int>(std::ceil(tangent / stride(h)));
        const double entry = a * stride(k) - tangent, exit = b * stride(h) - tangent;
        Move arc{sign * (a * dx[k] + b * dx[h]), sign * (a * dy[k] + b * dy[h]), h, {}};
        if (entry > 0) arc.commands.push_back({action, entry, 0});
        arc.commands.push_back({action, car.min_turn_radius_m * kStep, turn * kStep});
        if (exit > 0) arc.commands.push_back({action, exit, 0});
        moves[k].push_back(std::move(arc));
      }
    }
    if (car.supports_pivot) {
      for (int turn : {1, -1})
        moves[k].push_back({0, 0, (k + turn + 8) % 8, {{Action::Pivot, 0, turn * kStep}}});
    }
  }
  return moves;
}

bool inside(const DenseBounds& bounds, const Pose& p) {
  return p.x_m >= bounds.min_x_m && p.x_m < bounds.max_x_m &&
         p.y_m >= bounds.min_y_m && p.y_m < bounds.max_y_m && std::isfinite(p.yaw_rad);
}

bool aligned(const Pose& a, const Pose& b) {
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m) <= 1e-8 &&
         std::abs(shortest_yaw_delta(a.yaw_rad, b.yaw_rad)) <= 1e-9;
}

struct Lattice {
  Pose start;
  double spacing, offset, c, s;

  Pose pose(const State& q) const {
    return {start.x_m + (q.i * c - q.j * s) * spacing,
            start.y_m + (q.i * s + q.j * c) * spacing,
            wrap_yaw(offset + q.heading * kStep)};
  }

  bool on_grid(const Pose& goal) const {
    const double x = (goal.x_m - start.x_m) / spacing, y = (goal.y_m - start.y_m) / spacing;
    State near{static_cast<int>(std::round(c * x + s * y)),
               static_cast<int>(std::round(c * y - s * x)),
               static_cast<int>(heading_bin(wrap_yaw(goal.yaw_rad) - offset))};
    return aligned(pose(near), goal);
  }
};

struct Label {
  double g{kInf};
  State parent{};
  std::size_t move{};
};

struct Item {
  double f, g;
  State state;

  bool operator<(const Item& b) const {
    if (f != b.f) return f > b.f;
    if (g != b.g) return g < b.g;
    return b.state < state;
  }
};

}  // namespace

const char* DenseResult::reason() const {
  switch (failure) {
    case DenseFailure::None: return "none";
    case DenseFailure::InvalidInput: return "invalid_input";
    case DenseFailure::StartRejected: return "start_rejected";
    case DenseFailure::GoalRejected: return "goal_rejected";
    case DenseFailure::ExpansionLimit: return "expansion_limit";
    case DenseFailure::SampleLimit: return "sample_limit";
    case DenseFailure::UnknownTerrain: return "unknown_terrain";
    case DenseFailure::NoPath: return "no_path";
    case DenseFailure::ReplayMismatch: return "replay_mismatch";
  }
  return "invalid_input";
}

DenseResult search_dense(const TerrainMap& map, const DenseBounds& bounds,
                         const Vehicle& vehicle, const Pose& start, const Pose& goal,
                         Gear incoming, const DenseConfig& config) {
  DenseResult result;
  result.gear_in = result.gear_out = incoming;
  const auto fail = [&](Verdict verdict, DenseFailure failure) {
    result.verdict = verdict;
    result.failure = failure;
    result.poses.clear();
    result.edges.clear();
    return result;
  };
  // Bound all lattice index conversions and additions, including rotated axes.
  const double span = std::hypot(bounds.max_x_m - bounds.min_x_m, bounds.max_y_m - bounds.min_y_m);
  const double spacing = config.spacing_m;
  if (!inside(bounds, start) || !inside(bounds, goal) || !std::isfinite(spacing) ||
      spacing <= 2e-8 || !std::isfinite(span) || span / spacing > 1e8 ||
      vehicle.min_turn_radius_m / spacing > 1e8 ||
      (config.algorithm != DenseAlgorithm::Dijkstra && config.algorithm != DenseAlgorithm::AStar))
    return result;

  const auto& cfg = config.motion;
  const auto first = evaluate_motion(map, vehicle, start, {}, incoming, cfg);
  if (!first.ok()) return fail(first.verdict, DenseFailure::StartRejected);
  const auto last = evaluate_motion(map, vehicle, goal, {}, incoming, cfg);
  if (!last.ok()) return fail(last.verdict, DenseFailure::GoalRejected);

  const State root{0, 0, static_cast<int>(heading_bin(start.yaw_rad)), incoming};
  const double offset = shortest_yaw_delta(root.heading * kStep, start.yaw_rad);
  const Lattice grid{first.end, spacing, offset, std::cos(offset), std::sin(offset)};
  const auto library = make_moves(vehicle, spacing, config.cardinal_only);
  const bool exact = grid.on_grid(goal);
  if (config.cardinal_only && !exact) return fail(Verdict::Invalid, DenseFailure::InvalidInput);
  const auto distance = [&](const Pose& p) { return std::hypot(goal.x_m - p.x_m, goal.y_m - p.y_m); };
  const auto heuristic = [&](const Pose& p) {
    // Travel dominates chord length times the cheaper gear factor. Terrain,
    // pivots and gear changes are nonnegative. Allow T3's terminal tolerance.
    if (config.algorithm == DenseAlgorithm::Dijkstra) return 0.0;
    return std::max(0.0, distance(p) - 1e-8) * std::min(1.0, cfg.reverse_factor);
  };

  std::map<State, Label> labels;
  std::priority_queue<Item> queue;
  labels[root].g = 0;
  queue.push({heuristic(start), 0, root});
  bool unknown = false;
  double best = kInf;
  State arrival;
  std::vector<MotionPrimitive> terminal;

  while (!queue.empty()) {
    const Item item = queue.top();
    queue.pop();
    const auto& u = item.state;
    if (item.g != labels.at(u).g) continue;
    if (item.f >= best) break;
    const Pose here = grid.pose(u);
    if (aligned(here, goal)) {
      best = item.g;
      arrival = u;
      break;
    }
    if (result.expanded == config.max_expansions)
      return fail(Verdict::Timeout, DenseFailure::ExpansionLimit);
    ++result.expanded;

    // An off-grid terminal is a sink. Do not stop at the first connection:
    // a later approach may cost less, especially with a different entry gear.
    if (!exact && distance(here) <= std::sqrt(2.) * spacing + 1e-8) {
      ++result.evaluated;
      const auto edge = connect_local(map, vehicle, here, goal, u.gear, cfg);
      if (edge.verdict == Verdict::Timeout) return fail(Verdict::Timeout, DenseFailure::SampleLimit);
      if (edge.verdict == Verdict::Invalid) return fail(Verdict::Invalid, DenseFailure::InvalidInput);
      unknown |= edge.verdict == Verdict::Unknown;
      if (edge.ok() && item.g + edge.cost.total() < best) {
        best = item.g + edge.cost.total();
        arrival = u;
        terminal.clear();
        for (const auto& seg : edge.segments) terminal.push_back(seg.primitive);
      }
    }

    const auto& moves = library[u.heading];
    for (std::size_t n = 0; n < moves.size(); ++n) {
      const auto& move = moves[n];
      const auto action = move.commands.front().action;
      const Gear gear = action == Action::Pivot ? u.gear :
                        action == Action::Reverse ? Gear::Reverse : Gear::Forward;
      const State v{u.i + move.di, u.j + move.dj, move.heading, gear};
      const Pose target = grid.pose(v);
      if (!inside(bounds, target)) continue;
      auto& label = labels[v];
      // Avoid a sweep when even a zero terrain penalty cannot improve this arrival.
      double lower = 0;
      for (const auto& cmd : move.commands)
        lower += action == Action::Pivot ? cfg.pivot_cost_per_rad * kStep :
                 cmd.length_m * (gear == Gear::Reverse ? cfg.reverse_factor : 1.0);
      if (u.gear != Gear::None && gear != u.gear) lower += cfg.switch_cost;
      if (item.g + lower >= label.g) continue;

      ++result.evaluated;
      const auto edge = detail::evaluate_candidate(map, vehicle, here, move.commands, u.gear,
                                                   cfg, target, false);
      if (edge.verdict == Verdict::Timeout) return fail(Verdict::Timeout, DenseFailure::SampleLimit);
      if (edge.verdict == Verdict::Invalid) return fail(Verdict::Invalid, DenseFailure::InvalidInput);
      unknown |= edge.verdict == Verdict::Unknown;
      if (!edge.ok()) continue;
      const double next = item.g + edge.cost.total();
      if (next < label.g) {
        label = {next, u, n};
        queue.push({next + heuristic(target), next, v});
      }
    }
  }
  if (!std::isfinite(best))
    return unknown ? fail(Verdict::Unknown, DenseFailure::UnknownTerrain)
                   : fail(Verdict::Blocked, DenseFailure::NoPath);

  // Reprice exactly the edges of the finite graph. Even a one-ulp drift in
  // the seed of an edge can put a later sample on the other side of a cell
  // boundary. Separately verify the commands chained from actual endpoints.
  std::vector<State> chain;
  for (State v = arrival; v != root; v = labels.at(v).parent) chain.push_back(v);
  result.poses.push_back(first.end);
  Pose actual = first.end;
  double replayed = 0;
  Gear gear = incoming;
  const auto append = [&](const State& parent, const std::vector<MotionPrimitive>& commands,
                          const Pose& target) {
    const Pose from = grid.pose(parent);
    if (gear != parent.gear || !aligned(result.poses.back(), from)) return false;
    auto edge = evaluate_motion(map, vehicle, from, commands, gear, cfg, target);
    if (!edge.ok()) return false;
    const auto chained = detail::evaluate_candidate(map, vehicle, actual, commands, gear,
                                                    cfg, target, false);
    if (!chained.ok() || chained.gear_out != edge.gear_out || !aligned(chained.end, edge.end))
      return false;
    actual = chained.end;
    replayed += edge.cost.total();
    gear = edge.gear_out;
    result.poses.push_back(edge.end);
    result.edges.push_back(std::move(edge));
    return true;
  };
  for (auto it = chain.rbegin(); it != chain.rend(); ++it) {
    const auto& label = labels.at(*it);
    const auto& move = library[label.parent.heading][label.move];
    if (!append(label.parent, move.commands, grid.pose(*it)) || gear != it->gear)
      return fail(Verdict::Invalid, DenseFailure::ReplayMismatch);
  }
  if ((!terminal.empty() && !append(arrival, terminal, goal)) ||
      !aligned(result.poses.back(), goal) || !aligned(actual, goal) ||
      std::abs(replayed - best) > 1e-6)
    return fail(Verdict::Invalid, DenseFailure::ReplayMismatch);
  result.cost = replayed;
  result.gear_out = gear;
  result.verdict = Verdict::Feasible;
  result.failure = DenseFailure::None;
  return result;
}

}  // namespace nav_goal
