#include "nav_goal/navigator.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace nav_goal {
namespace {

bool matches(Pose a, Pose b, double distance = 1e-8, double angle = 1e-9) {
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m) <= distance &&
         std::abs(shortest_yaw_delta(a.yaw_rad, b.yaw_rad)) <= angle;
}

struct Recovery {
  std::vector<MotionPrimitive> commands;
  Pose end{};
  double cost{std::numeric_limits<double>::infinity()};
};

// Seek a bay at the current heading bin, then use the exact T4 turn.
// A nearby but disconnected bay contributes no candidate.
Recovery retreat(const MapSnapshot& map, const RepairView& view, const Vehicle& car,
                 Pose actual, Gear gear, const RouteConfig& cfg) {
  Recovery best;
  const auto k = heading_bin(actual.yaw_rad), opposite = (k + 4) % kHeadings;
  for (const auto& hub : view.graph.hubs()) {
    if (!hub.seed.roles.count(SeedRole::Turnaround) ||
        !(hub.seed.component & (1u << k)) || !(hub.seed.component & (1u << opposite))) continue;
    const auto route = search_route(map, view.graph, car, actual, hub.pose(k), gear, cfg);
    if (!route.ok()) continue;
    auto commands = route.commands();
    const auto turns = hub.site.graph.path(k, opposite)->commands();
    commands.insert(commands.end(), turns.begin(), turns.end());
    const auto end = hub.pose(opposite);
    const auto check = evaluate_motion(map, car, actual, commands, gear, cfg.motion, end);
    if (check.ok() && check.cost.total() < best.cost)
      best = {std::move(commands), end, check.cost.total()};
  }
  return best;
}

}  // namespace

bool should_switch(double old_cost, double new_cost, double improvement) {
  return std::isfinite(new_cost) && new_cost >= 0 && new_cost < old_cost * (1 - improvement);
}

Navigator::Navigator(Vehicle car, Pose goal, NavigationConfig config)
    : car_(car), goal_(goal), cfg_(config) {
  if (!std::isfinite(goal.x_m) || !std::isfinite(goal.y_m) || !std::isfinite(goal.yaw_rad) ||
      !std::isfinite(cfg_.position_m) || cfg_.position_m < 0 ||
      !std::isfinite(cfg_.yaw_rad) || cfg_.yaw_rad < 0 ||
      !(cfg_.improvement >= 0 && cfg_.improvement < 1) || !cfg_.failure_limit || !cfg_.cooldown)
    throw std::invalid_argument("invalid navigation settings");
}

void Navigator::request_turnaround() {
  recovering_ = true;
  path_.reset();
  issued_ = {};
}

void Navigator::report_failure(CellIndex frontier) {
  if (path_ && path_->exploration == frontier) {
    path_.reset();
    issued_ = {};
  }
  auto& f = failures_[frontier];
  if (++f.count >= cfg_.failure_limit) {
    f.until = clock_ + cfg_.cooldown;
    f.count = 0;
  }
}

Decision Navigator::update(const MapSnapshot& map, const RepairView& view, Pose actual, Gear gear) {
  ++clock_;
  Decision out;
  out.version = map.version();
  const auto stop = [&](const char* reason) {
    path_.reset();
    issued_ = {};
    out.reason = reason;
    return out;
  };
  const auto& route = cfg_.frontier.route;
  if (map.version() != view.version) return stop("stale_view");
  if (!evaluate_motion(map, car_, actual, {}, gear, route.motion).ok()) return stop("invalid_pose");
  if (matches(actual, goal_, cfg_.position_m, cfg_.yaw_rad)) {
    out.status = NavigationStatus::Reached;
    return stop("reached");
  }

  // A repeated query at the original pose consumes nothing. An unexpected
  // deviation drops the old cursor and reconnects from the measured pose.
  if (path_) {
    if (gear == issued_.motion.gear_out && matches(actual, issued_.motion.end)) {
      path_->commands = std::move(issued_.remaining);
      path_->start = actual;
      path_->gear = gear;
      if (path_->commands.empty()) {
        if (path_->turnaround) recovering_ = false;
        if (path_->exploration) failures_.erase(*path_->exploration);
        path_.reset();
      }
    } else if (gear != path_->gear || !matches(actual, path_->start)) {
      path_.reset();
    }
  }
  issued_ = {};
  Gear arrival = gear;
  if (path_) {
    const auto old = evaluate_motion(map, car_, actual, path_->commands, gear, route.motion, path_->end);
    if (!old.ok()) {
      if (path_->exploration) report_failure(*path_->exploration);
      return stop("route_blocked");  // A barrier before any replacement.
    }
    arrival = old.gear_out;
    out.cost = old.cost.total();
    out.reason = "keep";
  }

  if (recovering_) {
    if (!path_) {
      auto back = retreat(map, view, car_, actual, gear, route);
      if (back.commands.empty()) return stop("no_turnaround");
      path_.emplace();
      path_->start = actual;
      path_->gear = gear;
      path_->turnaround = path_->end = back.end;
      path_->commands = std::move(back.commands);
      out.cost = back.cost;
    }
    out.reason = "turnaround";
  } else {
    std::set<CellIndex> excluded;
    for (const auto& [cell, f] : failures_)
      if (clock_ <= f.until) excluded.insert(cell);
    const auto fresh = plan_frontier(map, view, car_, actual, goal_, gear, cfg_.frontier, excluded);
    if (!fresh.prefix.ok()) {
      if (!excluded.empty() && fresh.kind == PlanKind::NoFrontier) return stop("cooldown");
      return stop(fresh.reason());
    }

    // Compare like for like. A genuine goal route takes priority over
    // exploration. Discard a revealed or excluded frontier.
    const auto* choice = fresh.selected ? &fresh.candidates.at(*fresh.selected) : nullptr;
    bool keep = false;
    if (path_ && !path_->frontier && !choice)
      keep = !should_switch(out.cost, fresh.prefix.cost, cfg_.improvement);
    if (path_ && path_->frontier && choice) {
      for (const auto& c : fresh.candidates) {
        // Return prices depend on the last gear. Do not reuse a quote
        // obtained for a different arrival state.
        if (c.arrival != arrival || !matches(c.pose, *path_->frontier) ||
            !std::isfinite(c.score)) continue;
        const double old_score = out.cost + c.score - c.outbound;
        keep = !should_switch(old_score, choice->score, cfg_.improvement);
        path_->risky = c.risky;
        break;
      }
    }
    if (!keep) {
      out.reason = path_ ? "switch" : fresh.reason();
      path_.emplace();
      path_->start = actual;
      path_->gear = gear;
      path_->end = fresh.prefix.end;
      path_->commands = fresh.prefix.commands();
      out.cost = fresh.prefix.cost;
      if (choice) {
        path_->frontier = choice->pose;
        path_->exploration = map.index(choice->pose.x_m, choice->pose.y_m);
        path_->risky = choice->risky;
      }
    }
  }

  issued_ = local_step(map, car_, actual, gear, path_->commands, cfg_.local, route.motion);
  if (!issued_.motion.ok()) {
    if (path_->exploration) report_failure(*path_->exploration);
    return stop("local_blocked");
  }
  out.local = issued_.motion;
  out.status = NavigationStatus::Move;
  out.frontier = path_->frontier;
  out.turnaround = path_->turnaround;
  out.risky = path_->risky;
  return out;
}

}  // namespace nav_goal
