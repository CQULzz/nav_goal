#include "nav_goal/motion.hpp"
#include "sweep_detail.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace nav_goal {

bool detail::valid_motion_config(const MotionSweep& sweep, const MotionConfig& cfg) {
  const auto nonnegative = [](double x) { return std::isfinite(x) && x >= 0; };
  return sweep.valid() && sweep.vehicle.min_turn_radius_m > 0 &&
         std::isfinite(cfg.reverse_factor) && cfg.reverse_factor > 0 &&
         nonnegative(cfg.terrain_weight) && nonnegative(cfg.switch_cost) &&
         nonnegative(cfg.pivot_cost_per_rad);
}

namespace {

constexpr double kPositionTolerance = 1e-8;
constexpr double kYawTolerance = 1e-9;

bool finite_pose(const Pose& p) {
  return std::isfinite(p.x_m) && std::isfinite(p.y_m) && std::isfinite(p.yaw_rad);
}

bool valid_request(const detail::MotionSweep& sweep, const MotionConfig& cfg,
                   const Pose& start, Gear incoming) {
  return detail::valid_motion_config(sweep, cfg) && finite_pose(start) &&
         (incoming == Gear::None || incoming == Gear::Forward || incoming == Gear::Reverse);
}

bool valid_command(const MotionPrimitive& cmd) {
  if (!std::isfinite(cmd.length_m) || !std::isfinite(cmd.delta_yaw_rad)) return false;
  if (cmd.action == Action::Pivot) return cmd.length_m == 0 && cmd.delta_yaw_rad != 0;
  return (cmd.action == Action::Forward || cmd.action == Action::Reverse) && cmd.length_m > 0;
}

bool aligned(const Pose& a, const Pose& b) {
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m) <= kPositionTolerance &&
         std::abs(shortest_yaw_delta(a.yaw_rad, b.yaw_rad)) <= kYawTolerance;
}

// Integrate the signed travel along a constant-curvature arc. The midpoint
// heading and sinc form also work in the straight-line limit.
Pose travel_pose(const Pose& start, double signed_distance, double delta) {
  const double half = delta / 2;
  const double chord = signed_distance * (half == 0 ? 1 : std::sin(half) / half);
  return {start.x_m + chord * std::cos(start.yaw_rad + half),
          start.y_m + chord * std::sin(start.yaw_rad + half),
          wrap_yaw(start.yaw_rad + delta)};
}

MotionFailure trace_travel(detail::MotionSweep& sweep, MotionSegment& segment,
                           MotionResult& edge, std::vector<double>& scores) {
  const auto& cmd = segment.primitive;
  if (cmd.length_m < sweep.vehicle.min_turn_radius_m * std::abs(cmd.delta_yaw_rad))
    return MotionFailure::RadiusTooSmall;

  const Pose start = edge.end;
  std::size_t steps;
  if (!sweep.travel_steps(start, cmd.length_m, cmd.delta_yaw_rad, steps))
    return MotionFailure::Sweep;
  const int sign = cmd.action == Action::Forward ? 1 : -1;
  segment.samples.reserve(steps + 1);
  for (std::size_t k = 0; k <= steps; ++k) {
    const double t = static_cast<double>(k) / steps;
    edge.end = travel_pose(start, sign * cmd.length_m * t, cmd.delta_yaw_rad * t);
    detail::CenterSample center;
    if (!sweep.sample(edge.end, center)) return MotionFailure::Sweep;

    // Use the direction of displacement for the independent motion constraint,
    // but the vehicle's actual heading for the score. Ignore cos(3*pi/2) noise.
    const bool west = sign * std::cos(edge.end.yaw_rad) < -1e-14;
    if ((center.forbid_westward && west) || center.risk_score == 0) {
      edge.failure_cell = center.index;
      return center.risk_score == 0 ? MotionFailure::ZeroTravelScore
                                    : MotionFailure::WestwardForbidden;
    }
    segment.samples.push_back(edge.end);
    scores.push_back(center.risk_score);
  }
  return MotionFailure::None;
}

// Only price a fully verified edge. Integrate (1 / T_risk - 1) by the
// trapezoidal rule over equal arc-length intervals, not chord lengths.
bool price(MotionResult& edge, const MotionConfig& cfg, const std::vector<double>& scores) {
  std::size_t index = 0;
  for (auto& segment : edge.segments) {
    const auto& cmd = segment.primitive;
    auto& c = segment.cost;
    if (cmd.action == Action::Pivot) {
      c.pivot = cfg.pivot_cost_per_rad * std::abs(cmd.delta_yaw_rad);
    } else {
      const bool reverse = cmd.action == Action::Reverse;
      const Gear gear = reverse ? Gear::Reverse : Gear::Forward;
      c.switches = edge.gear_out != Gear::None && gear != edge.gear_out ? 1 : 0;
      c.gear_change = cfg.switch_cost * c.switches;
      edge.gear_out = gear;
      c.travel = cmd.length_m * (reverse ? cfg.reverse_factor : 1.0);
      const auto n = segment.samples.size();
      double sum = 0;
      for (std::size_t k = 0; k < n; ++k) {
        const double weight = (k == 0 || k + 1 == n) ? 0.5 : 1.0;
        sum += weight * (1.0 / scores[index++] - 1.0);
      }
      c.terrain = cfg.terrain_weight * c.travel * (sum / (n - 1));
    }
    edge.cost.travel += c.travel;
    edge.cost.terrain += c.terrain;
    edge.cost.gear_change += c.gear_change;
    edge.cost.pivot += c.pivot;
    edge.cost.switches += c.switches;
  }
  return std::isfinite(edge.cost.total());
}

// Unchecked alternatives must not turn a timeout or missing data into a
// definitive rejection. A feasible candidate always wins.
int priority(Verdict verdict) {
  switch (verdict) {
    case Verdict::Feasible: return 4;
    case Verdict::Invalid: return 3;
    case Verdict::Timeout: return 2;
    case Verdict::Unknown: return 1;
    case Verdict::Blocked: return 0;
  }
  return 0;
}

}  // namespace

const char* MotionResult::reason() const {
  switch (failure) {
    case MotionFailure::None: return "none";
    case MotionFailure::InvalidInput: return "invalid_input";
    case MotionFailure::Sweep: return sweep_failure_name(sweep_failure);
    case MotionFailure::RadiusTooSmall: return "radius_too_small";
    case MotionFailure::WestwardForbidden: return "westward_forbidden";
    case MotionFailure::ZeroTravelScore: return "zero_travel_score";
    case MotionFailure::EndpointMismatch: return "endpoint_mismatch";
    case MotionFailure::NoLocalConnection: return "no_local_connection";
  }
  return "invalid_input";
}

MotionResult evaluate_motion(const TerrainMap& map, const Vehicle& vehicle, const Pose& start,
                             const std::vector<MotionPrimitive>& commands, Gear incoming,
                             const MotionConfig& config, std::optional<Pose> goal) {
  return detail::evaluate_candidate(map, vehicle, start, commands, incoming, config, goal, true);
}

MotionResult detail::evaluate_candidate(const TerrainMap& map, const Vehicle& vehicle, const Pose& start,
                                        const std::vector<MotionPrimitive>& commands, Gear incoming,
                                        const MotionConfig& config, std::optional<Pose> goal,
                                        bool collect_cells) {
  MotionSweep sweep{map, vehicle, config.footprint, collect_cells};
  MotionResult edge;
  edge.end = start;
  edge.gear_in = edge.gear_out = incoming;
  if (!valid_request(sweep, config, start, incoming) || (goal && !finite_pose(*goal)) ||
      !std::all_of(commands.begin(), commands.end(), valid_command)) return edge;

  edge.end.yaw_rad = wrap_yaw(start.yaw_rad);
  edge.failure = MotionFailure::None;
  std::vector<double> scores;
  if (commands.empty()) {
    detail::CenterSample center;
    if (!sweep.sample(edge.end, center)) edge.failure = MotionFailure::Sweep;
  }
  for (const auto& cmd : commands) {
    MotionSegment segment{cmd, {}, {}};
    if (cmd.action == Action::Pivot) {
      if (!sweep.pivot(edge.end, cmd.delta_yaw_rad, segment.samples))
        edge.failure = MotionFailure::Sweep;
      else
        edge.end = segment.samples.back();
    } else {
      edge.failure = trace_travel(sweep, segment, edge, scores);
    }
    if (edge.failure != MotionFailure::None) break;
    edge.segments.push_back(std::move(segment));
  }

  sweep.finish();
  edge.samples_checked = sweep.result.samples_checked;
  edge.affected_cells = std::move(sweep.result.affected_cells);
  if (edge.failure == MotionFailure::None && goal && !aligned(edge.end, *goal))
    edge.failure = MotionFailure::EndpointMismatch;
  if (edge.failure == MotionFailure::None && !price(edge, config, scores))
    edge.failure = MotionFailure::InvalidInput;
  if (edge.failure == MotionFailure::None) {
    edge.verdict = Verdict::Feasible;
    return edge;
  }

  edge.segments.clear();
  edge.cost = {};
  edge.gear_out = incoming;
  if (edge.failure == MotionFailure::Sweep) {
    edge.verdict = sweep.result.verdict;
    edge.sweep_failure = sweep.result.failure;
    if (sweep.result.has_failure_pose) edge.end = sweep.result.first_failure_pose;
    if (sweep.result.has_failure_cell) edge.failure_cell = sweep.result.first_failure_cell;
  } else {
    edge.verdict = edge.failure == MotionFailure::InvalidInput ? Verdict::Invalid : Verdict::Blocked;
  }
  return edge;
}

std::vector<MotionResult> detail::local_candidates(const TerrainMap& map, const Vehicle& vehicle,
                                                    const Pose& start, const Pose& goal, Gear incoming,
                                                    const MotionConfig& config, bool collect_cells) {
  MotionResult failure;
  failure.end = start;
  failure.gear_in = failure.gear_out = incoming;
  const double dx = goal.x_m - start.x_m, dy = goal.y_m - start.y_m;
  const double distance = std::hypot(dx, dy);
  if (!valid_request({map, vehicle, config.footprint}, config, start, incoming) ||
      !finite_pose(goal) || !std::isfinite(distance)) return {failure};

  std::vector<MotionResult> candidates;
  const auto consider = [&](const std::vector<MotionPrimitive>& commands) {
    candidates.push_back(evaluate_candidate(map, vehicle, start, commands, incoming,
                                             config, goal, collect_cells));
  };
  const double yaw = wrap_yaw(start.yaw_rad);
  const double delta = shortest_yaw_delta(yaw, goal.yaw_rad);
  if (distance <= kPositionTolerance) {
    std::vector<MotionPrimitive> commands;
    if (std::abs(delta) > kYawTolerance) commands.push_back({Action::Pivot, 0, delta});
    consider(commands);
    return candidates;
  }

  // An arc's chord is parallel to the midpoint tangent. At a half turn
  // either signed angle can reach the goal, but in opposite gears.
  const auto direct = [&](double turn) {
    const double half = turn / 2;
    const double mid = yaw + half;
    const double along = dx * std::cos(mid) + dy * std::sin(mid);
    const double lateral = dy * std::cos(mid) - dx * std::sin(mid);
    if (std::abs(lateral) > kPositionTolerance) return;
    double length = half == 0 ? distance : distance * (half / std::sin(half));
    // Inverting a chord at the minimum radius can round just below the
    // limit. Propose a legal arc and still verify its actual endpoint.
    const double minimum = vehicle.min_turn_radius_m * std::abs(turn);
    if (length < minimum && minimum - length <= kPositionTolerance) length = minimum;
    consider({{along > 0 ? Action::Forward : Action::Reverse, length, turn}});
  };
  direct(delta);
  if (kPi - std::abs(delta) <= kYawTolerance) direct(delta - std::copysign(2 * kPi, delta));

  for (const auto action : {Action::Forward, Action::Reverse}) {
    const int sign = action == Action::Forward ? 1 : -1;
    const double half = delta / 2;
    const double mid = yaw + half;
    // Solve displacement = entry straight + minimum-radius arc + exit straight.
    // The columns of the 2x2 system are the two signed travel directions.
    const double det = std::sin(delta);
    if (std::abs(det) > kYawTolerance) {
      const double radius = vehicle.min_turn_radius_m;
      const double chord = sign * 2 * radius * std::sin(std::abs(half));
      const double x = dx - chord * std::cos(mid), y = dy - chord * std::sin(mid);
      const double entry = sign * (x * std::sin(yaw + delta) - y * std::cos(yaw + delta)) / det;
      const double exit = sign * (y * std::cos(yaw) - x * std::sin(yaw)) / det;
      if (entry >= -kPositionTolerance && exit >= -kPositionTolerance &&
          (entry > kPositionTolerance || exit > kPositionTolerance)) {
        std::vector<MotionPrimitive> commands;
        if (entry > kPositionTolerance) commands.push_back({action, entry, 0});
        commands.push_back({action, radius * std::abs(delta), delta});
        if (exit > kPositionTolerance) commands.push_back({action, exit, 0});
        consider(commands);
      }
    }

    if (vehicle.supports_pivot) {
      const double body = std::atan2(sign * dy, sign * dx);
      const double before = shortest_yaw_delta(yaw, body);
      const double after = shortest_yaw_delta(body, goal.yaw_rad);
      std::vector<MotionPrimitive> commands;
      if (std::abs(before) > kYawTolerance) commands.push_back({Action::Pivot, 0, before});
      commands.push_back({action, distance, 0});
      if (std::abs(after) > kYawTolerance) commands.push_back({Action::Pivot, 0, after});
      if (commands.size() > 1) consider(commands);
    }
  }
  if (candidates.empty()) {
    failure.verdict = Verdict::Blocked;
    failure.failure = MotionFailure::NoLocalConnection;
    candidates.push_back(std::move(failure));
  }
  return candidates;
}

MotionResult connect_local(const TerrainMap& map, const Vehicle& vehicle, const Pose& start,
                           const Pose& goal, Gear incoming, const MotionConfig& config) {
  auto candidates = detail::local_candidates(map, vehicle, start, goal, incoming, config, true);
  auto best = candidates.begin();
  for (auto it = candidates.begin() + 1; it != candidates.end(); ++it) {
    if (priority(it->verdict) > priority(best->verdict) ||
        (it->ok() && best->ok() && it->cost.total() < best->cost.total()))
      best = it;
  }
  return std::move(*best);
}

}  // namespace nav_goal
