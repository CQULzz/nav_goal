#include "nav_goal/local.hpp"

#include <algorithm>
#include <cmath>

namespace nav_goal {

LocalStep local_step(const TerrainMap& map, const Vehicle& car, Pose start, Gear gear,
                     const std::vector<MotionPrimitive>& commands,
                     const LocalLimits& limits, const MotionConfig& cfg) {
  LocalStep result;
  result.motion.end = start;
  result.motion.gear_in = result.motion.gear_out = gear;
  if (commands.empty() || !std::isfinite(limits.travel_m) || limits.travel_m <= 0 ||
      !std::isfinite(limits.yaw_rad) || limits.yaw_rad <= 0) return result;

  const auto& first = commands.front();
  const double angle = std::abs(first.delta_yaw_rad);
  if (!std::isfinite(first.length_m) || !std::isfinite(angle) ||
      (first.action == Action::Pivot && first.length_m != 0)) return result;
  if (first.action != Action::Pivot && first.length_m < car.min_turn_radius_m * angle) {
    // Reject the original curvature before a shorter piece can round it away.
    result.motion = evaluate_motion(map, car, start, {first}, gear, cfg);
    return result;
  }

  double fraction = 1;
  if (first.length_m > limits.travel_m) fraction = limits.travel_m / first.length_m;
  if (angle > limits.yaw_rad) fraction = std::min(fraction, limits.yaw_rad / angle);
  if (fraction <= 0 || 1 - fraction == 1) return result;

  // Scale signed yaw and arc length together. At the minimum radius, rounding
  // a product can put either piece just below T3's strict curvature bound.
  const auto piece = [&](double scale, bool prefix) {
    MotionPrimitive p{first.action, first.length_m * scale, first.delta_yaw_rad * scale};
    if (prefix) {
      p.length_m = std::min(p.length_m, limits.travel_m);
      p.delta_yaw_rad = std::clamp(p.delta_yaw_rad, -limits.yaw_rad, limits.yaw_rad);
    }
    if (p.action != Action::Pivot && p.length_m < car.min_turn_radius_m * std::abs(p.delta_yaw_rad))
      p.delta_yaw_rad = std::copysign(std::nextafter(p.length_m / car.min_turn_radius_m, 0.),
                                      p.delta_yaw_rad);
    return p;
  };
  result.motion = evaluate_motion(map, car, start, {piece(fraction, true)}, gear, cfg);
  if (!result.motion.ok()) return result;
  if (fraction < 1) result.remaining.push_back(piece(1 - fraction, false));
  result.remaining.insert(result.remaining.end(), commands.begin() + 1, commands.end());
  return result;
}

}  // namespace nav_goal
