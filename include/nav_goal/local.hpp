#pragma once

#include "nav_goal/motion.hpp"

namespace nav_goal {

struct LocalLimits {
  double travel_m{2};
  double yaw_rad{kPi / 4};
};

struct LocalStep {
  MotionResult motion;
  std::vector<MotionPrimitive> remaining;  // Unverified tail, including any partial primitive.
};

// Recheck at most one primitive on the supplied snapshot. Continue from its
// actual end and gear_out. Empty input and failures return no commands.
LocalStep local_step(const TerrainMap& map, const Vehicle& car, Pose start, Gear gear,
                     const std::vector<MotionPrimitive>& commands,
                     const LocalLimits& limits = {}, const MotionConfig& cfg = {});

}  // namespace nav_goal
