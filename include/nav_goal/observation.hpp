#pragma once

#include "nav_goal/map.hpp"

namespace nav_goal {

struct SensorConfig {
  double range_m{6};
  double fov_rad{kPi};  // Full angle centered on the vehicle's heading, (0, 2π].
};

// Sensor-side only. Returns visible cell centers and channels in world axes,
// ordered by row then column. The first hard surface is visible, not cells
// behind it. A scan is bounded to a radius of 512 cells.
ObservationFrame observe(const TerrainMap& truth, Pose pose, std::uint64_t id,
                         double stamp_s, const SensorConfig& config = {});

}  // namespace nav_goal
