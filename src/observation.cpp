#include "nav_goal/observation.hpp"
#include "sweep_detail.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace nav_goal {
namespace {

double coord(const TerrainMap& grid, double index, double origin) {
  const auto cpm = grid.cells_per_meter();
  return origin + (cpm ? index / cpm : index * grid.resolution_m());
}

// Walk the ray from the actual sensor position. At a corner both side
// neighbors are part of the supercover, so there is no diagonal pinhole.
// Leave reading the target itself to the caller, only after testing LOS.
bool visible(const TerrainMap& truth, CellIndex from, CellIndex target,
             double x0, double y0) {
  const auto clear = [&](int i, int j) {
    const auto q = truth.at(i, j);
    return q.status == TerrainStatus::Known && !q.cell.hard_obstacle;
  };
  const int sx = target.i > from.i ? 1 : -1, sy = target.j > from.j ? 1 : -1;
  const double dx = target.i - from.i + .5 - x0, dy = target.j - from.j + .5 - y0;
  auto cur = from;
  while (cur != target) {
    if (!clear(cur.i, cur.j)) return false;
    if (cur.i == target.i) {
      cur.j += sy;
    } else if (cur.j == target.j) {
      cur.i += sx;
    } else {
      const double tx = (cur.i - from.i + (sx > 0) - x0) / dx;
      const double ty = (cur.j - from.j + (sy > 0) - y0) / dy;
      if (std::abs(tx - ty) <= 1e-12) {
        if (!clear(cur.i + sx, cur.j) || !clear(cur.i, cur.j + sy)) return false;
        cur.i += sx;
        cur.j += sy;
      } else if (tx < ty) {
        cur.i += sx;
      } else {
        cur.j += sy;
      }
    }
  }
  return true;
}

}  // namespace

ObservationFrame observe(const TerrainMap& truth, Pose pose, std::uint64_t id,
                         double stamp_s, const SensorConfig& config) {
  CellIndex from;
  if (!std::isfinite(stamp_s) || !std::isfinite(pose.yaw_rad) ||
      !detail::world_to_cell(truth, pose.x_m, pose.y_m, from) ||
      !std::isfinite(config.range_m) || config.range_m <= 0 ||
      !(config.fov_rad > 0 && config.fov_rad <= 2 * kPi))
    throw std::invalid_argument("invalid sensor pose, time or field of view");

  const auto res = truth.resolution_m();
  const double cells = config.range_m / res;
  if (cells > 512) throw std::invalid_argument("sensor range exceeds 512 cells");
  const int radius = static_cast<int>(std::ceil(cells));
  const auto ox = truth.origin_x_m(), oy = truth.origin_y_m();
  const double x0 = std::clamp((pose.x_m - coord(truth, from.i, ox)) / res, 0., 1.);
  const double y0 = std::clamp((pose.y_m - coord(truth, from.j, oy)) / res, 0., 1.);
  // Include exact range and FOV boundaries despite center-coordinate roundoff.
  const double eps = 8 * std::numeric_limits<double>::epsilon() *
                     std::max({std::abs(pose.x_m), std::abs(pose.y_m), config.range_m});
  ObservationFrame frame{id, stamp_s, pose, FrameAxes::World, FrameAxes::World, {}};
  for (int j = from.j - radius; j <= from.j + radius; ++j) {
    for (int i = from.i - radius; i <= from.i + radius; ++i) {
      const double x = coord(truth, i + .5, ox), y = coord(truth, j + .5, oy);
      const auto dx = x - pose.x_m, dy = y - pose.y_m;
      const double range = std::hypot(dx, dy);
      if (range > config.range_m + eps) continue;
      if (range > eps && std::abs(shortest_yaw_delta(pose.yaw_rad, std::atan2(dy, dx))) >
                             config.fov_rad / 2 + eps / range) continue;
      if (!visible(truth, from, {i, j}, x0, y0)) continue;
      auto q = truth.at(i, j);
      if (q.status != TerrainStatus::Known && q.status != TerrainStatus::HardObstacle) continue;
      q.cell.visit = Visit::Scanned;
      frame.samples.push_back({x, y, q});
    }
  }
  return frame;
}

}  // namespace nav_goal
