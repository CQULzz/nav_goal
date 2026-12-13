#include "nav_goal/motion.hpp"

#include <cmath>
#include <stdexcept>

namespace {
using namespace nav_goal;

class Uniform final : public TerrainMap {
 public:
  Uniform() {
    q.status = TerrainStatus::Known;
    q.cell.score.fill(.9);
    q.cell.precision.fill(1);
    q.pivot_allowed = true;
  }
  double resolution_m() const override { return .2; }
  TerrainQuery at(int, int) const override { return q; }
  TerrainQuery q;
};

void require(bool ok) {
  if (!ok) throw std::runtime_error("half-bin scoring, missing data or independent replay failed");
}
}  // namespace

int main() {
  const Vehicle car{2, 1.2, 2.5, true};
  Uniform map;
  MotionConfig cfg;
  auto& fp = cfg.footprint;
  fp.interpolate_half_bins = true;
  // At 337.5 degrees, the nearest eight-bin score is east. The 16-bin
  // interpolant reads both SE and E, giving (.9 + .1) / 2 = .5.
  map.q.cell.score[0] = .1;
  const Pose start{10, 10, -kPi / 8};
  const std::vector<MotionPrimitive> commands{{Action::Forward, 1, 0}};
  const auto planned = evaluate_motion(map, car, start, commands, Gear::None, cfg);
  require(planned.ok() && std::abs(planned.cost.total() - 2) < 1e-9);
  const auto reference = evaluate_motion(map, car, start, commands, Gear::None, {}, planned.end);
  require(!reference.ok() && reference.sweep_failure == SweepFailure::TraversabilityTooLow);
  // No interpolation through either missing source. Exact bins must not
  // require their neighbor and pivot intervals must apply the same policy.
  map.q.cell.score[0] = .9;
  for (int absent : {0, 7}) {
    map.q.cell.precision[absent] = 0;
    require(check_pose(map, car, start, fp).verdict == Verdict::Unknown);
    require(check_pivot_delta(map, car, 10, 10, 0, -kPi / 8, fp).verdict == Verdict::Unknown);
    require(check_pose(map, car, {10, 10, absent ? 0. : -kPi / 4}, fp).ok());
    map.q.cell.precision[absent] = 1;
  }
  map.q.cell.score[1] = .1;
  require(check_pose(map, car, {10, 10, kPi / 8}, fp).ok());
  require(check_pivot_delta(map, car, 10, 10, 0, kPi / 8, fp).failure ==
          SweepFailure::PivotScoreTooLow);
}
