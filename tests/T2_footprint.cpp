#include "nav_goal/footprint.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace nav_goal;

#define CHECK(expr)                                                                         \
  do {                                                                                      \
    if (!(expr))                                                                            \
      throw std::runtime_error("line " + std::to_string(__LINE__) + ": " #expr);            \
  } while (false)

constexpr double kDeg = 180.0 / kPi;

// Test-only read-only map overlay over a base TerrainMap.
class OverlayMap final : public TerrainMap {
 public:
  explicit OverlayMap(const TerrainMap& base) : base_(base) {}

  double resolution_m() const override { return base_.resolution_m(); }
  double origin_x_m() const override { return base_.origin_x_m(); }
  double origin_y_m() const override { return base_.origin_y_m(); }
  int cells_per_meter() const override { return base_.cells_per_meter(); }

  void set(int i, int j, const TerrainQuery& q) { overrides_[{i, j}] = q; }

  TerrainQuery at(int i, int j) const override {
    const auto it = overrides_.find({i, j});
    if (it != overrides_.end()) return it->second;
    return base_.at(i, j);
  }

 private:
  const TerrainMap& base_;
  std::map<CellIndex, TerrainQuery> overrides_;
};

// Test-only unbounded map supporting negative cell coordinates.
class UniformUnboundedMap final : public TerrainMap {
 public:
  explicit UniformUnboundedMap(double score = 0.9, bool pivot_allowed = true) {
    cell_.status = TerrainStatus::Known;
    cell_.source = TerrainSource::Synthetic;
    cell_.cell.visit = Visit::Scanned;
    cell_.cell.score.fill(score);
    cell_.cell.precision.fill(100.0);
    cell_.pivot_allowed = pivot_allowed;
  }

  double resolution_m() const override { return 0.2; }
  int cells_per_meter() const override { return 5; }
  TerrainQuery at(int, int) const override { return cell_; }

 private:
  TerrainQuery cell_;
};

TerrainQuery make_wall() {
  TerrainQuery q;
  q.status = TerrainStatus::HardObstacle;
  q.source = TerrainSource::Synthetic;
  q.cell.visit = Visit::Scanned;
  q.cell.hard_obstacle = true;
  q.cell.precision.fill(100.0);
  return q;
}

TerrainQuery make_unknown() {
  return TerrainQuery{};
}

TerrainQuery make_known(double score, bool pivot_allowed) {
  TerrainQuery q;
  q.status = TerrainStatus::Known;
  q.source = TerrainSource::Synthetic;
  q.cell.visit = Visit::Scanned;
  q.cell.score.fill(score);
  q.cell.precision.fill(100.0);
  q.pivot_allowed = pivot_allowed;
  return q;
}

void check_sorted_unique(const std::vector<CellIndex>& cells) {
  for (std::size_t k = 1; k < cells.size(); ++k) {
    CHECK(cells[k - 1] < cells[k]);
  }
}

bool contains_cell(const std::vector<CellIndex>& cells, CellIndex target) {
  return std::binary_search(cells.begin(), cells.end(), target);
}

void log_row(const char* case_id, const char* scene, const char* mode, const Vehicle& vehicle,
             const FootprintConfig& cfg, const SweepResult& r) {
  check_sorted_unique(r.affected_cells);
  if (r.has_failure_cell && r.failure != SweepFailure::InvalidInput &&
      r.failure != SweepFailure::SampleLimitExceeded) {
    CHECK(contains_cell(r.affected_cells, r.first_failure_cell));
  }
  std::cout << std::fixed << std::setprecision(4) << case_id << ',' << scene << ',' << mode << ','
            << (vehicle.supports_pivot ? 1 : 0) << ',' << cfg.margin_m << ','
            << cfg.max_corner_step_m << ',' << verdict_name(r.verdict) << ','
            << sweep_failure_name(r.failure) << ',' << r.samples_checked << ','
            << r.affected_cells.size() << ',' << r.swept_distance_m << ','
            << (r.swept_yaw_rad * kDeg) << ',';
  if (r.has_failure_pose) {
    std::cout << r.first_failure_pose.x_m << ',' << r.first_failure_pose.y_m << ','
              << (r.first_failure_pose.yaw_rad * kDeg) << ',';
  } else {
    std::cout << "na,na,na,";
  }
  if (r.has_failure_cell) {
    std::cout << r.first_failure_cell.i << ',' << r.first_failure_cell.j << '\n';
  } else {
    std::cout << "na,na\n";
  }
}

void check_scene_a_pivot_gating() {
  const Scene a(SceneId::A);
  const FootprintConfig cfg;
  Vehicle pivot_car;
  pivot_car.supports_pivot = true;
  Vehicle no_pivot_car;
  no_pivot_car.supports_pivot = false;

  // All 16 adjacent rotations at A center must succeed with pivot enabled and fail when disabled.
  for (std::size_t k = 0; k < kHeadings; ++k) {
    for (std::size_t next : {(k + 1) % kHeadings, (k + kHeadings - 1) % kHeadings}) {
      const auto ok = check_adjacent_rotation(a, pivot_car, 15.1, 15.1, k, next, cfg);
      CHECK(ok.ok() && ok.failure == SweepFailure::None);
      CHECK(ok.samples_checked >= 20 && !ok.affected_cells.empty());
      const double expected_delta = ((k + 1) % kHeadings == next) ? (kPi / 4.0) : (-kPi / 4.0);
      CHECK(std::abs(ok.swept_yaw_rad - expected_delta) < 1e-12);

      const auto blocked = check_adjacent_rotation(a, no_pivot_car, 15.1, 15.1, k, next, cfg);
      CHECK(blocked.verdict == Verdict::Blocked);
      CHECK(blocked.failure == SweepFailure::PivotUnsupported);
      CHECK(blocked.has_failure_pose && !blocked.has_failure_cell);
      CHECK(blocked.samples_checked == 0);
    }
  }

  log_row("A_pivot_enabled_0_to_45", "A", "adjacent_pivot", pivot_car, cfg,
          check_adjacent_rotation(a, pivot_car, 15.1, 15.1, 0, 1, cfg));
  log_row("A_pivot_disabled_0_to_45", "A", "adjacent_pivot", no_pivot_car, cfg,
          check_adjacent_rotation(a, no_pivot_car, 15.1, 15.1, 0, 1, cfg));
  log_row("A_pivot_enabled_0_to_315", "A", "adjacent_pivot", pivot_car, cfg,
          check_adjacent_rotation(a, pivot_car, 15.1, 15.1, 0, 7, cfg));
}

void check_scene_c_corridor_and_bay() {
  const Scene c(SceneId::C);
  const FootprintConfig cfg;
  Vehicle no_pivot_car;
  Vehicle pivot_car;
  pivot_car.supports_pivot = true;

  // Exact cell count check at corridor poses (no spurious cos(pi/2) neighbor leak).
  const auto exact_center = footprint_cells(c, no_pivot_car, {15.0, 18.1, kPi / 2.0}, 0.0);
  check_sorted_unique(exact_center);
  CHECK(exact_center.size() == 66);  // i in [72..77] (6 cols) x j in [85..95] (11 rows)
  for (const auto& cell : exact_center) {
    CHECK(cell.i >= 72 && cell.i <= 77 && cell.j >= 85 && cell.j <= 95);
  }
  const auto exact_149 = footprint_cells(c, no_pivot_car, {14.9, 18.1, kPi / 2.0}, cfg.margin_m);
  CHECK(exact_149.size() == 77);  // i in [71..77] (7 cols) x j in [85..95] (11 rows)

  // Center translation along narrow corridor (northward and reversing south keeping north yaw).
  const auto trans_n = check_translation(c, no_pivot_car, 14.9, 12.1, 14.9, 24.1, kPi / 2.0, cfg);
  CHECK(trans_n.ok() && std::abs(trans_n.swept_distance_m - 12.0) < 1e-12);
  CHECK(trans_n.samples_checked >= 301);
  CHECK(trans_n.swept_distance_m / static_cast<double>(trans_n.samples_checked - 1) <=
        cfg.max_translation_step_m);
  for (const auto& cell : trans_n.affected_cells) {
    CHECK(cell.i >= 71 && cell.i <= 77);
  }
  log_row("C_corridor_translate_N", "C", "translation", no_pivot_car, cfg, trans_n);

  const auto trans_rev = check_translation(c, no_pivot_car, 14.9, 24.1, 14.9, 4.1, kPi / 2.0, cfg);
  CHECK(trans_rev.ok() && std::abs(trans_rev.swept_distance_m - 20.0) < 1e-12);
  log_row("C_corridor_reverse_exit_N", "C", "translation", no_pivot_car, cfg, trans_rev);

  // Sideways pose in narrow corridor hits wall (hard obstacle beats low heading score).
  const auto sideways = check_pose(c, no_pivot_car, {14.9, 18.1, 0.0}, cfg);
  CHECK(sideways.verdict == Verdict::Blocked && sideways.failure == SweepFailure::HardObstacle);
  CHECK(sideways.has_failure_pose && sideways.has_failure_cell);
  CHECK(c.at(sideways.first_failure_cell.i, sideways.first_failure_cell.j).cell.hard_obstacle);
  log_row("C_corridor_pose_sideways_E", "C", "pose", no_pivot_car, cfg, sideways);

  // Yawing in corridor hits wall during intermediate sweep even with pivot-capable chassis.
  const auto yaw_hit = check_adjacent_rotation(c, pivot_car, 14.9, 18.1, 2, 1, cfg);
  CHECK(yaw_hit.verdict == Verdict::Blocked && yaw_hit.failure == SweepFailure::HardObstacle);
  CHECK(yaw_hit.has_failure_pose && yaw_hit.has_failure_cell);
  CHECK(yaw_hit.first_failure_pose.yaw_rad > kPi / 4.0 &&
        yaw_hit.first_failure_pose.yaw_rad < kPi / 2.0);
  CHECK(yaw_hit.first_failure_cell.i == 70);
  log_row("C_corridor_pivot_N_to_NE", "C", "adjacent_pivot", pivot_car, cfg, yaw_hit);

  // Turnaround bay allows full rotation when chassis supports pivot, rejects when disabled.
  const auto bay_ok = check_pivot_delta(c, pivot_car, 14.9, 4.1, kPi / 2.0, kPi, cfg);
  CHECK(bay_ok.ok() && std::abs(bay_ok.swept_yaw_rad - kPi) < 1e-12);
  log_row("C_bay_pivot_180_enabled", "C", "pivot_delta", pivot_car, cfg, bay_ok);

  const auto bay_no = check_pivot_delta(c, no_pivot_car, 14.9, 4.1, kPi / 2.0, kPi, cfg);
  CHECK(bay_no.verdict == Verdict::Blocked && bay_no.failure == SweepFailure::PivotUnsupported);
  log_row("C_bay_pivot_180_disabled", "C", "pivot_delta", no_pivot_car, cfg, bay_no);

  // Multi-segment trajectory: reverse out of C corridor, pivot 180 deg in bay, drive south.
  const std::vector<Pose> escape = {
      {14.9, 24.1, kPi / 2.0},
      {14.9, 6.1, kPi / 2.0},
      {14.9, 6.1, 0.0},
      {14.9, 6.1, 1.5 * kPi},
      {14.9, 4.1, 1.5 * kPi},
  };
  const auto esc_ok = check_trajectory(c, pivot_car, escape, cfg);
  CHECK(esc_ok.ok() && std::abs(esc_ok.swept_distance_m - 20.0) < 1e-12);
  CHECK(std::abs(esc_ok.swept_yaw_rad - (-kPi)) < 1e-12);
  log_row("C_traj_reverse_pivot_drive", "C", "trajectory", pivot_car, cfg, esc_ok);

  const auto esc_no = check_trajectory(c, no_pivot_car, escape, cfg);
  CHECK(esc_no.verdict == Verdict::Blocked && esc_no.failure == SweepFailure::PivotUnsupported);
  CHECK(esc_no.has_failure_pose && std::abs(esc_no.first_failure_pose.y_m - 6.1) < 1e-12);
  log_row("C_traj_pivot_blocked", "C", "trajectory", no_pivot_car, cfg, esc_no);
}

void check_intermediate_corner_graze_counterexamples() {
  const Scene a(SceneId::A);
  const SceneMap base(a);
  Vehicle pivot_car;
  pivot_car.supports_pivot = true;
  Vehicle no_pivot_car;

  // Counterexample 1: Pure adjacent rotation 0 -> 45 deg where endpoints (and even 22.5 deg at
  // zero margin) are collision-free, while the front-right corner protrudes maximally at 30.96 deg
  // into single wall cell (31, 25) = [6.2, 6.4) x [5.0, 5.2).
  OverlayMap rot_map(base);
  rot_map.set(31, 25, make_wall());
  const double cx = 5.04;
  const double cy = 5.10;

  for (double margin : {0.02, 0.0}) {
    FootprintConfig cfg;
    cfg.margin_m = margin;
    CHECK(check_pose(rot_map, pivot_car, {cx, cy, 0.0}, cfg).ok());
    CHECK(check_pose(rot_map, pivot_car, {cx, cy, kPi / 4.0}, cfg).ok());
    if (margin == 0.0) {
      // Even the exact angular midpoint 22.5 deg is collision-free without inflation.
      CHECK(check_pose(rot_map, pivot_car, {cx, cy, kPi / 8.0}, cfg).ok());
    }
    const auto hit = check_adjacent_rotation(rot_map, pivot_car, cx, cy, 0, 1, cfg);
    CHECK(hit.verdict == Verdict::Blocked && hit.failure == SweepFailure::HardObstacle);
    CHECK(hit.has_failure_pose && hit.has_failure_cell);
    CHECK((hit.first_failure_cell == CellIndex{31, 25}));
    CHECK(hit.first_failure_pose.yaw_rad > 0.0 && hit.first_failure_pose.yaw_rad < kPi / 4.0);
    if (margin == 0.02) {
      log_row("CE_rot_0_to_45_corner_graze", "A+wall_31_25", "adjacent_pivot", pivot_car, cfg,
              hit);
      // Same endpoints passed to check_trajectory must also intercept via pivot subdivision.
      const auto traj_hit =
          check_trajectory(rot_map, pivot_car, {{cx, cy, 0.0}, {cx, cy, kPi / 4.0}}, cfg);
      CHECK(traj_hit.verdict == Verdict::Blocked && traj_hit.failure == SweepFailure::HardObstacle);
      CHECK((traj_hit.first_failure_cell == CellIndex{31, 25}));
    } else {
      log_row("CE_rot_0_to_45_zero_margin", "A+wall_31_25", "adjacent_pivot", pivot_car, cfg,
              hit);
    }
  }

  // Counterexample 2: Pure translation where endpoints AND the entire vehicle centerline y=5.1
  // are completely clear, while the vehicle side/corner grazes wall cell (30, 28) = [6.0, 6.2) x
  // [5.6, 5.8).
  OverlayMap trans_map(base);
  trans_map.set(30, 28, make_wall());
  const FootprintConfig cfg;
  CHECK(check_pose(trans_map, no_pivot_car, {4.0, 5.1, 0.0}, cfg).ok());
  CHECK(check_pose(trans_map, no_pivot_car, {8.2, 5.1, 0.0}, cfg).ok());
  const auto thit = check_translation(trans_map, no_pivot_car, 4.0, 5.1, 8.2, 5.1, 0.0, cfg);
  CHECK(thit.verdict == Verdict::Blocked && thit.failure == SweepFailure::HardObstacle);
  CHECK(thit.has_failure_pose && thit.has_failure_cell);
  CHECK((thit.first_failure_cell == CellIndex{30, 28}));
  CHECK(thit.first_failure_pose.x_m > 4.9 && thit.first_failure_pose.x_m < 5.1);
  log_row("CE_trans_corner_graze", "A+wall_30_28", "translation", no_pivot_car, cfg, thit);

  // Also verify with zero margin.
  FootprintConfig zero_cfg;
  zero_cfg.margin_m = 0.0;
  const auto thit0 = check_translation(trans_map, no_pivot_car, 4.0, 5.1, 8.2, 5.1, 0.0, zero_cfg);
  CHECK(thit0.verdict == Verdict::Blocked && thit0.failure == SweepFailure::HardObstacle);
  CHECK((thit0.first_failure_cell == CellIndex{30, 28}));

  // Counterexample 3: Combined translation + rotation trajectory segment where both endpoints and
  // the centerline are clear, and only the intermediate front-left corner clips wall cell
  // (33, 33) = [6.6, 6.8) x [6.6, 6.8). At midpoint t=0.5, pose=(6.0, 5.8, 22.5 deg), front-left
  // corner (+1.0, +0.6) is at (6.694, 6.737) right inside (33, 33).
  OverlayMap curve_map(base);
  curve_map.set(33, 33, make_wall());
  const Pose p0{4.0, 5.1, 0.0};
  const Pose p1{8.0, 6.5, kPi / 4.0};
  CHECK(check_pose(curve_map, no_pivot_car, p0, cfg).ok());
  CHECK(check_pose(curve_map, no_pivot_car, p1, cfg).ok());
  const auto chit = check_trajectory(curve_map, no_pivot_car, {p0, p1}, cfg);
  CHECK(chit.verdict == Verdict::Blocked && chit.failure == SweepFailure::HardObstacle);
  CHECK(chit.has_failure_pose && chit.has_failure_cell);
  CHECK((chit.first_failure_cell == CellIndex{33, 33}));
  CHECK(chit.first_failure_pose.x_m > p0.x_m && chit.first_failure_pose.x_m < p1.x_m);
  CHECK(chit.first_failure_pose.yaw_rad > 0.0 && chit.first_failure_pose.yaw_rad < kPi / 4.0);
  log_row("CE_traj_move_turn_graze", "A+wall_33_33", "trajectory", no_pivot_car, cfg, chit);
}

void check_short_arc_wrap_0_to_315() {
  // Angle delta unit checks across 0/2pi wrap boundary.
  CHECK(std::abs(shortest_yaw_delta(0.0, 7.0 * kPi / 4.0) - (-kPi / 4.0)) < 1e-12);
  CHECK(std::abs(shortest_yaw_delta(7.0 * kPi / 4.0, 0.0) - (kPi / 4.0)) < 1e-12);
  CHECK(std::abs(shortest_yaw_delta(0.0, -kPi / 4.0) - (-kPi / 4.0)) < 1e-12);
  CHECK(std::abs(shortest_yaw_delta(0.0, kPi) - kPi) < 1e-12);
  CHECK(std::abs(shortest_yaw_delta(kPi, 0.0) - kPi) < 1e-12);
  CHECK(std::abs(shortest_yaw_delta(2.0 * kPi, 0.0)) < 1e-12);

  const Scene a(SceneId::A);
  const SceneMap base(a);
  Vehicle pivot_car;
  pivot_car.supports_pivot = true;
  const FootprintConfig cfg;
  const double cx = 5.04;
  const double cy = 5.10;

  // Test 1: Wall on the LONG CCW arc at (25, 31) = [5.0, 5.2) x [6.2, 6.4), plus bins 1..6 set to
  // zero at center cell (25, 25). Short arc 0 -> 315 deg (-45 deg) must SUCCEED, while explicit
  // CounterClockwise (+315 deg) must FAIL on the long-arc wall!
  OverlayMap long_wall_map(base);
  long_wall_map.set(25, 31, make_wall());
  TerrainQuery only_0_and_7 = make_known(0.0, true);
  only_0_and_7.cell.score[0] = 0.90;
  only_0_and_7.cell.score[7] = 0.90;
  long_wall_map.set(25, 25, only_0_and_7);

  const auto short_ok =
      check_pivot(long_wall_map, pivot_car, cx, cy, 0.0, 7.0 * kPi / 4.0,
                  RotationDirection::Shortest, cfg);
  CHECK(short_ok.ok() && std::abs(short_ok.swept_yaw_rad - (-kPi / 4.0)) < 1e-12);
  log_row("Wrap_0_to_315_short_ok", "A+long_wall", "pivot_short", pivot_car, cfg, short_ok);

  const auto adj_ok = check_adjacent_rotation(long_wall_map, pivot_car, cx, cy, 0, 7, cfg);
  CHECK(adj_ok.ok() && std::abs(adj_ok.swept_yaw_rad - (-kPi / 4.0)) < 1e-12);
  const auto rev_adj_ok = check_adjacent_rotation(long_wall_map, pivot_car, cx, cy, 7, 0, cfg);
  CHECK(rev_adj_ok.ok() && std::abs(rev_adj_ok.swept_yaw_rad - (kPi / 4.0)) < 1e-12);

  const auto long_hit =
      check_pivot(long_wall_map, pivot_car, cx, cy, 0.0, 7.0 * kPi / 4.0,
                  RotationDirection::CounterClockwise, cfg);
  CHECK(long_hit.verdict == Verdict::Blocked && long_hit.failure == SweepFailure::HardObstacle);
  CHECK((long_hit.first_failure_cell == CellIndex{25, 31}));
  CHECK(long_hit.first_failure_pose.yaw_rad > 0.0 && long_hit.first_failure_pose.yaw_rad < kPi);
  log_row("Wrap_0_to_315_long_ccw_hit", "A+long_wall", "pivot_ccw", pivot_car, cfg, long_hit);

  // Test 2: Wall on the SHORT arc midpoint at (31, 25) = [6.2, 6.4) x [5.0, 5.2). Both 0 deg and
  // 315 deg are collision-free; only the intermediate short-arc angle (~329 deg) hits (31, 25).
  OverlayMap short_wall_map(base);
  short_wall_map.set(31, 25, make_wall());
  CHECK(check_pose(short_wall_map, pivot_car, {cx, cy, 0.0}, cfg).ok());
  CHECK(check_pose(short_wall_map, pivot_car, {cx, cy, 7.0 * kPi / 4.0}, cfg).ok());

  const auto short_hit = check_adjacent_rotation(short_wall_map, pivot_car, cx, cy, 0, 7, cfg);
  CHECK(short_hit.verdict == Verdict::Blocked && short_hit.failure == SweepFailure::HardObstacle);
  CHECK((short_hit.first_failure_cell == CellIndex{31, 25}));
  CHECK(short_hit.first_failure_pose.yaw_rad > 7.0 * kPi / 4.0 &&
        short_hit.first_failure_pose.yaw_rad < 2.0 * kPi);
  log_row("Wrap_0_to_315_short_graze", "A+wall_31_25", "adjacent_pivot", pivot_car, cfg,
          short_hit);

  const auto reverse_short_hit =
      check_adjacent_rotation(short_wall_map, pivot_car, cx, cy, 7, 0, cfg);
  CHECK(reverse_short_hit.verdict == Verdict::Blocked &&
        reverse_short_hit.failure == SweepFailure::HardObstacle);
  CHECK((reverse_short_hit.first_failure_cell == CellIndex{31, 25}));
  CHECK(reverse_short_hit.first_failure_pose.yaw_rad > 7.0 * kPi / 4.0 &&
        reverse_short_hit.first_failure_pose.yaw_rad < 2.0 * kPi);

  // Trajectory crossing 0 -> 315 deg in-place also takes the short arc and checks intermediates.
  const auto traj_short_ok =
      check_trajectory(long_wall_map, pivot_car, {{cx, cy, 0.0}, {cx, cy, 7.0 * kPi / 4.0}}, cfg);
  CHECK(traj_short_ok.ok() && std::abs(traj_short_ok.swept_yaw_rad - (-kPi / 4.0)) < 1e-12);
  const auto traj_short_hit =
      check_trajectory(short_wall_map, pivot_car, {{cx, cy, 0.0}, {cx, cy, 7.0 * kPi / 4.0}}, cfg);
  CHECK(traj_short_hit.verdict == Verdict::Blocked &&
        traj_short_hit.failure == SweepFailure::HardObstacle);
  CHECK((traj_short_hit.first_failure_cell == CellIndex{31, 25}));
}

void check_diagnostics_and_thresholds() {
  const Scene a(SceneId::A);
  const Scene b(SceneId::B);
  const Scene p(SceneId::Probes);
  const SceneMap base_a(a);
  Vehicle car;
  Vehicle pivot_car;
  pivot_car.supports_pivot = true;
  const FootprintConfig cfg;

  // 1. OutOfBounds on Scene A (both partial footprint exit and extreme finite coordinate).
  const auto oob = check_pose(a, car, {0.5, 15.1, 0.0}, cfg);
  CHECK(oob.verdict == Verdict::Blocked && oob.failure == SweepFailure::OutOfBounds);
  CHECK(oob.has_failure_pose && oob.has_failure_cell && oob.first_failure_cell.i < 0);
  log_row("Diag_out_of_bounds_west", "A", "pose", car, cfg, oob);

  const auto oob_huge = check_pose(a, car, {std::numeric_limits<double>::max(), 15.1, 0.0}, cfg);
  CHECK(oob_huge.verdict == Verdict::Blocked && oob_huge.failure == SweepFailure::OutOfBounds);
  CHECK(oob_huge.has_failure_pose && !oob_huge.has_failure_cell);

  // 2. UnknownTerrain: corner sweeps into a single unknown cell while center is Known grass.
  OverlayMap unk_map(base_a);
  unk_map.set(80, 78, make_unknown());  // [16.0, 16.2) x [15.6, 15.8), corner of (15.1, 15.1, 0)
  const auto unk_pose = check_pose(unk_map, car, {15.1, 15.1, 0.0}, cfg);
  CHECK(unk_pose.verdict == Verdict::Unknown && unk_pose.failure == SweepFailure::UnknownTerrain);
  CHECK(unk_pose.has_failure_cell && (unk_pose.first_failure_cell == CellIndex{80, 78}));
  log_row("Diag_unknown_corner", "A+unk_80_78", "pose", car, cfg, unk_pose);

  // 3. HardObstacle takes priority over UnknownTerrain regardless of scan order.
  // Place unknown at (70, 75) (scanned early) and wall at (80, 78) (scanned late), plus reverse.
  OverlayMap prio_map(base_a);
  prio_map.set(70, 75, make_unknown());  // scanned before (80, 78)
  prio_map.set(80, 78, make_wall());
  const auto prio = check_pose(prio_map, car, {15.1, 15.1, 0.0}, cfg);
  CHECK(prio.verdict == Verdict::Blocked && prio.failure == SweepFailure::HardObstacle);
  CHECK(prio.has_failure_cell && (prio.first_failure_cell == CellIndex{80, 78}));
  log_row("Diag_hard_beats_unknown", "A+unk+wall", "pose", car, cfg, prio);

  unk_map.set(70, 75, make_wall());
  const auto prio_rev = check_pose(unk_map, car, {15.1, 15.1, 0.0}, cfg);
  CHECK(prio_rev.verdict == Verdict::Blocked && prio_rev.failure == SweepFailure::HardObstacle);
  CHECK(prio_rev.has_failure_cell && (prio_rev.first_failure_cell == CellIndex{70, 75}));

  // 4. Chronological first failure along translation: unknown hit before downstream wall.
  OverlayMap seq_map(base_a);
  seq_map.set(30, 75, make_unknown());  // x in [6.0, 6.2)
  seq_map.set(45, 75, make_wall());     // x in [9.0, 9.2)
  const auto seq = check_translation(seq_map, car, 4.0, 15.1, 10.0, 15.1, 0.0, cfg);
  CHECK(seq.verdict == Verdict::Unknown && seq.failure == SweepFailure::UnknownTerrain);
  CHECK((seq.first_failure_cell == CellIndex{30, 75}));
  log_row("Diag_seq_unknown_first", "A+unk+wall", "translation", car, cfg, seq);

  // 5. TraversabilityTooLow vs threshold equality (0.35 passes, 0.10 fails).
  const auto b_west = check_pose(b, car, {15.1, 15.1, kPi}, cfg);
  CHECK(b_west.verdict == Verdict::Blocked && b_west.failure == SweepFailure::TraversabilityTooLow);
  log_row("Diag_B_west_low_score", "B", "pose", car, cfg, b_west);

  const auto b_east = check_pose(b, car, {15.1, 15.1, 0.0}, cfg);
  CHECK(b_east.ok());
  log_row("Diag_B_east_ok", "B", "pose", car, cfg, b_east);

  // 6. Scene B slope forbids terrain pivot even when chassis supports pivot and no walls exist.
  const auto b_pivot = check_adjacent_rotation(b, pivot_car, 15.1, 15.1, 0, 1, cfg);
  CHECK(b_pivot.verdict == Verdict::Blocked &&
        b_pivot.failure == SweepFailure::PivotDisallowedByTerrain);
  log_row("Diag_B_pivot_disallowed", "B", "adjacent_pivot", pivot_car, cfg, b_pivot);

  // 7. Standable (>=0.35) but below pivot threshold (<0.65), and exact 0.65 passes.
  OverlayMap pscore_map(base_a);
  pscore_map.set(75, 75, make_known(0.50, true));
  CHECK(check_pose(pscore_map, pivot_car, {15.1, 15.1, 0.0}, cfg).ok());
  CHECK(check_pose(pscore_map, pivot_car, {15.1, 15.1, kPi / 4.0}, cfg).ok());
  const auto plow = check_adjacent_rotation(pscore_map, pivot_car, 15.1, 15.1, 0, 1, cfg);
  CHECK(plow.verdict == Verdict::Blocked && plow.failure == SweepFailure::PivotScoreTooLow);
  log_row("Diag_pivot_score_050", "A+score(0.50)", "adjacent_pivot", pivot_car, cfg, plow);

  pscore_map.set(75, 75, make_known(0.65, true));
  const auto peq = check_adjacent_rotation(pscore_map, pivot_car, 15.1, 15.1, 0, 1, cfg);
  CHECK(peq.ok());

  // Start heading meets pivot threshold (0.90) while target heading is only standable (0.50).
  TerrainQuery asym_pivot = make_known(0.90, true);
  asym_pivot.cell.score[1] = 0.50;
  pscore_map.set(75, 75, asym_pivot);
  CHECK(check_pose(pscore_map, pivot_car, {15.1, 15.1, 0.0}, cfg).ok());
  CHECK(check_pose(pscore_map, pivot_car, {15.1, 15.1, kPi / 4.0}, cfg).ok());
  const auto pasym = check_adjacent_rotation(pscore_map, pivot_car, 15.1, 15.1, 0, 1, cfg);
  CHECK(pasym.verdict == Verdict::Blocked && pasym.failure == SweepFailure::PivotScoreTooLow);
  CHECK(pasym.has_failure_pose && pasym.first_failure_pose.yaw_rad >= kPi / 8.0);

  // Unknown single heading precision on a Known cell -> UnknownTerrain.
  TerrainQuery missing_h1 = make_known(0.90, true);
  missing_h1.cell.precision[1] = 0.0;
  pscore_map.set(75, 75, missing_h1);
  CHECK(check_pose(pscore_map, pivot_car, {15.1, 15.1, 0.0}, cfg).ok());
  const auto unk_h1 = check_pose(pscore_map, pivot_car, {15.1, 15.1, kPi / 4.0}, cfg);
  CHECK(unk_h1.verdict == Verdict::Unknown && unk_h1.failure == SweepFailure::UnknownTerrain);
  const auto unk_piv = check_adjacent_rotation(pscore_map, pivot_car, 15.1, 15.1, 0, 1, cfg);
  CHECK(unk_piv.verdict == Verdict::Unknown && unk_piv.failure == SweepFailure::UnknownTerrain);

  // Risk-adjusted score with kappa > 0: 0.50 - 2.0 / sqrt(100) = 0.30 < 0.35; kappa=1.5 -> 0.35.
  pscore_map.set(75, 75, make_known(0.50, true));
  FootprintConfig risk_cfg;
  risk_cfg.risk_kappa = 2.0;
  CHECK(check_pose(pscore_map, car, {15.1, 15.1, 0.0}, risk_cfg).failure ==
        SweepFailure::TraversabilityTooLow);
  risk_cfg.risk_kappa = 1.5;
  CHECK(check_pose(pscore_map, car, {15.1, 15.1, 0.0}, risk_cfg).ok());

  // 8. Probes fixture with a miniature 0.1 x 0.1 m vehicle verifying all 5 query statuses.
  Vehicle mini{0.1, 0.1, 0.5, false};
  FootprintConfig zero_cfg;
  zero_cfg.margin_m = 0.0;
  CHECK(check_pose(p, mini, {0.1, 0.1, 0.0}, zero_cfg).failure ==
        SweepFailure::TraversabilityTooLow);
  CHECK(check_pose(p, mini, {0.3, 0.1, 0.0}, zero_cfg).failure == SweepFailure::UnknownTerrain);
  CHECK(check_pose(p, mini, {0.1, 0.3, 0.0}, zero_cfg).ok());
  CHECK(check_pose(p, mini, {0.3, 0.3, 0.0}, zero_cfg).failure == SweepFailure::HardObstacle);
  CHECK(check_pose(p, mini, {-0.1, 0.1, 0.0}, zero_cfg).failure == SweepFailure::OutOfBounds);

  // 9. Sample limit exceeded and invalid inputs.
  FootprintConfig tight_budget;
  tight_budget.max_samples = 5;
  const auto limit_hit = check_translation(a, car, 5.0, 15.1, 15.0, 15.1, 0.0, tight_budget);
  CHECK(limit_hit.verdict == Verdict::Timeout &&
        limit_hit.failure == SweepFailure::SampleLimitExceeded);
  log_row("Diag_sample_limit_hit", "A", "translation", car, tight_budget, limit_hit);

  const auto inv_nan =
      check_pose(a, car, {std::numeric_limits<double>::quiet_NaN(), 15.1, 0.0}, cfg);
  CHECK(inv_nan.verdict == Verdict::Invalid && inv_nan.failure == SweepFailure::InvalidInput);
  log_row("Diag_invalid_nan_pose", "A", "pose", car, cfg, inv_nan);

  CHECK(check_adjacent_rotation(a, pivot_car, 15.1, 15.1, 0, 2, cfg).failure ==
        SweepFailure::InvalidInput);
  CHECK(check_adjacent_rotation(a, pivot_car, 15.1, 15.1, 8, 0, cfg).failure ==
        SweepFailure::InvalidInput);
  CHECK(check_trajectory(a, car, {}, cfg).failure == SweepFailure::InvalidInput);
  Vehicle bad_car{0.0, 1.2, 2.5, false};
  CHECK(check_pose(a, bad_car, {15.1, 15.1, 0.0}, cfg).failure == SweepFailure::InvalidInput);
  FootprintConfig bad_cfg;
  bad_cfg.margin_m = -0.01;
  CHECK(check_pose(a, car, {15.1, 15.1, 0.0}, bad_cfg).failure == SweepFailure::InvalidInput);
}

void check_margin_bounds_and_negative_coords() {
  const Scene a(SceneId::A);
  const SceneMap base_a(a);
  Vehicle car;

  // Conservative margin demonstration: wall cell (30, 25) = [6.0, 6.2) x [5.0, 5.2).
  // Vehicle at (4.99, 5.10, 0): uninflated front bumper at 5.99 m (0.01 m clear of wall);
  // inflated front bumper with margin_m=0.02 at 6.01 m (intercepted by conservative margin).
  OverlayMap margin_map(base_a);
  margin_map.set(30, 25, make_wall());
  FootprintConfig default_cfg;
  FootprintConfig zero_cfg;
  zero_cfg.margin_m = 0.0;

  const auto with_margin = check_pose(margin_map, car, {4.99, 5.10, 0.0}, default_cfg);
  CHECK(with_margin.verdict == Verdict::Blocked &&
        with_margin.failure == SweepFailure::HardObstacle);
  log_row("Bound_margin_002_blocks", "A+wall_30_25", "pose", car, default_cfg, with_margin);

  const auto no_margin = check_pose(margin_map, car, {4.99, 5.10, 0.0}, zero_cfg);
  CHECK(no_margin.ok());
  log_row("Bound_margin_000_passes", "A+wall_30_25", "pose", car, zero_cfg, no_margin);

  // Explicit demonstration of why discrete sampling is NOT unconditionally continuous-complete:
  // with zero margin and an oversized 4.0 m step, a 0.2 m wall midway between x=4.0 and x=8.0
  // is missed, whereas default step bounds intercept it.
  FootprintConfig coarse_cfg;
  coarse_cfg.margin_m = 0.0;
  coarse_cfg.max_translation_step_m = 4.0;
  coarse_cfg.max_corner_step_m = 4.0;
  const auto coarse_miss =
      check_translation(margin_map, car, 3.8, 5.10, 7.8, 5.10, 0.0, coarse_cfg);
  CHECK(coarse_miss.ok() && coarse_miss.samples_checked == 2);
  log_row("Bound_coarse_4m_misses", "A+wall_30_25", "translation", car, coarse_cfg, coarse_miss);

  const auto fine_catch =
      check_translation(margin_map, car, 3.8, 5.10, 7.8, 5.10, 0.0, default_cfg);
  CHECK(fine_catch.verdict == Verdict::Blocked &&
        fine_catch.failure == SweepFailure::HardObstacle);
  CHECK((fine_catch.first_failure_cell == CellIndex{30, 25}));
  log_row("Bound_default_004m_catches", "A+wall_30_25", "translation", car, default_cfg,
          fine_catch);

  // Negative coordinate map support (ready for T10 chunked maps).
  UniformUnboundedMap neg_map(0.90, true);
  const auto neg_ok = check_pose(neg_map, car, {-1.1, -0.7, 0.0}, default_cfg);
  CHECK(neg_ok.ok() && !neg_ok.affected_cells.empty());
  CHECK(neg_ok.affected_cells.front().i < 0 && neg_ok.affected_cells.front().j < 0);
  log_row("Bound_negative_coords_ok", "unbounded", "pose", car, default_cfg, neg_ok);
}

}  // namespace

int main() {
  try {
    std::cout << "case_id,scene,mode,supports_pivot,margin_m,max_step_m,verdict,failure,"
                 "samples_checked,affected_cells,swept_dist_m,swept_yaw_deg,"
                 "fail_x_m,fail_y_m,fail_yaw_deg,fail_i,fail_j\n";
    check_scene_a_pivot_gating();
    check_scene_c_corridor_and_bay();
    check_intermediate_corner_graze_counterexamples();
    check_short_arc_wrap_0_to_315();
    check_diagnostics_and_thresholds();
    check_margin_bounds_and_negative_coords();
    return std::cout ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
