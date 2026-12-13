#include "nav_goal/motion.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;
constexpr Action F = Action::Forward, R = Action::Reverse, P = Action::Pivot;
constexpr Pose east{15.1, 15.1, 0};
constexpr double quarter = kPi / 2;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

bool same_pose(const Pose& a, const Pose& b) {
  return near(a.x_m, b.x_m) && near(a.y_m, b.y_m) &&
         near(shortest_yaw_delta(a.yaw_rad, b.yaw_rad), 0);
}

const char* gear_name(Gear gear) {
  switch (gear) {
    case Gear::Forward: return "forward";
    case Gear::Reverse: return "reverse";
    case Gear::None: return "none";
  }
  throw std::runtime_error("invalid gear");
}

void record(const char* id, const MotionResult& r) {
  CHECK(std::is_sorted(r.affected_cells.begin(), r.affected_cells.end()));
  CHECK(std::adjacent_find(r.affected_cells.begin(), r.affected_cells.end()) ==
        r.affected_cells.end());
  if (r.failure_cell)
    CHECK(std::binary_search(r.affected_cells.begin(), r.affected_cells.end(), *r.failure_cell));
  if (!r.ok()) {
    CHECK(r.segments.empty() && r.cost.total() == 0 && r.cost.switches == 0);
    CHECK(r.gear_in == r.gear_out && r.failure != MotionFailure::None);
  }
  std::cout << id << ',' << verdict_name(r.verdict) << ',' << r.reason() << ','
            << gear_name(r.gear_in) << ',' << gear_name(r.gear_out) << ',';
  double length = 0, min_radius = std::numeric_limits<double>::infinity();
  for (const auto& seg : r.segments) {
    const auto& p = seg.primitive;
    length += p.length_m;
    if (p.action != P && p.delta_yaw_rad != 0)
      min_radius = std::min(min_radius, p.length_m / std::abs(p.delta_yaw_rad));
    std::cout << (p.action == F ? "F" : p.action == R ? "R" : "P");
  }
  std::cout << ',' << length << ',';
  if (std::isfinite(min_radius)) std::cout << min_radius;
  else std::cout << "na";
  std::cout << ',' << r.end.x_m << ',' << r.end.y_m << ',' << r.end.yaw_rad << ','
            << r.samples_checked << ',' << r.affected_cells.size() << ',';
  if (r.failure_cell) std::cout << r.failure_cell->i << ',' << r.failure_cell->j;
  else std::cout << "na,na";
  std::cout << ',' << r.cost.travel << ',' << r.cost.terrain << ',' << r.cost.switches
            << ',' << r.cost.gear_change << ',' << r.cost.pivot << ',' << r.cost.total() << '\n';
}

// Independently replay each returned sample list through T2 and rebuild the dependency union.
void replay(const Scene& scene, const Vehicle& vehicle, Pose start, const MotionResult& r,
            const MotionConfig& cfg = {}) {
  CHECK(r.ok() && r.failure == MotionFailure::None && !r.failure_cell);
  std::set<CellIndex> touched;
  double total = 0;
  std::size_t count = 0;
  for (const auto& seg : r.segments) {
    CHECK(seg.samples.size() >= 2 && same_pose(start, seg.samples.front()));
    CHECK(check_trajectory(scene, vehicle, seg.samples, cfg.footprint).ok());
    for (const Pose& p : seg.samples) {
      const auto cells = footprint_cells(scene, vehicle, p, cfg.footprint.margin_m);
      touched.insert(cells.begin(), cells.end());
    }
    start = seg.samples.back();
    count += seg.samples.size();
    total += seg.cost.total();
  }
  CHECK(same_pose(start, r.end) && near(total, r.cost.total()) && count == r.samples_checked);
  CHECK(std::equal(touched.begin(), touched.end(), r.affected_cells.begin(), r.affected_cells.end()));
}

void check_gears(const Scene& a) {
  Vehicle v;
  v.supports_pivot = true;
  MotionConfig cfg;
  cfg.reverse_factor = 2.75;
  cfg.terrain_weight = 1.8;
  cfg.switch_cost = 3.5;
  cfg.pivot_cost_per_rad = .75;
  for (const auto& c : {MotionConfig{}, cfg}) {
    const auto f = evaluate_motion(a, v, east, {{F, 2, 0}}, Gear::None, c);
    const auto b = evaluate_motion(a, v, east, {{R, 2, 0}}, Gear::None, c);
    replay(a, v, east, f, c);
    replay(a, v, east, b, c);
    CHECK(same_pose(f.end, {17.1, 15.1, 0}) && same_pose(b.end, {13.1, 15.1, 0}));
    CHECK(f.gear_out == Gear::Forward && b.gear_out == Gear::Reverse);
    CHECK(near(f.cost.travel, 2) && near(f.cost.terrain, 2 * c.terrain_weight / 9));
    CHECK(near(b.cost.total() / f.cost.total(), c.reverse_factor));
    CHECK(f.cost.switches == 0 && b.cost.switches == 0);
    record(c.reverse_factor == 2 ? "A_forward_2m" : "A_config_forward_2m", f);
    record(c.reverse_factor == 2 ? "A_reverse_2m" : "A_config_reverse_2m", b);
  }

  const auto first = evaluate_motion(a, v, east, {{F, 2, 0}}, Gear::None, cfg);
  const auto back = evaluate_motion(a, v, first.end, {{R, 1, 0}, {R, 1, 0}}, first.gear_out, cfg);
  CHECK(back.ok() && back.gear_in == Gear::Forward && back.gear_out == Gear::Reverse);
  CHECK(back.cost.switches == 1 && near(back.cost.gear_change, 3.5));
  CHECK(back.segments.size() == 2);
  CHECK(back.segments[0].cost.switches == 1 && back.segments[1].cost.switches == 0);
  CHECK(near(first.cost.total() + back.cost.total(), 2.4 + 6.6 + 3.5));
  record("A_cross_edge_reverse_twice", back);
  const auto switchback = evaluate_motion(a, v, east, {{F, 1, 0}, {R, 1, 0}}, Gear::Reverse, cfg);
  CHECK(switchback.ok() && switchback.gear_out == Gear::Reverse);
  CHECK(switchback.cost.switches == 2 && near(switchback.cost.gear_change, 7));
  record("A_R_to_F_to_R", switchback);

  const auto pivot = evaluate_motion(a, v, first.end, {{P, 0, -quarter}}, first.gear_out, cfg);
  CHECK(pivot.ok() && pivot.gear_out == Gear::Forward && pivot.cost.switches == 0);
  CHECK(near(pivot.cost.total(), quarter * .75) && near(pivot.end.yaw_rad, 3 * quarter));
  const auto after = evaluate_motion(a, v, pivot.end, {{R, 1, 0}}, pivot.gear_out, cfg);
  const auto joined = evaluate_motion(a, v, east, {{F, 2, 0}, {P, 0, -quarter}, {R, 1, 0}},
                                      Gear::None, cfg);
  replay(a, v, east, joined, cfg);
  CHECK(after.ok() && after.cost.switches == 1 && joined.cost.switches == 1);
  CHECK(near(first.cost.total() + pivot.cost.total() + after.cost.total(), joined.cost.total()));
  CHECK(same_pose(joined.end, after.end) && same_pose(joined.end, {17.1, 16.1, 3 * quarter}));
  record("A_keep_gear_during_pivot", pivot);
  record("A_forward_pivot_reverse", joined);

  const auto long_pivot = evaluate_motion(a, v, east, {{P, 0, 3 * quarter}}, Gear::Reverse);
  replay(a, v, east, long_pivot);
  CHECK(near(long_pivot.cost.pivot, 3 * quarter) && long_pivot.gear_out == Gear::Reverse);
  record("A_explicit_long_pivot", long_pivot);
  const auto denied = evaluate_motion(a, Vehicle{}, east, {{P, 0, quarter}});
  CHECK(!denied.ok() && denied.sweep_failure == SweepFailure::PivotUnsupported);
  record("A_pivot_disabled", denied);
}

void check_curves(const Scene& a) {
  const Vehicle v;
  const double radius = v.min_turn_radius_m;
  for (auto action : {F, R}) {
    for (int turn : {-1, 1}) {
      const int sign = action == F ? 1 : -1;
      const auto arc = evaluate_motion(a, v, east, {{action, radius * quarter, turn * quarter}});
      replay(a, v, east, arc);
      CHECK(near(arc.cost.travel, radius * quarter * (action == F ? 1 : 2)));
      CHECK(near(arc.cost.total(), arc.cost.travel / .90));
      CHECK(same_pose(arc.end, {east.x_m + sign * radius, east.y_m + sign * turn * radius,
                                turn * quarter}));
      const auto& poses = arc.segments.front().samples;
      CHECK(poses.size() > 100);
      const double corner_radius = .5 * std::hypot(v.length_m, v.width_m);
      CHECK((radius + corner_radius) * quarter / (poses.size() - 1) <= .04);
      for (std::size_t i = 0; i < poses.size(); ++i) {
        const Pose& p = poses[i];
        CHECK(near(std::hypot(p.x_m - east.x_m, p.y_m - east.y_m - sign * turn * radius), radius));
        CHECK(near(shortest_yaw_delta(0, p.yaw_rad), turn * quarter * i / (poses.size() - 1)));
      }
      record(action == F ? (turn > 0 ? "A_F_CCW" : "A_F_CW")
                         : (turn > 0 ? "A_R_CCW" : "A_R_CW"), arc);
    }
  }
  const auto tight = evaluate_motion(a, v, east, {{R, 2.49 * quarter, -quarter}});
  CHECK(tight.verdict == Verdict::Blocked && tight.failure == MotionFailure::RadiusTooSmall);
  record("A_radius_2.49", tight);
  Vehicle larger = v;
  larger.min_turn_radius_m = 3;
  CHECK(evaluate_motion(a, larger, east, {{F, 2.8, 1}}).failure == MotionFailure::RadiusTooSmall);
}

// Generate targets from the circle center, independently of the chord formula.
// A half circle has two realizations. With no incoming gear, forward costs less.
void check_arc_connections(const Scene& a) {
  const Vehicle car;
  for (double radius : {2.5, 3.5}) {
    for (int k = 0; k < 8; ++k) {
      const Pose start{15.1, 15.1, k * kPi / 4};
      for (double turn : {kPi / 4, -kPi / 4, quarter, -quarter, kPi, -kPi}) {
        for (auto action : {F, R}) {
          const double r = std::copysign(radius, turn) * (action == F ? 1 : -1);
          const double yaw = start.yaw_rad + turn;
          const Pose goal{start.x_m + r * (std::sin(yaw) - std::sin(start.yaw_rad)),
                          start.y_m + r * (std::cos(start.yaw_rad) - std::cos(yaw)), yaw};
          const auto edge = connect_local(a, car, start, goal);
          CHECK(edge.ok() && same_pose(edge.end, goal) && edge.segments.size() == 1);
          const auto& cmd = edge.segments.front().primitive;
          CHECK(cmd.action == (std::abs(turn) == kPi ? F : action));
          CHECK(cmd.length_m >= car.min_turn_radius_m * std::abs(cmd.delta_yaw_rad));
          CHECK(near(cmd.length_m, radius * std::abs(turn)));
          if (radius == 2.5 && k == 0 && action == F && turn == kPi / 4)
            record("A_connect_min_radius_45", edge);
          if (radius == 2.5 && k == 0 && action == F && turn == -kPi)
            record("A_connect_half_circle", edge);
        }
      }
    }
  }
  MotionConfig high_shift;
  high_shift.switch_cost = 20;
  const auto keep = connect_local(a, car, east, {15.1, 10.1, kPi}, Gear::Reverse, high_shift);
  CHECK(keep.ok() && keep.gear_out == Gear::Reverse && keep.cost.switches == 0);
  CHECK(near(keep.cost.total(), 5 * kPi / .9));
  record("A_connect_half_circle_keep_reverse", keep);
}

void check_connections(const Scene& a) {
  Vehicle car;
  const auto short_edge = evaluate_motion(a, car, east, {{F, 1.99, 0}}, Gear::None, {},
                                           Pose{17.1, 15.1, 0});
  CHECK(short_edge.verdict == Verdict::Blocked && near(short_edge.end.x_m, 17.09));
  CHECK(short_edge.failure == MotionFailure::EndpointMismatch);
  record("A_short_of_goal_1cm", short_edge);
  const auto yaw_error = evaluate_motion(a, car, east, {{F, 2, 0}}, Gear::None, {},
                                         Pose{17.1, 15.1, .001});
  CHECK(yaw_error.failure == MotionFailure::EndpointMismatch && near(yaw_error.end.yaw_rad, 0));
  record("A_wrong_goal_yaw", yaw_error);
  const auto almost = evaluate_motion(a, car, east, {{F, 2, 0}}, Gear::None, {},
                                      Pose{17.1 + 5e-9, 15.1, 2 * kPi});
  CHECK(almost.ok() && near(almost.end.x_m, 17.1));
  const auto stay = connect_local(a, car, east, east, Gear::Reverse);
  CHECK(stay.ok() && stay.segments.empty() && !stay.affected_cells.empty());
  CHECK(stay.gear_out == Gear::Reverse && stay.cost.total() == 0);
  record("A_identity", stay);

  const Pose start{10, 10, 0};
  const auto arc = connect_local(a, car, start, {14, 14, quarter});
  replay(a, car, start, arc);
  CHECK(arc.segments.size() == 1 && near(arc.cost.travel, 4 * quarter));
  CHECK(same_pose(arc.end, {14, 14, quarter}));
  record("A_connect_radius_4", arc);
  const auto tangent = connect_local(a, car, start, {14.5, 15.5, quarter});
  replay(a, car, start, tangent);
  CHECK(tangent.segments.size() == 3 && same_pose(tangent.end, {14.5, 15.5, quarter}));
  CHECK(near(tangent.segments[0].primitive.length_m, 2));
  CHECK(near(tangent.segments[1].primitive.length_m, 2.5 * quarter));
  CHECK(near(tangent.segments[2].primitive.length_m, 3));
  record("A_connect_tangents", tangent);

  const Pose offset{11, 11, 0};
  const auto lateral = connect_local(a, car, start, offset);
  CHECK(lateral.failure == MotionFailure::NoLocalConnection && same_pose(lateral.end, start));
  record("A_no_side_jump", lateral);
  car.supports_pivot = true;
  const auto assisted = connect_local(a, car, start, offset);
  replay(a, car, start, assisted);
  CHECK(assisted.segments.size() == 3 && assisted.gear_out == Gear::Forward);
  CHECK(near(assisted.cost.travel, std::sqrt(2.)) && near(assisted.cost.pivot, quarter));
  CHECK(same_pose(assisted.end, offset));
  record("A_connect_pivot_assisted", assisted);
  const auto wrap = connect_local(a, car, start, {10, 10, 7 * kPi / 4}, Gear::Reverse);
  CHECK(wrap.ok() && near(wrap.cost.pivot, kPi / 4) && wrap.gear_out == Gear::Reverse);
  record("A_connect_0_to_315", wrap);
}

void check_directed_terrain() {
  const Scene b(SceneId::B), free_b(SceneId::BNoWestLimit), c(SceneId::C);
  Vehicle car;
  const auto down = evaluate_motion(b, car, east, {{F, 2, 0}});
  replay(b, car, east, down);
  CHECK(near(down.cost.total(), 2 / .75));
  record("B_downhill_F", down);
  const auto up = evaluate_motion(b, car, {15.1, 15.1, kPi}, {{F, 2, 0}});
  CHECK(up.verdict == Verdict::Blocked && up.sweep_failure == SweepFailure::TraversabilityTooLow);
  record("B_uphill_F", up);
  const auto ban = evaluate_motion(b, car, east, {{R, 2, 0}});
  CHECK(ban.verdict == Verdict::Blocked && ban.failure == MotionFailure::WestwardForbidden);
  CHECK(ban.failure_cell && (*ban.failure_cell == CellIndex{75, 75}));
  record("B_east_body_reverse_ban", ban);
  const auto control = evaluate_motion(free_b, car, east, {{R, 2, 0}});
  replay(free_b, car, east, control);
  CHECK(same_pose(control.end, {13.1, 15.1, 0}) && near(control.cost.total(), 4 / .75));
  record("B_east_body_reverse_no_ban", control);
  CHECK(!connect_local(b, car, east, control.end).ok());
  CHECK(connect_local(free_b, car, east, control.end).ok());
  const auto cross = evaluate_motion(b, car, {20.5, 15.1, 0}, {{R, 1, 0}});
  CHECK(cross.failure == MotionFailure::WestwardForbidden && cross.end.x_m < 20);
  record("B_enter_ban_mid_edge", cross);
  car.supports_pivot = true;
  const auto pivot = evaluate_motion(b, car, east, {{P, 0, kPi / 4}});
  CHECK(pivot.sweep_failure == SweepFailure::PivotDisallowedByTerrain);
  record("B_forbidden_pivot", pivot);

  // 50 intervals. The slope boundary falls halfway between samples 24 and 25.
  MotionConfig risk;
  risk.footprint.risk_kappa = 1;
  const auto mixed = evaluate_motion(b, car, {9.02, 15.1, 0}, {{F, 2, 0}}, Gear::None, risk);
  CHECK(mixed.ok() && mixed.samples_checked == 51);
  CHECK(near(mixed.cost.total(), .98 / .8 + 1.02 / .65));
  record("B_mixed_scores_kappa_1", mixed);

  const Pose north{14.9, 24.1, quarter};
  const auto retreat = connect_local(c, car, north, {14.9, 12.1, quarter}, Gear::Forward);
  replay(c, car, north, retreat);
  CHECK(retreat.segments.size() == 1 && retreat.segments[0].primitive.action == R);
  CHECK(near(retreat.cost.total(), 2 * 12 / .8 + 1) && retreat.cost.switches == 1);
  for (const auto& sample : retreat.segments[0].samples)
    CHECK(near(sample.x_m, 14.9) && near(sample.yaw_rad, quarter));
  CHECK(same_pose(retreat.end, {14.9, 12.1, quarter}));
  record("C_reverse_body_north", retreat);
  const auto turn = evaluate_motion(c, car, north, {{P, 0, -kPi / 4}});
  CHECK(turn.sweep_failure == SweepFailure::HardObstacle);
  record("C_pivot_hits_wall", turn);
}

// One changed cell on a read-only map. Motion should only see TerrainMap queries.
struct Patch : TerrainMap {
  explicit Patch(const Scene& scene) : base(scene) {}
  const Scene& base;
  CellIndex index{71, 58};
  TerrainQuery value;
  double resolution_m() const override { return .2; }
  int cells_per_meter() const override { return 5; }
  TerrainQuery at(int i, int j) const override {
    return index == CellIndex{i, j} ? value : base.at(i, j);
  }
};

void check_failures(const Scene& a) {
  const Vehicle car;
  const Pose start{10, 10, 0};
  Patch map(a);
  const MotionPrimitive arc{F, 6 * quarter, quarter};
  const auto unknown = evaluate_motion(map, car, start, {arc});
  CHECK(unknown.verdict == Verdict::Unknown && unknown.sweep_failure == SweepFailure::UnknownTerrain);
  CHECK(unknown.failure_cell == map.index);
  record("patch_unknown_mid_arc", unknown);
  // The direct arc is unknown, but a narrower turn can avoid this cell entirely.
  const auto detour = connect_local(map, car, start, {16, 16, quarter});
  CHECK(detour.ok() && detour.segments.size() == 3 && same_pose(detour.end, {16, 16, quarter}));
  CHECK(!std::binary_search(detour.affected_cells.begin(), detour.affected_cells.end(), map.index));
  for (const auto& seg : detour.segments) CHECK(check_trajectory(map, car, seg.samples).ok());
  record("patch_avoid_unknown", detour);
  map.index = {80, 80};  // All connections must check the goal footprint.
  const auto unseen = connect_local(map, car, start, {16, 16, quarter});
  CHECK(unseen.verdict == Verdict::Unknown && unseen.failure_cell == map.index);
  record("patch_unknown_goal", unseen);
  map.index = {71, 58};
  map.value = a.at(71, 58);
  map.value.cell.hard_obstacle = true;
  // A chord-only check misses the wall. The actual circular path must hit it.
  CHECK(check_trajectory(map, car, {start, {16, 16, quarter}}).ok());
  const auto collision = evaluate_motion(map, car, start, {arc});
  CHECK(collision.verdict == Verdict::Blocked && collision.sweep_failure == SweepFailure::HardObstacle);
  CHECK(collision.failure_cell == map.index && collision.end.yaw_rad > 0 &&
        collision.end.yaw_rad < quarter);
  record("patch_wall_mid_arc", collision);

  map.value = a.at(0, 0);
  map.value.forbid_westward = true;
  map.index = {75, 75};
  const auto diagonal = evaluate_motion(map, car, {16.1, 16.1, kPi / 4}, {{R, 3, 0}});
  CHECK(diagonal.failure == MotionFailure::WestwardForbidden && diagonal.failure_cell == map.index);
  record("patch_diagonal_reverse_ban", diagonal);
  CHECK(evaluate_motion(map, car, {15.1, 15.1, 3 * quarter}, {{F, 1, 0}}).ok());

  // Net displacement is east, but the last part of this arc heads west.
  map.index = {62, 72};
  const auto turn = evaluate_motion(map, car, start, {{F, 3 * .75 * kPi, .75 * kPi}});
  CHECK(turn.failure == MotionFailure::WestwardForbidden && turn.failure_cell == map.index);
  CHECK(turn.end.yaw_rad > quarter && turn.end.x_m > start.x_m);
  record("patch_west_mid_turn", turn);

  map.index = {75, 75};
  map.value.cell.score[0] = 0;
  MotionConfig zero;
  zero.footprint.pass_threshold = 0;
  const auto unpriced = evaluate_motion(map, car, east, {{F, 1, 0}}, Gear::None, zero);
  CHECK(unpriced.verdict == Verdict::Blocked && unpriced.failure == MotionFailure::ZeroTravelScore);
  record("patch_zero_score", unpriced);
  map.value.cell.precision[0] = 0;
  CHECK(evaluate_motion(map, car, east, {{F, 1, 0}}).verdict == Verdict::Unknown);

  MotionConfig budget;
  budget.footprint.max_samples = 51;
  const auto limit = evaluate_motion(a, car, east, {{F, 1, 0}, {R, 1, 0}}, Gear::None, budget);
  CHECK(limit.verdict == Verdict::Timeout && limit.sweep_failure == SweepFailure::SampleLimitExceeded);
  CHECK(limit.samples_checked == 26 && near(limit.end.x_m, 16.1));
  record("A_shared_budget_51", limit);
  ++budget.footprint.max_samples;
  CHECK(evaluate_motion(a, car, east, {{F, 1, 0}, {R, 1, 0}}, Gear::None, budget).ok());
  CHECK(connect_local(a, car, east, {19.1, 15.1, 0}, Gear::None, budget).verdict == Verdict::Timeout);

  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto& cmd : std::vector<MotionPrimitive>{{F, -1, 0}, {P, 1, .3}, {F, 0, 0},
                                                     {R, 1, nan}, {F, nan, 0}, {P, 0, 0}})
    CHECK(evaluate_motion(a, car, east, {cmd}).verdict == Verdict::Invalid);
  CHECK(connect_local(a, car, east, {nan, 0, 0}).verdict == Verdict::Invalid);
  MotionConfig bad;
  bad.switch_cost = -1;
  CHECK(evaluate_motion(a, car, east, {{F, 1, 0}}, Gear::None, bad).verdict == Verdict::Invalid);
  bad.switch_cost = 1;
  bad.footprint.max_corner_step_m = 0;
  CHECK(evaluate_motion(a, car, east, {{F, 1, 0}}, Gear::None, bad).verdict == Verdict::Invalid);
}

}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(9)
              << "case,verdict,reason,gear_in,gear_out,actions,length_m,min_radius_m,"
                 "end_x_m,end_y_m,end_yaw_rad,"
                 "samples,cells,failure_i,failure_j,travel,terrain,switches,switch_cost,pivot,total\n";
    const Scene a(SceneId::A);
    check_gears(a);
    check_curves(a);
    check_arc_connections(a);
    check_connections(a);
    check_directed_terrain();
    check_failures(a);
    return std::cout ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
