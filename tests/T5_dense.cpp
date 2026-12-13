#include "nav_goal/dense.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

constexpr double north = kPi / 2;
constexpr double south = 3 * north;
constexpr Pose east{15.1, 15.1, 0};

bool close(const Pose& a, const Pose& b) {
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m) <= 1e-8 &&
         std::abs(shortest_yaw_delta(a.yaw_rad, b.yaw_rad)) <= 1e-9;
}

char gear(Gear g) { return g == Gear::None ? '-' : g == Gear::Reverse ? 'R' : 'F'; }

struct Trial {
  std::string name;
  Pose start, goal;
  Gear incoming{Gear::None};
  DenseConfig cfg{};
};

struct Stats {
  std::string actions;
  std::size_t samples{}, switches{}, arcs{};
  double cost{}, chained_cost{};
};

// Check every published segment with T2. Verify each fixed edge cost with T3
// and also execute the full sequence from the previous actual endpoint.
Stats replay(const TerrainMap& map, const Vehicle& car, const Trial& t, const DenseResult& r) {
  Stats s;
  CHECK(r.gear_in == t.incoming);
  if (!r.ok()) {
    CHECK(r.poses.empty() && r.edges.empty() && std::isinf(r.cost));
    CHECK(r.failure != DenseFailure::None && r.gear_out == t.incoming);
    return s;
  }
  CHECK(r.failure == DenseFailure::None && r.poses.size() == r.edges.size() + 1);
  CHECK(close(r.poses.front(), t.start) && close(r.poses.back(), t.goal));
  Pose actual = t.start;
  Gear incoming = t.incoming;
  for (std::size_t i = 0; i < r.edges.size(); ++i) {
    const auto& edge = r.edges[i];
    CHECK(edge.ok() && edge.gear_in == incoming && !edge.segments.empty());
    CHECK(!edge.affected_cells.empty() && close(edge.end, r.poses[i+1]));
    CHECK(!edge.segments.front().samples.empty());
    const Pose from = edge.segments.front().samples.front();
    CHECK(close(from, r.poses[i]));
    std::vector<MotionPrimitive> commands;
    Pose last = actual;
    for (const auto& seg : edge.segments) {
      const auto& p = seg.primitive;
      CHECK(!seg.samples.empty() && close(seg.samples.front(), last));
      CHECK(check_trajectory(map, car, seg.samples, t.cfg.motion.footprint).ok());
      last = seg.samples.back();
      commands.push_back(p);
      s.samples += seg.samples.size();
      s.actions += p.action == Action::Pivot ? (p.delta_yaw_rad > 0 ? '+' : '-')
                   : p.action == Action::Reverse ? 'R' : 'F';
      if (p.action != Action::Pivot && p.delta_yaw_rad != 0) {
        ++s.arcs;
        CHECK(p.length_m >= car.min_turn_radius_m * std::abs(p.delta_yaw_rad));
      }
    }
    CHECK(close(last, edge.end));
    const auto checked = evaluate_motion(map, car, from, commands, incoming, t.cfg.motion,
                                         r.poses[i+1]);
    CHECK(checked.ok() && checked.gear_out == edge.gear_out);
    CHECK(checked.affected_cells == edge.affected_cells);
    CHECK(std::abs(checked.cost.total() - edge.cost.total()) < 1e-8);
    const auto chained = evaluate_motion(map, car, actual, commands, incoming, t.cfg.motion,
                                         r.poses[i+1]);
    CHECK(chained.ok() && chained.gear_out == edge.gear_out);
    actual = chained.end;
    incoming = chained.gear_out;
    s.switches += checked.cost.switches;
    s.cost += checked.cost.total();
    s.chained_cost += chained.cost.total();
  }
  CHECK(close(actual, t.goal) && incoming == r.gear_out);
  CHECK(std::abs(r.cost - s.cost) < 1e-6);
  return s;
}

DenseResult pair_search(const TerrainMap& map, const DenseBounds& bounds, const Vehicle& car,
                        Trial t, Verdict expected, DenseFailure reason = DenseFailure::None) {
  double reference = 0;
  for (auto mode : {DenseAlgorithm::Dijkstra, DenseAlgorithm::AStar}) {
    t.cfg.algorithm = mode;
    const auto r = search_dense(map, bounds, car, t.start, t.goal, t.incoming, t.cfg);
    const bool astar = mode == DenseAlgorithm::AStar;
    if (r.verdict != expected || r.failure != reason)
      throw std::runtime_error(t.name + (astar ? " A* " : " Dijkstra ") + r.reason());
    CHECK(r.expanded <= t.cfg.max_expansions);
    const auto stats = replay(map, car, t, r);
    if (!astar) reference = r.cost;
    const double delta = r.ok() ? std::abs(r.cost - reference) : 0;
    CHECK(delta <= 1e-6);
    std::cout << t.name << ',' << (astar ? "astar" : "dijkstra") << ',' << t.cfg.spacing_m << ','
              << t.start.x_m << ',' << t.start.y_m << ',' << t.start.yaw_rad << ','
              << t.goal.x_m << ',' << t.goal.y_m << ',' << t.goal.yaw_rad << ','
              << gear(r.gear_in) << ',' << gear(r.gear_out) << ',' << t.cfg.motion.reverse_factor << ','
              << t.cfg.motion.switch_cost << ',' << t.cfg.motion.pivot_cost_per_rad << ','
              << verdict_name(r.verdict) << ',' << r.reason() << ','
              << r.expanded << ',' << r.evaluated << ',' << r.edges.size() << ','
              << stats.samples << ',' << stats.arcs << ',' << stats.switches << ',';
    if (r.ok()) std::cout << r.cost << ',' << delta << ',' << stats.cost << ','
                          << stats.chained_cost << ',' << stats.actions;
    else std::cout << "na,na,na,na,na";
    std::cout << '\n';
    if (astar) return r;
  }
  throw std::logic_error("missing A*");
}

DenseResult run(const Scene& scene, const Vehicle& car, const Trial& t,
                Verdict expected = Verdict::Feasible, DenseFailure reason = DenseFailure::None) {
  return pair_search(SceneMap(scene), {0, 0, scene.width() * Scene::kResolutionM,
                                      scene.height() * Scene::kResolutionM}, car, t, expected, reason);
}

void check_open(const Scene& a, Vehicle car) {
  const auto identity = run(a, car, {"A_identical", east, east, Gear::Reverse});
  CHECK(identity.edges.empty() && identity.expanded == 0 && identity.cost == 0);
  const auto turn = run(a, car, {"A_turn", east, {15.1, 15.1, kPi}, Gear::Reverse});
  CHECK(turn.edges.size() == 4 && std::abs(turn.cost - kPi) < 1e-9);
  for (const auto& e : turn.edges) CHECK(e.gear_out == Gear::Reverse && e.cost.switches == 0);

  const Trial straight{"A_straight", east, {18.1, 15.1, 0}};
  const auto direct = run(a, car, straight);
  CHECK(direct.edges.size() == 3 && std::abs(direct.cost - 3 / .9) < 1e-9);
  const auto again = search_dense(a, car, straight.start, straight.goal);
  CHECK(again.ok() && again.cost == direct.cost && again.expanded == direct.expanded);
  CHECK(direct.expanded < search_dense(a, car, straight.start, straight.goal, Gear::None,
                                      DenseConfig{DenseAlgorithm::Dijkstra}).expanded);

  Trial reverse{"A_reverse_cheap", east, {12.1, 15.1, 0}, Gear::Forward};
  reverse.cfg.motion.reverse_factor = .4;
  reverse.cfg.motion.switch_cost = .3;
  const auto back = run(a, car, reverse);
  CHECK(std::abs(back.cost - (.3 + 1.2 / .9)) < 1e-9);
  CHECK(back.edges.front().gear_out == Gear::Reverse && back.edges.front().cost.switches == 1);

  const auto exact = run(a, car, {"A_off_grid", east, {16.43, 15.36, .37}});
  CHECK(close(exact.edges.back().end, {16.43, 15.36, .37}));
  Trial sink{"A_later_arrival", east, {17.1, 16.05, 0}};
  sink.cfg.spacing_m = 2;
  const auto first = connect_local(a, car, east, sink.goal);
  const auto better = run(a, car, sink);
  CHECK(first.ok() && better.edges.size() == 2 && better.cost < first.cost.total() - .01);
  const double yaw = .19;
  const auto rotated = run(a, car, {"A_rotated", {10.1, 10.1, yaw},
                                    {10.1 + std::cos(yaw), 10.1 + std::sin(yaw), yaw}});
  CHECK(rotated.edges.size() == 1 && std::abs(rotated.cost - 1 / .9) < 1e-9);

  car.supports_pivot = false;
  const auto arc = run(a, car, {"A_curve", east, {18.1, 16.1, kPi / 4}});
  CHECK(arc.edges.size() == 1 && arc.edges.front().segments.size() == 3);
  CHECK(arc.edges.front().segments[1].primitive.delta_yaw_rad == kPi / 4);
  const auto rewind = run(a, car, {"A_reverse_curve", {18.1, 16.1, kPi / 4}, east});
  CHECK(rewind.edges.size() == 1 && std::abs(rewind.cost - 2 * arc.cost) < 1e-8);
}

void check_limits(const Scene& a, const Vehicle& car) {
  Trial t{"A_limit", east, {17.1, 15.1, 0}};
  t.cfg.max_expansions = 1;
  const auto stopped = run(a, car, t, Verdict::Timeout, DenseFailure::ExpansionLimit);
  CHECK(stopped.expanded == 1);
  t.name = "A_sample_limit";
  t.cfg.max_expansions = 100;
  t.cfg.motion.footprint.max_samples = 2;
  run(a, car, t, Verdict::Timeout, DenseFailure::SampleLimit);
  t.cfg = {};
  t.cfg.spacing_m = 0;
  CHECK(search_dense(a, car, east, t.goal, Gear::None, t.cfg).verdict == Verdict::Invalid);
  CHECK(search_dense(a, car, east, {2, 3, std::nan("")}).verdict == Verdict::Invalid);
  CHECK(search_dense(a, car, east, {1e300, 0, 0}).verdict == Verdict::Invalid);
  CHECK(search_dense(a, car, {0, 0, 0}, {0, 0, 0}).failure == DenseFailure::StartRejected);
  CHECK(search_dense(a, car, east, {.1, .1, 0}).failure == DenseFailure::GoalRejected);
}

// Near terrain grid lines, a one-ulp shift of an intermediate sample can
// change its score. Exercise 5x5 windows at both cell centers and boundaries.
void check_noisy(const Vehicle& car) {
  const Scene noisy(SceneId::ANoisy, 42);
  std::mt19937 rng(42);
  for (int n = 0; n < 64; ++n) {
    DenseConfig cfg;
    cfg.motion.reverse_factor = (1 + rng() % 4) * .5;
    cfg.motion.switch_cost = rng() % 4;
    cfg.motion.pivot_cost_per_rad = (rng() % 4) * .5;
    const double step = (1 + rng() % 5) * .2;
    cfg.spacing_m = step;
    const double a = n % 2 ? 10.1 : 10.;
    const auto yaw = [&] { return (rng() % 8) * kPi / 4; };
    const auto position = [&] { return a + step * (static_cast<int>(rng() % 5) - 2); };
    const Trial t{"A_noisy_" + std::to_string(n), {a, a, yaw()}, {position(), position(), yaw()},
                  static_cast<Gear>(rng() % 3), cfg};
    const double r = 2.1 * step;
    pair_search(SceneMap(noisy), {a - r, a - r, a + r, a + r}, car, t, Verdict::Feasible);
  }
}

// Only a south-facing vehicle can stand at the last site. Its predecessor
// must reverse north from the corner. Both gears can reach that corner.
struct CornerMap final : TerrainMap {
  const Scene& scene;
  explicit CornerMap(const Scene& a) : scene(a) {}
  bool unknown{};
  double resolution_m() const override { return .2; }
  int cells_per_meter() const override { return 5; }
  TerrainQuery at(int i, int j) const override {
    auto q = scene.at(i, j);
    if (i == 55 && j == 55) {
      q.cell.score.fill(0);
      q.cell.score[6] = .9;
      q.pivot_allowed = false;
    }
    if (unknown && i == 55 && j == 50) q.cell.precision.fill(0);
    return q;
  }
};

void check_arrival(const Scene& a, const Vehicle& car) {
  CornerMap map(a);
  const DenseBounds window{10, 10, 12, 12};
  Trial t{"corner_high_shift", {10.1, 10.1, 0}, {11.1, 11.1, south}};
  t.cfg.motion.switch_cost = 10;
  const auto all_reverse = pair_search(map, window, car, t, Verdict::Feasible);
  CHECK(std::abs(all_reverse.cost - (3 * north + 4 / .9)) < 1e-8);
  for (const auto& edge : all_reverse.edges)
    CHECK(edge.gear_out != Gear::Forward && edge.cost.switches == 0);

  t.name = "corner_low_shift";
  t.cfg.motion.switch_cost = 1;
  const auto mixed = pair_search(map, window, car, t, Verdict::Feasible);
  CHECK(std::abs(mixed.cost - (north + 3 / .9 + 1)) < 1e-8);
  CHECK(mixed.edges.front().gear_out == Gear::Forward && mixed.edges.back().cost.switches == 1);

  t.name = "corner_unknown";
  map.unknown = true;
  pair_search(map, window, car, t, Verdict::Unknown, DenseFailure::UnknownTerrain);
}

void check_scenes(const Vehicle& car) {
  const Scene b(SceneId::B), control(SceneId::BNoWestLimit), c(SceneId::C);
  const Pose west_bank{9.1, 15.1, 0}, east_bank{21.1, 15.1, 0};
  const auto downhill = run(b, car, {"B_downhill", west_bank, east_bank});
  CHECK(downhill.edges.size() == 12);
  for (const auto& e : downhill.edges) CHECK(e.gear_out == Gear::Forward);
  const auto up = run(b, car, {"B_uphill", east_bank, west_bank},
                      Verdict::Blocked, DenseFailure::NoPath);
  CHECK(up.expanded > 0 && up.evaluated > 0);
  Trial slope{"B_ban", {16.1, 15.1, 0}, {14.1, 15.1, 0}};
  const DenseBounds window{14, 15, 17, 16};
  pair_search(SceneMap(b), window, car, slope, Verdict::Blocked, DenseFailure::NoPath);
  slope.name = "B_no_ban";
  const auto reverse = pair_search(SceneMap(control), window, car, slope, Verdict::Feasible);
  CHECK(std::abs(reverse.cost - 4 / .75) < 1e-9 && reverse.edges[0].gear_out == Gear::Reverse);

  const auto straight = run(c, car, {"C_straight", {14.9, 24.1, north}, {14.9, 10.1, north},
                                     Gear::Forward});
  CHECK(straight.edges.size() == 14);
  for (const auto& e : straight.edges)
    for (const auto& seg : e.segments)
      for (const auto& p : seg.samples) {
        CHECK(seg.primitive.action == Action::Reverse && std::abs(p.yaw_rad - north) < 1e-9);
        CHECK(std::abs(p.x_m - 14.9) < 1e-9);
      }

  const auto escape = run(c, car, {"C_retreat", {14.9, 24.1, north}, {14.9, 4.1, south},
                                   Gear::Forward});
  CHECK(escape.edges.front().gear_out == Gear::Reverse);
  bool turned = false;
  for (const auto& e : escape.edges) {
    for (const auto& seg : e.segments) {
      for (const auto& p : seg.samples) {
        if (p.y_m >= 10) {
          CHECK(seg.primitive.action == Action::Reverse && heading_bin(p.yaw_rad) == 2);
          // A tangent arc can start in the last terrain cell before the bay.
          if (p.y_m >= 10.2) {
            CHECK(std::abs(p.yaw_rad - north) < 1e-9 && std::abs(p.x_m - 14.9) < 1e-9);
          } else {
            CHECK(std::abs(p.yaw_rad - north) <= 2.5 * kPi / 180 + 1e-9);
          }
        } else if (seg.primitive.action == Action::Pivot) {
          turned = true;
        }
      }
    }
  }
  CHECK(turned && escape.edges.back().gear_out == Gear::Forward);

  const Scene closed(SceneId::DSealed);
  const Pose fork{14.9, 6.1, north}, goal{32.1, 35.1, north};
  CHECK(check_pose(closed, car, goal).ok());
  const auto none = run(closed, car, {"D_sealed", fork, goal}, Verdict::Blocked, DenseFailure::NoPath);
  CHECK(none.expanded > 0);
  const Scene open(SceneId::D);
  const auto side = run(open, car, {"D_open", fork, goal});
  CHECK(side.edges.size() > 2);
}

}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(9)
              << "case,algorithm,spacing_m,start_x,start_y,start_yaw,goal_x,goal_y,goal_yaw,"
                 "gear_in,gear_out,reverse_factor,switch_cost,pivot_cost_per_rad,verdict,reason,"
                 "expanded,evaluated,edges,samples,arcs,switches,"
                 "cost,abs_delta,replayed_cost,chained_cost,actions\n";
    Vehicle car;
    car.supports_pivot = true;
    const Scene a(SceneId::A);
    check_open(a, car);
    check_limits(a, car);
    check_arrival(a, car);
    check_noisy(car);
    check_scenes(car);
    return std::cout ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
