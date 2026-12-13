#include "nav_goal/fusion.hpp"
#include "nav_goal/observation.hpp"
#include "occlusion_cases.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

bool near(double a, double b) { return std::abs(a-b) < 1e-11; }

FrameSample point(double x, double score) {
  TerrainQuery q;
  q.status = TerrainStatus::Known;
  q.source = TerrainSource::Synthetic;
  q.cell.score.fill(score);
  q.cell.precision.fill(100);
  q.cell.visit = Visit::Visited;  // Truth metadata must not mark the fused cell visited.
  q.pivot_allowed = true;
  return {x, .1, q};
}

ObservationFrame frame(std::uint64_t id, double score, double range = 0) {
  return {id, id / 10., {.1 - range, .1, 0}, FrameAxes::World, FrameAxes::World, {point(.1, score)}};
}

void record(const char* name, const MapChanges& changes, double expected, double precision,
            double kappa = 0) {
  const auto q = changes.snapshot.at(0,0);
  FootprintConfig cfg;
  cfg.risk_kappa = kappa;
  const auto risk = risk_score(q, 0, cfg);
  CHECK(near(q.cell.score[0], expected) && near(q.cell.precision[0], precision));
  std::cout << name << ',' << changes.snapshot.version() << ',' << changes.dirty.size()
            << ',' << q.cell.score[0] << ',' << q.cell.precision[0] << ',';
  if (risk) std::cout << *risk;
  else std::cout << "na";
  std::cout << ',' << int(q.cell.visit) << ',' << int(q.status) << ",na,na\n";
}

void weights() {
  FusionMap map({1, .25, 1, 100});
  auto missing = frame(1, 1);
  missing.samples.front().terrain.cell.precision.fill(0);
  auto empty = map.integrate(missing);
  CHECK(empty.accepted && !empty.changed && !empty.version && !map.snapshot().tile_count());
  CHECK(!risk_score(map.snapshot().at(0,0), 0));
  record("unknown", map.consume(), 0, 0);
  CHECK(map.integrate(frame(2,.2)).changed);
  const auto old = map.consume();
  record("first", old, .2, 1);
  CHECK(old.snapshot.at(0,0).cell.visit == Visit::Scanned);
  CHECK(map.integrate(frame(3,.8)).version == 2);
  const auto equal = map.consume();
  record("equal", equal, .5, 2, .25);
  FootprintConfig cfg;
  cfg.risk_kappa = .25;
  const auto q = equal.snapshot.at(0,0);
  CHECK(near(*risk_score(q, 0, cfg), .5 - .25/std::sqrt(2.)));
  cfg.min_precision = 2;
  CHECK(!risk_score(q, 0, cfg));
  CHECK(near(old.snapshot.at(0,0).cell.score[0], .2));
  auto replay = frame(2, 1);
  replay.samples[0].terrain.cell.hard_obstacle = true;
  const auto dropped = map.integrate(replay);
  CHECK(!dropped.accepted && !dropped.changed && dropped.version == 2);
  const auto clean = map.consume();
  CHECK(clean.dirty.empty() && clean.hard_hits.empty());
  record("duplicate", clean, .5, 2);

  FusionMap distances({1, .25, 1, 100});
  distances.integrate(frame(1,.2));
  distances.integrate(frame(2,.8,2));
  record("near_far", distances.consume(), .4, 1.5);

  FusionMap decay({1, 0, .5, 2});
  decay.integrate(frame(1, .2));
  auto scans = frame(2, .8);
  scans.samples.push_back(point(.1, .8));
  for (auto& z : scans.samples) z.terrain.cell.precision[1] = 0;
  decay.integrate(scans);
  const auto capped = decay.consume();
  record("decay_cap", capped, .68, 2);
  const auto partial = capped.snapshot.at(0,0);
  CHECK(near(partial.cell.precision[1],.5) && near(partial.cell.score[1],.2));
  auto bad = frame(3, .3);
  bad.samples.push_back(point(.3, std::numeric_limits<double>::quiet_NaN()));
  bool rejected = false;
  try { decay.integrate(bad); } catch (const std::invalid_argument&) { rejected = true; }
  CHECK(rejected && decay.snapshot().version() == 2 && decay.integrate(frame(3,.3)).accepted);
}

void hard_hits() {
  FusionMap map({1, 0, 1, 100});
  auto initial = frame(10, .95);
  for (int j = -5; j <= 5; ++j)
    for (int i = -6; i <= 6; ++i) {
      if (!i && !j) continue;
      auto s = point((i + .5)/5, .95);
      s.y_m = (j + .5)/5;
      initial.samples.push_back(s);
    }
  CHECK(map.integrate(initial).changed);
  CHECK(map.mark_visited({{0,0}, {123,456}}));
  CHECK(!map.mark_visited({{0,0}}));
  const auto visited = map.consume();
  const Pose here{.1,.1,0};
  CHECK(check_pose(visited.snapshot, Vehicle{}, here).ok());
  CHECK(visited.snapshot.at(123,456).status == TerrainStatus::Unknown);
  record("visited", visited, .95, 1);
  auto wall = frame(11, .99);
  wall.samples.front().terrain.cell.hard_obstacle = true;
  wall.samples.push_back(point(.1, 1));
  CHECK(map.integrate(wall).changed);
  const auto blocked = map.snapshot();
  CHECK(blocked.at(0,0).cell.visit == Visit::Visited && blocked.at(0,0).cell.hard_obstacle);
  CHECK(risk_score(blocked.at(0,0),0) == 0.);
  CHECK(check_pose(blocked, Vehicle{}, here).failure == SweepFailure::HardObstacle);
  CHECK(check_pose(visited.snapshot, Vehicle{}, here).ok());
  const auto changes = map.consume();
  CHECK((changes.hard_hits == std::set<TileKey>{{0,0}} && changes.dirty == changes.hard_hits));
  record("first_hit", changes, 0, 0);
  CHECK(map.integrate(frame(12, .8)).changed);
  CHECK(check_pose(map.snapshot(), Vehicle{}, here).ok());
  record("recovered", map.consume(), .8, 1);
  wall.id = 13;
  map.integrate(wall);
  auto free = frame(14,.9);
  free.samples.push_back(point(7.1, .6));
  map.integrate(free);
  const auto both = map.consume();
  CHECK((both.hard_hits == std::set<TileKey>{{0,0}}));
  CHECK((both.dirty == std::set<TileKey>{{0,0},{1,0}}));
  record("hit_then_free", both, .9, 1);
  CHECK(map.consume().dirty.empty() && map.consume().hard_hits.empty());
}
}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(9)
              << "case,version,dirty,mean,precision,risk,visit,status,observed,differences\n";
    weights();
    hard_hits();
    check_occlusion();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
