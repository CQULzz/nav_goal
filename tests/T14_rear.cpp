#include "nav_goal/baselines.hpp"
#include "nav_goal/fusion.hpp"
#include "nav_goal/observation.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

using namespace nav_goal;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

int main() {
  const Vehicle car{2, 1.2, 2.5, true};
  const Pose start{14.9, 24.1, kPi / 2}, goal{14.9, 4.1, 3 * kPi / 2};
  const Scene scene(SceneId::C);
  auto frame = observe(SceneMap(scene), start, 1, 0, {5.3, 2 * kPi});
  FusionMap fusion({1, 0, 1, 1});
  CHECK(fusion.integrate(frame).accepted);
  const auto map = fusion.consume().snapshot;
  std::vector<CellIndex> cells;
  for (const auto& s : frame.samples) cells.push_back(map.index(s.x_m, s.y_m));
  const auto origin = map.index(start.x_m, start.y_m);
  ObservedLattice lattice(origin, car);
  const auto view = lattice.update(map, cells);
  auto cfg = baseline_config(Baseline::XYTheta, 5000).frontier;
  const auto plan = [&](const std::set<CellIndex>& excluded = {}) {
    return plan_frontier(map, view, car, start, goal, Gear::None, cfg, excluded);
  };

  CHECK(!FrontierConfig{}.rear_observation && cfg.rear_observation);
  cfg.rear_observation = false;
  const auto old = plan();
  CHECK(old.kind == PlanKind::Unreachable && old.prefix.commands().empty());

  cfg.rear_observation = true;
  const auto next = plan();
  CHECK(next.kind == PlanKind::Frontier && next.selected && next.prefix.ok());
  const auto& c = next.candidates.at(*next.selected);
  CHECK(c.rear_probe && c.reachable && c.arrival == Gear::Reverse);
  CHECK(c.risky && !c.anchor && c.penalty == cfg.penalty);
  CHECK(std::abs(c.pose.yaw_rad - start.yaw_rad) < 1e-8 && c.alignment < 1e-8);
  CHECK(std::abs(c.pose.y_m - 20.1) < 1e-8 && std::abs(c.pose.x_m - start.x_m) < 1e-8);
  CHECK(!next.prefix.commands().empty());
  for (const auto& cmd : next.prefix.commands()) CHECK(cmd.action == Action::Reverse);
  // T12 can have no eligible forward component. A rear view still exists.
  auto rear_only = view;
  rear_only.frontiers.clear();
  const auto fallback = plan_frontier(map, rear_only, car, start, goal, Gear::None, cfg);
  CHECK(fallback.selected && fallback.candidates.at(*fallback.selected).rear_probe);

  const auto excluded = plan({map.index(c.pose.x_m, c.pose.y_m)});
  CHECK(!excluded.selected && excluded.prefix.commands().empty());
  cfg.risk = RiskPolicy::Reject;
  const auto strict = plan();
  CHECK(strict.kind == PlanKind::Unsafe && strict.prefix.commands().empty());
  cfg.risk = RiskPolicy::Penalize;
  cfg.route.max_expansions = 0;
  const auto limited = plan();
  CHECK(limited.kind == PlanKind::Timeout && limited.prefix.commands().empty());
  for (const auto& attempted : limited.candidates) CHECK(!attempted.rear_probe);
  const auto rear_limit = plan_frontier(map, rear_only, car, start, goal, Gear::None, cfg);
  CHECK(rear_limit.kind == PlanKind::Timeout && rear_limit.prefix.commands().empty());
  CHECK(!rear_limit.candidates.empty() && rear_limit.candidates.front().rear_probe);
  cfg.route.max_expansions = 5000;

  // Block the line of sight just beyond the rear bumper. The viewpoint
  // itself stays reachable, but a wall cannot be probed through.
  const auto wall = map.index(c.pose.x_m, c.pose.y_m - 1.2);
  for (auto& s : frame.samples)
    if (map.index(s.x_m, s.y_m) == wall) s.terrain = scene.at(0, 0);
  FusionMap blocked({1, 0, 1, 1});
  CHECK(blocked.integrate(frame).accepted);
  const auto other = blocked.consume().snapshot;
  CHECK(other.at(wall.i, wall.j).status == TerrainStatus::HardObstacle);
  ObservedLattice rebuilt(origin, car);
  const auto other_view = rebuilt.update(other, cells);
  CHECK(search_route(other, other_view.graph, car, start, c.pose, Gear::None, cfg.route).ok());
  const auto blind = plan_frontier(other, other_view, car, start, goal, Gear::None, cfg);
  CHECK(!blind.selected && blind.prefix.commands().empty());
  for (const auto& attempted : blind.candidates) CHECK(!attempted.rear_probe);
}
