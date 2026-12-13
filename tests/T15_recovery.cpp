#include "nav_goal/navigator.hpp"
#include "local_cases.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

inline void report(const char* name, const nav_goal::Decision& d) {
  using namespace nav_goal;
  const auto move = d.status == NavigationStatus::Move;
  if (move != d.local.ok() || d.local.segments.size() != (move ? 1u : 0u))
    throw std::runtime_error("decision/action mismatch");
  std::cout << name << ',' << d.version << ','
            << (move ? "move" : d.status == NavigationStatus::Stop ? "stop" : "reached")
            << ',' << d.reason << ',';
  if (move) {
    const auto action = d.local.segments.at(0).primitive.action;
    std::cout << (action == Action::Pivot ? "pivot" : action == Action::Reverse ? "reverse" : "forward")
              << ',' << d.local.end.x_m << ',' << d.local.end.y_m << ',' << d.local.end.yaw_rad;
  } else std::cout << "na,na,na,na";
  std::cout << ',' << d.cost << ',';
  auto target = d.frontier ? d.frontier : d.turnaround;
  if (target) std::cout << target->x_m << ',' << target->y_m;
  else std::cout << "na,na";
  std::cout << '\n';
}

#include "recovery_cases.hpp"

namespace {
using namespace nav_goal;
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

bool close(double a, double b) { return std::abs(a - b) < 1e-8; }

void switching() {
  const Vehicle car{2, 1.2, 2.5, true};
  const Scene grass(SceneId::A);
  const Pose start{4.1, 5.1, 0}, goal{14.1, 5.1, 0};
  TileMap tiles;
  std::vector<CellUpdate> changes;
  for (int i = 0; i < 90; ++i)
    for (int j = 0; j < 50; ++j) changes.push_back({{i, j}, grass.at(i, j)});
  CHECK(tiles.apply(changes));
  auto map = tiles.consume().snapshot;
  NavigationConfig cfg;
  cfg.frontier.route.radius_m = 0;
  auto& motion = cfg.frontier.route.motion;
  motion.terrain_weight = 0;
  motion.pivot_cost_per_rad = 20;
  cfg.local.yaw_rad = kPi;
  Roadmap g;
  for (auto pose : {start, goal}) {
    Seed seed;
    seed.pose = pose;
    seed.cell = map.index(pose.x_m, pose.y_m);
    seed.component = 0xff;
    g.add_hub({seed, build_rotations(map, car, pose.x_m, pose.y_m, motion), map.version()});
  }
  // A pair of opposite turns plus 10 m forward. Prices come from actual
  // motions, so changing only the new road tests retained route identity.
  const auto road = [&](double angle) {
    std::vector<MotionPrimitive> commands;
    if (angle > 0) commands = {{Action::Pivot, 0, angle}, {Action::Pivot, 0, -angle}};
    commands.push_back({Action::Forward, 10, 0});
    auto m = evaluate_motion(map, car, start, commands, Gear::None, motion, goal);
    CHECK(m.ok());
    g.add_edge({0, 1, 0, 0, std::move(m), map.version()});
  };
  Navigator nav(car, goal, cfg);
  const auto offer = [&](const char* name, double angle, double price, double selected) {
    road(angle);
    const auto view = RepairGraph(g, map, car, motion).view();
    const auto baseline = search_route(map, view.graph, car, start, goal, Gear::None, cfg.frontier.route);
    CHECK(baseline.ok() && close(baseline.cost, price));
    const auto d = nav.update(map, view, start, Gear::None);
    report(name, d);
    CHECK(d.status == NavigationStatus::Move && close(d.cost, selected));
    CHECK(close(d.local.end.yaw_rad, (selected - 10) / 40));
    return d.reason;
  };
  CHECK(offer("original", 2.25, 100, 100) == "goal_route");
  CHECK(offer("offer95", 2.125, 95, 100) == "keep");
  CHECK(offer("offer90", 2, 90, 100) == "keep");
  CHECK(offer("offer89", 1.975, 89, 89) == "switch");

  road(0);
  RepairGraph repair(g, map, car, motion);
  auto no_turn = grass.at(20, 25);
  no_turn.pivot_allowed = false;
  CHECK(tiles.apply({{{20, 25}, no_turn}}));
  const auto update = tiles.consume();
  map = update.snapshot;
  repair.invalidate(update);
  repair.repair();
  const auto view = repair.view();
  CHECK(view.graph.edges().size() == 1);
  auto d = nav.update(map, view, start, Gear::None);
  report("old_blocked", d);
  CHECK(d.status == NavigationStatus::Stop && d.reason == "route_blocked");
  d = nav.update(map, view, start, Gear::None);
  report("new_after_stop", d);
  CHECK(close(d.cost, 10) && close(d.local.end.x_m, 6.1));

  // With continuous query links a clipped step can reconnect mid-edge.
  cfg.frontier.route.radius_m = 10;
  Navigator tracker(car, goal, cfg);
  Pose actual = start;
  Gear gear = Gear::None;
  for (int i = 0; i < 5; ++i) {
    d = tracker.update(map, view, actual, gear);
    report("advance", d);
    CHECK(close(d.cost, 10 - 2*i) && close(d.local.end.x_m, actual.x_m + 2));
    if (i) CHECK(d.reason == "keep");
    actual = d.local.end;
    gear = d.local.gear_out;
  }
  d = tracker.update(map, view, actual, gear);
  report("complete", d);
  CHECK(d.status == NavigationStatus::Reached);
  Navigator heading(car, {goal.x_m, goal.y_m, kPi/2}, cfg);
  d = heading.update(map, view, goal, gear);
  report("wrong_yaw", d);
  CHECK(d.status == NavigationStatus::Move && d.local.segments[0].primitive.action == Action::Pivot);
  d = heading.update(map, view, d.local.end, gear);
  report("aligned", d);
  CHECK(d.status == NavigationStatus::Reached);

  auto stale = view;
  stale.version--;
  d = nav.update(map, stale, start, Gear::None);
  report("stale", d);
  CHECK(d.status == NavigationStatus::Stop);
}

}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(9)
              << "case,version,status,reason,action,x,y,yaw,cost,target_x,target_y\n";
    local_cases::exercise();
    switching();
    recovery_cases::exercise();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
