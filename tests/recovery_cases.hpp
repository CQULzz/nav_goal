#pragma once

#include "nav_goal/navigator.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace recovery_cases {
using namespace nav_goal;

constexpr Vehicle car{2, 1.2, 2.5, true};
constexpr double north = kPi / 2;
constexpr Pose blind{14.9, 24.1, north};
constexpr Pose exit_pose{14.9, 4.1, -north};

inline void require(bool ok, const char* reason) {
  if (!ok) throw std::runtime_error(reason);
}

inline bool same(Pose a, Pose b) {
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m) < 1e-8 &&
         std::abs(shortest_yaw_delta(a.yaw_rad, b.yaw_rad)) < 1e-9;
}

inline TileMap valley(int rows) {
  const Scene truth(SceneId::C);
  std::vector<CellUpdate> observations;
  for (int i = 40; i < 110; ++i)
    for (int j = 0; j < rows; ++j) observations.push_back({{i, j}, truth.at(i, j)});
  TileMap tiles;
  require(tiles.apply(observations), "empty valley");
  return tiles;
}

inline HubId node(Roadmap& roads, const MapSnapshot& map, Pose p, bool turn = false) {
  auto rotations = build_rotations(map, car, p.x_m, p.y_m);
  Seed s;
  s.pose = p;
  s.cell = map.index(p.x_m, p.y_m);
  for (const auto& c : rotations.graph.components())
    if (c.mask & (1u << heading_bin(p.yaw_rad))) s.component = c.mask;
  require(s.component && (!turn || s.component == 0xff), "invalid turnaround fixture");
  if (turn) s.roles.insert(SeedRole::Turnaround);
  return roads.add_hub({s, std::move(rotations), map.version()});
}

inline void link(Roadmap& roads, const MapSnapshot& map, HubId from, HubId to,
                 std::size_t heading = 2) {
  auto m = connect_local(map, car, roads.hubs().at(from).pose(heading),
                         roads.hubs().at(to).pose(heading));
  require(m.ok(), "invalid valley connector");
  roads.add_edge({from, to, heading, heading, std::move(m), map.version()});
}

inline MotionPrimitive checked(const Decision& d, const MapSnapshot& map, Pose p, Gear gear) {
  require(d.status == NavigationStatus::Move && d.version == map.version() && d.local.ok() &&
          d.local.segments.size() == 1 && d.local.gear_in == gear, "invalid recovery step");
  const auto cmd = d.local.segments.front().primitive;
  const auto m = evaluate_motion(map, car, p, {cmd}, gear, {}, d.local.end);
  require(m.ok() && m.gear_out == d.local.gear_out &&
          std::abs(m.cost.total() - d.local.cost.total()) < 1e-8, "step failed independent replay");
  return cmd;
}

inline void stopped(const Decision& d, const MapSnapshot& map) {
  require(d.status == NavigationStatus::Stop && d.version == map.version() &&
          d.local.segments.empty() && !d.reason.empty(), "stopped navigator leaked an action");
}

inline void turnaround() {
  auto tiles = valley(140);
  const auto map = tiles.consume().snapshot;
  Roadmap roads;
  const auto start = node(roads, map, blind);
  const auto middle = node(roads, map, {14.9, 22.1, north});
  const auto close = node(roads, map, {17.9, 8.1, north}, true);
  const auto far = node(roads, map, {14.9, 6.1, north}, true);
  const auto goal = node(roads, map, exit_pose);
  link(roads, map, start, middle);
  link(roads, map, middle, far);
  link(roads, map, close, far);  // Only the opposite direction exists.
  link(roads, map, far, goal, 6);
  RepairGraph repair(roads, map, car);
  const auto view = repair.view();
  NavigationConfig cfg;
  cfg.frontier.route.radius_m = 0;  // Do not bridge the missing road during attachment.
  const auto approach = [&](HubId id) {
    return search_route(map, view.graph, car, blind, roads.hubs()[id].pose(2),
                        Gear::Forward, cfg.frontier.route);
  };
  require(std::hypot(3., 16.) < 18. && approach(close).failure == RouteFailure::NoPath &&
          approach(far).ok(), "turnaround reachability control failed");
  const auto turned = roads.hubs()[far].pose(6);

  Navigator navigator(car, exit_pose, cfg);
  navigator.request_turnaround();
  Pose p = blind;
  Gear gear = Gear::Forward;
  double retreat = 0, rotation = 0;
  bool resumed = false, reached = false;
  for (int i = 0; i < 24; ++i) {
    const auto d = navigator.update(map, view, p, gear);
    ::report("far_turn", d);
    if (d.status == NavigationStatus::Reached) {
      require(same(p, exit_pose) && d.local.segments.empty() && resumed, "premature goal");
      reached = true;
      break;
    }
    const auto cmd = checked(d, map, p, gear);
    if (cmd.action == Action::Forward) {
      require(same(p, turned) && !d.turnaround && std::abs(rotation - kPi) < 1e-8,
              "original mission resumed before the full turn");
      resumed = true;
    } else {
      require(d.turnaround && same(*d.turnaround, turned) && !resumed, "wrong turnaround target");
      if (cmd.action == Action::Reverse) {
        require(rotation == 0 && std::abs(shortest_yaw_delta(p.yaw_rad, north)) < 1e-8 &&
                cmd.delta_yaw_rad == 0, "retreat changed heading");
        retreat += cmd.length_m;
      } else {
        require(std::abs(retreat - 18.) < 1e-8 && std::abs(p.y_m - turned.y_m) < 1e-8 &&
                d.local.gear_out == Gear::Reverse, "turn outside selected bay");
        rotation += std::abs(cmd.delta_yaw_rad);
      }
    }
    p = d.local.end;
    gear = d.local.gear_out;
  }
  require(reached, "turnaround did not finish");

  // Repeat the same first move, then obstruct the next 2 m. The vehicle
  // remains legal and exactly attached to the middle hub.
  Navigator interrupted(car, exit_pose, cfg);
  interrupted.request_turnaround();
  const auto first = interrupted.update(map, view, blind, Gear::Forward);
  ::report("before_wall", first);
  require(checked(first, map, blind, Gear::Forward).action == Action::Reverse &&
          same(first.local.end, roads.hubs()[middle].pose(2)), "unexpected first retreat");
  p = first.local.end;
  gear = first.local.gear_out;
  const auto wall = map.at(40, 0);
  require(wall.cell.hard_obstacle && tiles.apply({{{74, 100}, wall}}), "wall not installed");
  const auto changes = tiles.consume();
  const auto& closed = changes.snapshot;
  require(check_pose(closed, car, p).ok(), "wall hit the current pose");
  const auto blocked = evaluate_motion(closed, car, p, {{Action::Reverse, 2, 0}}, gear);
  require(blocked.sweep_failure == SweepFailure::HardObstacle, "withdrawn action still legal");
  repair.invalidate(changes);
  const auto stop = interrupted.update(closed, repair.view(), p, gear);
  ::report("wall_stop", stop);
  stopped(stop, closed);
  require(stop.reason == "route_blocked", "stale retreat was not revoked immediately");
  require(repair.repair().blocked == 1, "retreat not disabled");
  interrupted.request_turnaround();
  const auto retry = interrupted.update(closed, repair.view(), p, gear);
  ::report("wall_retry", retry);
  stopped(retry, closed);
  require(retry.reason == "no_turnaround", "retry should find no reachable bay");
}

inline void backoff() {
  auto tiles = valley(97);
  const auto map = tiles.consume().snapshot;
  Roadmap roads;
  const auto a = node(roads, map, {14.9, 6.1, north}, true);
  const auto b = node(roads, map, {14.9, 18.1, north});
  link(roads, map, a, b);
  link(roads, map, b, a);
  const auto view = RepairGraph(roads, map, car).view();
  require(view.frontiers.size() == 1 && view.frontiers.count(b), "expected one frontier");
  const auto p = roads.hubs()[a].pose(2), target = roads.hubs()[b].pose(2);
  NavigationConfig cfg;
  cfg.frontier.route.radius_m = 0;
  Navigator n(car, blind, cfg);
  // The caller reports a stall twice. Neither command was executed.
  for (int i = 0; i < 6; ++i) {
    const auto d = n.update(map, view, p, Gear::None);
    ::report(i < 2 ? "stall" : i < 5 ? "cooldown" : "restart", d);
    if (i >= 2 && i < 5) {
      stopped(d, map);
      require(!d.frontier && d.reason == "cooldown", "excluded frontier retained");
      continue;
    }
    require(d.frontier && same(*d.frontier, target) &&
            checked(d, map, p, Gear::None).action == Action::Forward, "frontier restart failed");
    if (i < 2) n.report_failure(map.index(d.frontier->x_m, d.frontier->y_m));
  }
}

inline void exercise() {
  turnaround();
  backoff();
}

}  // namespace recovery_cases
