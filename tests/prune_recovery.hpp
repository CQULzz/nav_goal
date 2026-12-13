#pragma once

#include "nav_goal/prune.hpp"
#include "nav_goal/repair.hpp"

#include <stdexcept>
#include <utility>
#include <vector>

namespace prune_recovery {
using namespace nav_goal;

inline void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

inline Roadmap initial(const MapSnapshot& map, const Vehicle& car) {
  Roadmap g;
  for (CellIndex cell : {CellIndex{10, 15}, CellIndex{30, 15}, CellIndex{50, 15}, CellIndex{30, 35}}) {
    Seed seed;
    seed.cell = cell;
    seed.pose = {(cell.i + .5) / 5, (cell.j + .5) / 5, 0};
    seed.component = 0xff;
    auto turns = build_rotations(map, car, seed.pose.x_m, seed.pose.y_m);
    g.add_hub({seed, std::move(turns), map.version()});
  }
  const auto add = [&](HubId from, HubId to, std::size_t heading, double length) {
    const auto a = g.hubs()[from].pose(heading), b = g.hubs()[to].pose(heading);
    auto m = evaluate_motion(map, car, a, {{Action::Forward, length, 0}}, Gear::None, {}, b);
    require(m.ok(), "invalid retreat fixture");
    g.add_edge({from, to, heading, heading, std::move(m), map.version()});
  };
  add(0, 1, 0, 4);
  add(1, 2, 0, 4);
  add(0, 2, 0, 8);
  add(1, 3, 2, 4);  // Stable retreat handle 3, from B to D.
  return g;
}

inline void protect(const RepairView& view) {
  PrunePolicy policy;
  policy.history = {0, 1, 2, 3};
  policy.retreat_edges = {3};
  const auto result = prune_history(view, policy, {{ObjectKind::Site, 1}});
  require(result.decisions.at(0).reason == PruneReason::Retreat, "lost retreat endpoint protection");
  require(result.view.sites == view.sites && result.view.edges == view.edges,
          "rejection changed the live graph");
}

inline void exercise() {
  TileMap map;
  TerrainQuery clear;
  clear.status = TerrainStatus::Known;
  clear.source = TerrainSource::Synthetic;
  clear.cell.visit = Visit::Visited;
  clear.cell.score.fill(.9);
  clear.cell.precision.fill(100);
  clear.pivot_allowed = true;
  std::vector<CellUpdate> cells;
  for (int i = 0; i < 64; ++i)
    for (int j = 0; j < 48; ++j) cells.push_back({{i, j}, clear});
  require(map.apply(cells), "empty retreat map");
  const auto base = map.consume().snapshot;
  const Vehicle car{2, 1.2, 2.5, true};
  RepairGraph graph(initial(base, car), base, car);
  const auto active = graph.view();
  require(active.frontiers.empty() && active.edges.size() == 4, "incomplete initial graph");
  protect(active);

  const CellIndex cell{30, 25};
  auto wall = clear;
  wall.status = TerrainStatus::HardObstacle;
  wall.cell.hard_obstacle = true;
  require(map.apply({{cell, wall}}), "wall not installed");
  graph.invalidate(map.consume());
  require(graph.repair().blocked == 1, "wall should block only B to D");
  const auto blocked = graph.view();
  require(blocked.sites == active.sites && blocked.edges == std::vector<std::size_t>{0, 1, 2},
          "unexpected roads after retreat obstruction");
  protect(blocked);

  // Without the retreat reservation, A to C bypasses B at identical cost.
  // Pruning the displayed subset must not retire the underlying T12 handle.
  PrunePolicy policy;
  policy.history = {0, 1, 2, 3};
  const auto pruned = prune_history(blocked, policy, {{ObjectKind::Site, 1}});
  require(pruned.decisions.at(0).reason == PruneReason::Removed &&
          pruned.view.sites == std::vector<std::size_t>{0, 2, 3} &&
          pruned.view.edges == std::vector<std::size_t>{2}, "redundant B was not removed");
  const ObjectId retreat{ObjectKind::Edge, 3};
  require(graph.index().consistent() && graph.index().affected(tile_address(cell).key).count(retreat),
          "failed retreat missing from the reverse index");

  require(map.apply({{cell, clear}}), "wall not cleared");
  graph.invalidate(map.consume());
  require(graph.repair().blocked == 0 && graph.pending() == 0, "retreat repair incomplete");
  const auto restored = graph.view();
  require(restored.sites == active.sites && restored.edges == active.edges &&
          restored.version == map.snapshot().version(), "recovery changed stable handles");
  const auto& edge = restored.graph.edges().at(3);
  require(edge.checked_version == restored.version && edge.motion.ok() &&
          restored.sites.at(edge.from) == 1 && restored.sites.at(edge.to) == 3 &&
          graph.index().consistent() && graph.index().affected(tile_address(cell).key).count(retreat),
          "invalid rebuilt B to D");
  protect(restored);
}
}  // namespace prune_recovery

inline void check_prune_recovery() {
  prune_recovery::exercise();
}
