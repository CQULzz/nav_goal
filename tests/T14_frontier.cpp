#include "nav_goal/frontier.hpp"
#include "occlusion_cases.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
using namespace nav_goal;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

const Vehicle car{2, 1.2, 2.5, true};
constexpr double step = kPi / 4;
const Pose start{7.1, 10.1, 0}, unknown{15.1, 9.9, 0};

bool near(double x, double y) { return std::abs(x - y) < 1e-8; }
bool same(Pose p, Pose q) {
  return near(p.x_m, q.x_m) && near(p.y_m, q.y_m) && near(shortest_yaw_delta(p.yaw_rad, q.yaw_rad), 0);
}

FrontierConfig config() {
  FrontierConfig cfg;
  cfg.route.radius_m = 0;  // Only exact T8 attachments in these directed fixtures.
  cfg.route.motion.terrain_weight = 0;
  cfg.headings = 1;
  cfg.distance_weight = 1.3;
  cfg.alignment_weight = .8;
  cfg.return_weight = .2;
  return cfg;
}

struct Fixture {
  MapSnapshot map;
  Roadmap g;
  MotionConfig motion;

  Fixture(MapSnapshot snapshot, const FrontierConfig& cfg)
      : map(std::move(snapshot)), g(cfg.route.motion.switch_cost), motion(cfg.route.motion) {}

  HubId node(int i, int j, std::size_t k, bool anchor = false) {
    Seed seed;
    seed.cell = {i, j};
    seed.pose = {(i + .5) / 5, (j + .5) / 5, k * step};
    if (anchor) seed.roles.insert(SeedRole::Turnaround);
    auto turns = build_rotations(map, car, seed.pose.x_m, seed.pose.y_m, motion);
    for (auto& part : turns.graph.components())
      if (part.mask & (1u << k)) seed.component = part.mask;
    CHECK(seed.component);
    return g.add_hub({seed, std::move(turns), map.version()});
  }

  void edge(HubId u, HubId v, std::size_t a, std::size_t b,
            const std::vector<MotionPrimitive>& cmds) {
    const auto p = g.hubs().at(u).pose(a), q = g.hubs().at(v).pose(b);
    auto m = evaluate_motion(map, car, p, cmds, Gear::None, motion, q);
    CHECK(m.ok());
    g.add_edge({u, v, a, b, std::move(m), map.version()});
  }

  RepairView view() const { return RepairGraph(g, map, car, motion).view(); }
};

// Two equally expensive branches have east-facing unknown probes. Only
// the upper branch can reach the turnaround site via two reverse roads.
Fixture junction(const FrontierConfig& cfg, bool openings = true, bool false_anchor = false) {
  TileMap map;
  TerrainQuery grass;
  grass.status = TerrainStatus::Known;
  grass.source = TerrainSource::Synthetic;
  grass.cell.visit = Visit::Scanned;
  grass.cell.score.fill(.9);
  grass.cell.precision.fill(100);
  grass.pivot_allowed = true;
  std::vector<CellUpdate> patch;
  for (int i = 0; i < 70; ++i) {
    for (int j = 0; j < 90; ++j) {
      if (openings && (i == 57 || i == 58) && (j == 35 || j == 65)) continue;
      auto q = grass;
      if (false_anchor && i == 50 && j == 35) q.cell.score[4] = .1;
      patch.push_back({{i, j}, q});
    }
  }
  CHECK(map.apply(patch));
  Fixture f(map.snapshot(), cfg);
  f.node(35, 50, 0, true);
  f.node(50, 65, 0);
  f.node(50, 35, 0, false_anchor);
  f.node(35, 20, 0);  // Known but isolated.
  f.node(40, 55, 1);
  for (HubId id : {1, 2}) {
    const double angle = id == 1 ? step : -step;
    f.edge(0, id, 0, 0, {{Action::Pivot, 0, angle}, {Action::Forward, 3 * std::sqrt(2.), 0},
                         {Action::Pivot, 0, -angle}});
  }
  f.edge(1, 4, 1, 1, {{Action::Reverse, 2 * std::sqrt(2.), 0}});
  f.edge(4, 0, 1, 1, {{Action::Reverse, std::sqrt(2.), 0}});
  return f;
}

void record(const char* name, const RepairView& view, const FrontierPlan& p) {
  RouteResult failed;
  failed.failure = p.goal_failure;
  for (std::size_t i = 0; i < std::max(std::size_t{1}, p.candidates.size()); ++i) {
    std::cout << name << ',' << view.version << ',' << p.reason() << ',' << failed.reason()
              << ',' << view.graph.edges().size() << ',' << p.prefix.commands().size() << ',';
    if (p.candidates.empty()) {
      for (int field = 0; field < 13; ++field) std::cout << "na,";
      std::cout << "0\n";
      continue;
    }
    const auto& c = p.candidates[i];
    std::cout << c.hub << ',' << c.pose.x_m << ',' << c.pose.y_m << ',' << c.pose.yaw_rad << ','
              << c.reachable << ',' << c.outbound << ',' << c.distance << ',' << c.alignment << ',';
    if (c.anchor) std::cout << *c.anchor;
    else std::cout << "na";
    std::cout << ',' << c.return_cost << ',' << c.risky << ',' << c.penalty << ',' << c.score << ','
              << (p.selected == i) << '\n';
  }
}

FrontierPlan run(const char* name, const MapSnapshot& map, const RepairView& view, Pose from,
                 Pose goal, const FrontierConfig& cfg, PlanKind expected,
                 const std::set<CellIndex>& excluded = {}, Gear gear = Gear::None) {
  const auto prior = view;
  auto p = plan_frontier(map, view, car, from, goal, gear, cfg, excluded);
  record(name, view, p);
  CHECK(p.kind == expected && p.selected.has_value() == (expected == PlanKind::Frontier));
  CHECK(view.sites == prior.sites && view.edges == prior.edges && view.frontiers == prior.frontiers);
  CHECK(view.graph.hubs().size() == prior.graph.hubs().size());
  CHECK(view.graph.edges().size() == prior.graph.edges().size());
  for (HubId i = 0; i < view.graph.hubs().size(); ++i)
    CHECK(view.graph.outgoing(i) == prior.graph.outgoing(i));
  for (const auto& c : p.candidates) {
    CHECK(view.frontiers.count(c.hub));
    const auto k = heading_bin(c.pose.yaw_rad);
    CHECK((cfg.headings & (1u << k)) && same(c.pose, view.graph.hubs().at(c.hub).pose(k)));
    const auto probe = map.index(c.pose.x_m + cfg.probe_m * std::cos(c.pose.yaw_rad),
                                 c.pose.y_m + cfg.probe_m * std::sin(c.pose.yaw_rad));
    CHECK(map.at(probe.i, probe.j).status == TerrainStatus::Unknown);
    if (!std::isfinite(c.score)) continue;
    const auto dx = goal.x_m - c.pose.x_m, dy = goal.y_m - c.pose.y_m;
    CHECK(c.reachable && near(c.distance, std::hypot(dx, dy)));
    CHECK(near(c.alignment, std::abs(shortest_yaw_delta(c.pose.yaw_rad, std::atan2(dy, dx)))));
    CHECK(c.risky == !c.anchor && near(c.penalty, c.risky ? cfg.penalty : 0));
    CHECK(near(c.score, c.outbound + cfg.distance_weight * c.distance +
               cfg.alignment_weight * c.alignment + (c.risky ? cfg.penalty : cfg.return_weight * c.return_cost)));
  }
  if (expected != PlanKind::Frontier && expected != PlanKind::Goal) {
    CHECK(!p.prefix.ok() && p.prefix.legs.empty() && p.prefix.commands().empty());
    return p;
  }
  const auto target = p.selected ? p.candidates.at(*p.selected).pose : goal;
  CHECK(p.prefix.ok() && !p.prefix.legs.empty() && same(p.prefix.end, target));
  if (p.selected) {
    CHECK(!same(target, goal) && near(p.candidates[*p.selected].outbound, p.prefix.cost));
    CHECK(!same(from, target));
  }
  // Recompute the exact physical prefix with no virtual suffix or extra edge.
  const auto direct = search_route(map, prior.graph, car, from, target, gear, cfg.route);
  const auto cmds = p.prefix.commands(), real = direct.commands();
  CHECK(direct.ok() && cmds.size() == real.size() && near(direct.cost, p.prefix.cost));
  for (std::size_t i = 0; i < cmds.size(); ++i) {
    CHECK(cmds[i].action == real[i].action && near(cmds[i].length_m, real[i].length_m));
    CHECK(near(cmds[i].delta_yaw_rad, real[i].delta_yaw_rad));
  }
  for (const auto& leg : p.prefix.legs) {
    if (leg.edge_index) CHECK(*leg.edge_index < prior.edges.size());
    for (auto cell : leg.motion.affected_cells)
      CHECK(map.at(cell.i, cell.j).status == TerrainStatus::Known);
  }
  const auto replay = evaluate_motion(map, car, from, cmds, gear, cfg.route.motion, target);
  CHECK(replay.ok() && replay.gear_out == p.prefix.gear_out && near(replay.cost.total(), p.prefix.cost));
  return p;
}

const FrontierCandidate& chosen(const FrontierPlan& p) {
  CHECK(p.selected);
  return p.candidates.at(*p.selected);
}

// A role alone cannot make a split, north-only valley hub a turn anchor.
void split_valley() {
  const Scene valley(SceneId::C);
  const Vehicle vehicle{2, 1.2, 2.5, true};
  TileMap tiles;
  std::vector<CellUpdate> updates;
  for (int i = 40; i < 110; ++i)
    for (int j = 0; j < 97; ++j) updates.push_back({{i, j}, valley.at(i, j)});
  tiles.apply(updates);
  auto map = tiles.consume().snapshot;
  Roadmap graph;
  for (double y : {6.1, 18.1}) {
    auto turns = build_rotations(map, vehicle, 14.9, y);
    Seed seed;
    seed.pose = {14.9, y, kPi / 2};
    seed.cell = map.index(14.9, y);
    seed.component = y == 6.1 ? 0xff : 0x04;
    seed.roles.insert(SeedRole::Turnaround);
    graph.add_hub({seed, turns, map.version()});
  }
  const auto a = graph.hubs()[0].pose(2), b = graph.hubs()[1].pose(2);
  const Pose goal{14.9, 24.1, kPi / 2};
  graph.add_edge({0, 1, 2, 2, evaluate_motion(map, vehicle, a, {{Action::Forward, 12, 0}})});
  graph.add_edge({1, 0, 2, 2, evaluate_motion(map, vehicle, b, {{Action::Reverse, 12, 0}})});
  RepairGraph repair(graph, map, vehicle);
  FrontierConfig config;
  config.route.radius_m = 0;
  config.risk = RiskPolicy::Reject;
  const auto run = [&] {
    return plan_frontier(map, repair.view(), vehicle, a, goal, Gear::None, config);
  };
  auto plan = run();
  record("valley", repair.view(), plan);
  CHECK(plan.selected && plan.candidates.size() == 1);
  const auto& selected = plan.candidates.at(*plan.selected);
  CHECK(selected.anchor == 0);
  const auto retreat = evaluate_motion(map, vehicle, b, {{Action::Reverse, 12, 0}}, Gear::Forward);
  CHECK(retreat.ok() && std::abs(selected.return_cost - retreat.cost.total() - kPi) < 1e-8);
  CHECK(repair.erase_edge(1));
  const auto blocked = run();
  record("valley_broken", repair.view(), blocked);
  CHECK(blocked.kind == PlanKind::Unsafe && blocked.prefix.commands().empty());

  // The T12 endpoint probe still sees unknown terrain behind a thin wall.
  // The intermediate known obstruction must suppress this candidate.
  const auto wall = valley.at(0, 0);
  CHECK(tiles.apply({{{74, 96}, wall}}));
  const auto changes = tiles.consume();
  map = changes.snapshot;
  repair.invalidate(changes);
  repair.repair();
  CHECK(!repair.view().frontiers.empty());
  const auto walled = run();
  record("valley_wall", repair.view(), walled);
  CHECK(walled.kind == PlanKind::NoFrontier);
}

void branches() {
  auto cfg = config();
  const auto f = junction(cfg);
  const auto v = f.view();
  CHECK((v.frontiers == std::set<HubId>{1, 2}));
  const auto both = run("two_branches", f.map, v, start, unknown, cfg, PlanKind::Frontier);
  CHECK(both.goal_failure == RouteFailure::UnknownTerrain && both.candidates.size() == 2);
  const auto& safe = chosen(both);
  const auto& risky = both.candidates.at(1 - *both.selected);
  CHECK(safe.hub == 1 && safe.anchor == 0 && !safe.risky);
  CHECK(risky.hub == 2 && risky.risky && !risky.anchor && std::isinf(risky.return_cost));
  const double drive = 3 * std::sqrt(2.);
  CHECK(near(safe.outbound, drive + 2 * step) && near(risky.outbound, safe.outbound));
  // Leave east on heading 1, shift once to reverse, travel via hub 4, turn around at 0.
  CHECK(near(safe.return_cost, step + 1 + 2 * drive + kPi));
  CHECK(safe.distance > risky.distance && safe.score < risky.score);
  cfg.penalty = 0;
  const auto cheap = run("zero_penalty", f.map, v, start, unknown, cfg, PlanKind::Frontier);
  CHECK(chosen(cheap).hub == 2 && chosen(cheap).risky);
  cfg.risk = RiskPolicy::Reject;
  const auto strict = run("strict_choice", f.map, v, start, unknown, cfg, PlanKind::Frontier);
  CHECK(chosen(strict).hub == 1);
  const std::set<CellIndex> omit_safe{{50, 65}};
  const auto refused = run("refuse_risk", f.map, v, start, unknown, cfg, PlanKind::Unsafe, omit_safe);
  CHECK(refused.candidates.size() == 1 && refused.candidates[0].risky);
  cfg = config();
  const auto sole = run("accept_risk", f.map, v, start, unknown, cfg, PlanKind::Frontier,
                        omit_safe, Gear::Reverse);
  CHECK(sole.candidates.size() == 1 && chosen(sole).risky && chosen(sole).hub == 2);
  CHECK(near(chosen(sole).outbound, 1 + drive + 2 * step));

  const auto limited = junction(cfg, true, true);
  const auto tagged = limited.view();
  CHECK(tagged.graph.hubs()[2].seed.roles.count(SeedRole::Turnaround));
  CHECK(!(tagged.graph.hubs()[2].seed.component & (1u << 4)));
  const auto false_anchor = run("no_opposite_heading", limited.map, tagged, start, unknown, cfg,
                                PlanKind::Frontier, omit_safe);
  CHECK(chosen(false_anchor).risky && !chosen(false_anchor).anchor);
  const auto isolated = v.graph.hubs()[3].pose(0);
  const auto known = run("known_isolated", f.map, v, start, isolated, cfg, PlanKind::Frontier);
  CHECK(known.goal_failure == RouteFailure::NoPath && chosen(known).hub == 1);
  const auto goal = run("real_goal", f.map, v, start, safe.pose, cfg, PlanKind::Goal);
  CHECK(goal.candidates.empty() && goal.goal_failure == RouteFailure::None);

  const auto interior = junction(cfg, false);
  const auto empty = interior.view();
  CHECK(empty.frontiers.empty());
  run("no_boundary", interior.map, empty, start, unknown, cfg, PlanKind::NoFrontier);
  const auto no_route = run("cannot_reach", f.map, v, isolated, unknown, cfg, PlanKind::Unreachable);
  CHECK(no_route.candidates.size() == 2);
  for (const auto& c : no_route.candidates) CHECK(!c.reachable);
  run("already_here", f.map, v, risky.pose, unknown, cfg, PlanKind::Unreachable, omit_safe);
  cfg.probe_m = .6;
  run("known_probe", f.map, v, start, unknown, cfg, PlanKind::NoFrontier);
  cfg = config();
  auto stale = v;
  --stale.version;
  run("stale_view", f.map, stale, start, safe.pose, cfg, PlanKind::Invalid);
}

// Two unknown-facing branches in the observed disc west of the T11 wall.
// The hidden patch lies within sensor range behind that wall. Only the
// sensor sees the two truth variants, never T8, T12 or the frontier planner.
void occluded() {
  const Pose origin{4.7, 3.3, 0}, target{6.9, 3.5, 0};
  auto cfg = config();
  cfg.headings = (1u << 3) | (1u << 5);
  const auto observe_variant = [&](double hidden) {
    const occlusion_cases::Truth truth(occlusion_cases::Layout::Wall, hidden);
    FusionMap map;
    CHECK(map.integrate(observe(truth, origin, 1, .1, {3.08, 2 * kPi})).changed);
    return map.snapshot();
  };
  const auto a = observe_variant(.2), b = observe_variant(.8);
  CHECK(occlusion_cases::compare(a, b, false) == 0);
  CHECK(a.at(30, 16).cell.hard_obstacle && a.at(34, 17).status == TerrainStatus::Unknown);
  const auto plan = [&](const char* name, const MapSnapshot& map) {
    Fixture f(map, cfg);
    f.node(23, 16, 0);
    for (const auto k : {3u, 5u}) {
      const auto to = f.node(18, k == 3 ? 23 : 9, k);
      const auto p = f.g.hubs().at(to).pose(k);
      const auto dx = p.x_m - origin.x_m, dy = p.y_m - origin.y_m;
      const auto yaw = std::atan2(dy, dx);
      f.edge(0, to, 0, k, {{Action::Pivot, 0, yaw}, {Action::Forward, std::hypot(dx, dy), 0},
                           {Action::Pivot, 0, shortest_yaw_delta(yaw, p.yaw_rad)}});
    }
    return run(name, map, f.view(), origin, target, cfg, PlanKind::Frontier);
  };
  const auto low = plan("hidden_low", a), high = plan("hidden_high", b);
  CHECK(low.candidates.size() == 2 && high.candidates.size() == 2);
  CHECK(low.selected == high.selected && same(chosen(low).pose, chosen(high).pose));
  for (std::size_t i = 0; i < low.candidates.size(); ++i) {
    const auto& x = low.candidates[i];
    const auto& y = high.candidates[i];
    CHECK(x.reachable && y.reachable && x.hub == y.hub && same(x.pose, y.pose));
    CHECK(x.score == y.score && x.outbound == y.outbound && x.risky == y.risky);
  }
  const auto x = low.prefix.commands(), y = high.prefix.commands();
  CHECK(!x.empty() && x.size() == y.size());
  for (std::size_t i = 0; i < x.size(); ++i)
    CHECK(x[i].action == y[i].action && x[i].length_m == y[i].length_m &&
          x[i].delta_yaw_rad == y[i].delta_yaw_rad);
}
}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(9)
              << "case,version,reason,goal_failure,edges,commands,hub,x,y,yaw,reachable,outbound,"
                 "distance,alignment,anchor,return_cost,risky,penalty,score,selected\n";
    branches();
    split_valley();
    occluded();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
