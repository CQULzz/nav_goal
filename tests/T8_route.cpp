#include "nav_goal/route.hpp"
#include "nav_goal/sparsify.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
using namespace nav_goal;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

const Vehicle car{2, 1.2, 2.5, true};
constexpr double north = kPi / 2;
constexpr double infinity = std::numeric_limits<double>::infinity();
bool near(double a, double b) { return std::abs(a - b) < 1e-8; }
bool same(const Pose& p, const Pose& q) {
  return std::hypot(p.x_m - q.x_m, p.y_m - q.y_m) <= 1e-8 &&
         std::abs(shortest_yaw_delta(p.yaw_rad, q.yaw_rad)) <= 1e-9;
}

void compare(const MotionCost& a, const MotionCost& b) {
  CHECK(near(a.travel, b.travel) && near(a.terrain, b.terrain));
  CHECK(near(a.pivot, b.pivot) && near(a.gear_change, b.gear_change));
  CHECK(a.switches == b.switches);
}

std::vector<MotionPrimitive> commands(const MotionResult& edge) {
  std::vector<MotionPrimitive> cmds;
  for (const auto& seg : edge.segments) cmds.push_back(seg.primitive);
  return cmds;
}

// Verify the public trace against both T2 and T3. Also submit the flattened
// commands in one call so a caller never has to reset pose or gear at a hub.
MotionCost audit(const TerrainMap& map, const Vehicle& vehicle, const Roadmap& graph,
                 const RouteResult& r, Pose start, Pose goal, const MotionConfig& cfg) {
  CHECK(r.ok() && r.failure == RouteFailure::None);
  CHECK(check_pose(map, vehicle, start, cfg.footprint).ok());
  Pose p = start;
  Gear gear = r.gear_in;
  double cost = 0;
  std::size_t count = 0;
  for (const auto& leg : r.legs) {
    const auto& m = leg.motion;
    CHECK(m.ok() && m.gear_in == gear && !m.segments.empty());
    if (leg.edge_index) {
      const auto& e = graph.edges().at(*leg.edge_index);
      CHECK(leg.from == e.from && leg.to == e.to);
      CHECK(same(p, graph.hubs()[e.from].pose(e.departure)));
      CHECK(same(m.end, graph.hubs()[e.to].pose(e.arrival)));
    } else if (leg.from && leg.to) {
      CHECK(leg.from == leg.to && m.segments.size() == 1);
      CHECK(m.segments[0].primitive.action == Action::Pivot && m.gear_out == gear);
      CHECK(near(std::abs(m.segments[0].primitive.delta_yaw_rad), kPi / 4));
    }
    const auto checked = evaluate_motion(map, vehicle, p, commands(m), gear, cfg, m.end);
    CHECK(checked.ok() && checked.gear_out == m.gear_out);
    CHECK(!m.affected_cells.empty() && checked.affected_cells == m.affected_cells);
    CHECK(checked.samples_checked == m.samples_checked);
    compare(m.cost, checked.cost);
    for (std::size_t i = 0; i < m.segments.size(); ++i) {
      const auto& seg = m.segments[i];
      const auto& ref = checked.segments.at(i);
      CHECK(check_trajectory(map, vehicle, seg.samples, cfg.footprint).ok());
      CHECK(seg.samples.size() == ref.samples.size());
      for (std::size_t j = 0; j < seg.samples.size(); ++j) CHECK(same(seg.samples[j], ref.samples[j]));
      compare(seg.cost, ref.cost);
      ++count;
    }
    p = checked.end;
    gear = checked.gear_out;
    cost += checked.cost.total();
  }
  const auto flat = evaluate_motion(map, vehicle, start, r.commands(), r.gear_in, cfg, goal);
  CHECK(flat.ok() && flat.segments.size() == count && near(cost, flat.cost.total()));
  CHECK(gear == r.gear_out && gear == flat.gear_out && near(cost, r.cost));
  CHECK(same(p, goal) && same(p, r.end) && same(flat.end, r.end));
  return flat.cost;
}

RouteResult run(const char* name, const TerrainMap& map, const Vehicle& vehicle,
                const Roadmap& graph, Pose start, Pose goal, const RouteConfig& cfg,
                Gear incoming = Gear::None, RouteFailure failure = RouteFailure::None,
                Verdict verdict = Verdict::Feasible, std::optional<double> reference = {}) {
  const auto r = search_route(map, graph, vehicle, start, goal, incoming, cfg);
  std::cout << name << ',' << graph.hubs().size() << ',' << graph.edges().size() << ','
            << start.x_m << ',' << start.y_m << ',' << start.yaw_rad << ','
            << goal.x_m << ',' << goal.y_m << ',' << goal.yaw_rad << ','
            << int(incoming) << ',' << int(r.gear_out) << ',' << verdict_name(r.verdict) << ','
            << r.reason() << ',' << r.start_links << ',' << r.goal_links << ',' << r.direct_links
            << ',' << r.expanded << ',' << r.legs.size() << ',' << r.commands().size() << ',';
  if (reference) std::cout << *reference;
  else std::cout << "na";
  CHECK(r.failure == failure && r.verdict == verdict && r.gear_in == incoming);
  if (r.ok()) {
    const auto c = audit(map, vehicle, graph, r, start, goal, cfg.motion);
    CHECK(std::isfinite(r.graph_cost));
    if (reference) CHECK(near(r.graph_cost, *reference) && near(r.cost, *reference));
    std::cout << ',' << r.graph_cost << ',' << r.cost << ',' << c.travel << ',' << c.terrain
              << ',' << c.pivot << ',' << c.switches << ',' << c.gear_change << ",1,";
    std::size_t samples = 0;
    if (r.legs.empty()) std::cout << "empty";
    for (const auto& leg : r.legs) {
      for (const auto& seg : leg.motion.segments) {
        const auto& cmd = seg.primitive;
        samples += seg.samples.size();
        if (cmd.action == Action::Pivot) std::cout << (cmd.delta_yaw_rad > 0 ? '+' : '-');
        else std::cout << (cmd.action == Action::Forward ? 'F' : 'R');
      }
    }
    std::cout << ',' << samples << '\n';
  } else {
    CHECK(r.legs.empty() && r.commands().empty() && r.gear_out == incoming);
    CHECK(r.cost == infinity && r.graph_cost == infinity);
    std::cout << ",na,na,na,na,na,na,na,0,na,0\n";
  }
  return r;
}

MotionPrimitive forward(double d) { return {Action::Forward, d, 0}; }
MotionPrimitive reverse(double d) { return {Action::Reverse, d, 0}; }
MotionPrimitive turn(double angle) { return {Action::Pivot, 0, angle}; }
MotionPrimitive arc(double angle) { return {Action::Forward, 2.5 * std::abs(angle), angle}; }

struct Fixture {
  const SceneMap map;
  Vehicle vehicle;
  Roadmap graph{4};
  RouteConfig cfg;

  explicit Fixture(const Scene& scene, Vehicle v = car) : map(scene), vehicle(v) {
    cfg.radius_m = 0;
    cfg.motion.switch_cost = graph.switch_cost();
    cfg.motion.terrain_weight = 0;
  }

  HubId node(int i, int j, std::size_t h = 0) {
    Seed seed;
    seed.cell = {i, j};
    seed.pose = {(i + .5) / 5, (j + .5) / 5, h * kPi / 4};
    auto site = build_rotations(map, vehicle, seed.pose.x_m, seed.pose.y_m, cfg.motion);
    for (const auto& component : site.graph.components())
      if (component.mask & (1u << h)) seed.component = component.mask;
    CHECK(seed.component);
    return graph.add_hub({seed, std::move(site), 11});
  }

  void road(HubId u, HubId v, std::size_t a, std::size_t b, std::vector<MotionPrimitive> cmds) {
    auto m = evaluate_motion(map, vehicle, graph.hubs()[u].pose(a), cmds, Gear::None, cfg.motion,
                             graph.hubs()[v].pose(b));
    CHECK(m.ok());
    graph.add_edge({u, v, a, b, std::move(m), 11});
  }
};

// Enumerate the full finite graph for exact attachments. Use original
// directed 45-degree arcs, not the SCC distance table. Reprice each road
// with T3 for all three incoming gears, independently of DirectedEdge::cost.
double enumerate(const Fixture& f, HubId s, std::size_t a, HubId t, std::size_t b, Gear incoming) {
  struct Arc { std::size_t from, to; double weight; };
  std::vector<Arc> arcs;
  const auto key = [](HubId id, std::size_t h, Gear gear) {
    return (id * kHeadings + h) * 3 + static_cast<std::size_t>(gear);
  };
  const auto& hubs = f.graph.hubs();
  const auto gears = {Gear::None, Gear::Forward, Gear::Reverse};
  for (const auto gear : gears) {
    for (HubId i = 0; i < hubs.size(); ++i) {
      const auto& hub = hubs[i];
      for (const auto& turn : hub.site.graph.arcs()) {
        if ((hub.seed.component & (1u << turn.from)) && (hub.seed.component & (1u << turn.to)))
          arcs.push_back({key(i, turn.from, gear), key(i, turn.to, gear),
                          f.cfg.motion.pivot_cost_per_rad * kPi / 4});
      }
    }
    for (const auto& e : f.graph.edges()) {
      const auto m = evaluate_motion(f.map, f.vehicle, hubs[e.from].pose(e.departure),
                                     commands(e.motion), gear, f.cfg.motion, hubs[e.to].pose(e.arrival));
      CHECK(m.ok());
      arcs.push_back({key(e.from, e.departure, gear), key(e.to, e.arrival, m.gear_out), m.cost.total()});
    }
  }
  // Bellman-Ford over all explicit arcs, including zero-cost cycles.
  std::vector<double> d(hubs.size() * kHeadings * 3, infinity);
  d[key(s, a, incoming)] = 0;
  for (std::size_t pass = 1; pass < d.size(); ++pass) {
    bool changed = false;
    for (const auto& e : arcs) {
      if (d[e.from] + e.weight < d[e.to]) {
        d[e.to] = d[e.from] + e.weight;
        changed = true;
      }
    }
    if (!changed) break;
  }
  double best = infinity;
  for (const auto gear : gears) best = std::min(best, d[key(t, b, gear)]);
  return best;
}

RouteResult exact(const char* name, const Fixture& f, std::size_t a, std::size_t b, Gear gear,
                  double expected) {
  const double optimum = enumerate(f, 0, a, 2, b, gear);
  CHECK(near(optimum, expected));
  return run(name, f.map, f.vehicle, f.graph, f.graph.hubs()[0].pose(a), f.graph.hubs()[2].pose(b),
             f.cfg, gear, RouteFailure::None, Verdict::Feasible, optimum);
}

void counterexamples(const Scene& a) {
  // A right-left S and a forward semicircle end at the same junction as
  // the 5 m straight, facing west. The straight needs an expensive U-turn.
  Fixture yaw(a);
  yaw.cfg.motion.pivot_cost_per_rad = 4;
  yaw.node(25, 50);
  yaw.node(50, 50);
  yaw.node(15, 50);
  yaw.road(0, 1, 0, 0, {forward(5)});
  yaw.road(1, 2, 4, 4, {forward(7)});
  const auto cheap = exact("cheap_only", yaw, 0, 4, Gear::None, 12 + 4 * kPi);
  CHECK(cheap.legs.size() == 6);
  yaw.road(0, 1, 0, 4, {arc(-north), arc(north), arc(kPi)});
  const auto better = exact("arrival_heading", yaw, 0, 4, Gear::None, 5 * kPi + 7);
  CHECK(better.legs.size() == 2 && better.legs[0].edge_index == 2);
  CHECK(better.legs[0].motion.cost.total() > cheap.legs[0].motion.cost.total());
  CHECK(better.cost < cheap.cost);

  Fixture gears(a);
  gears.cfg.motion.pivot_cost_per_rad = .5;
  gears.cfg.motion.reverse_factor = 1;
  gears.node(25, 50);
  gears.node(50, 50);
  gears.node(15, 50);
  gears.road(0, 1, 0, 0, {forward(5)});
  gears.road(0, 1, 0, 0, {turn(kPi), reverse(5), turn(-kPi)});
  gears.road(1, 2, 0, 0, {reverse(7)});
  const auto back = exact("arrival_gear", gears, 0, 0, Gear::None, 12 + kPi);
  CHECK(back.legs.at(0).edge_index == 1 && back.gear_out == Gear::Reverse);
  const auto drive = exact("incoming_forward", gears, 0, 0, Gear::Forward, 16);
  CHECK(drive.legs.at(0).edge_index == 0 && drive.legs.at(1).motion.cost.switches == 1);

  Fixture shifts(a);
  shifts.node(25, 50);
  shifts.node(50, 50);
  shifts.node(50, 30);
  shifts.road(0, 1, 0, 0, {forward(5)});
  shifts.road(1, 2, 2, 2, {reverse(4)});
  const auto r = exact("turn_and_shift", shifts, 7, 3, Gear::Reverse, 21 + kPi);
  CHECK(r.legs.size() == 6);
  for (std::size_t i = 0; i < r.legs.size(); ++i) {
    const auto& m = r.legs[i].motion;
    const auto& c = m.cost;
    if (i == 1 || i == 4) {
      CHECK(c.switches == 1 && near(c.gear_change, 4) && near(c.pivot, 0));
      CHECK(near(c.travel, i == 1 ? 5 : 8));
    } else {
      CHECK(!c.switches && near(c.pivot, kPi / 4) && near(c.travel, 0));
      CHECK(m.gear_in == (i == 0 || i == 5 ? Gear::Reverse : Gear::Forward));
    }
  }
}

// Compare values rather than just graph sizes after alternating successful
// queries, disconnections and timeouts on the same graph.
void unchanged(const Roadmap& before, const Roadmap& after) {
  CHECK(before.hubs().size() == after.hubs().size() && before.edges().size() == after.edges().size());
  for (HubId id = 0; id < before.hubs().size(); ++id) {
    const auto& a = before.hubs()[id];
    const auto& b = after.hubs()[id];
    CHECK(before.outgoing(id) == after.outgoing(id) && a.version == b.version);
    CHECK(a.seed.cell == b.seed.cell && a.seed.component == b.seed.component);
    CHECK(a.seed.roles == b.seed.roles && a.seed.reasons == b.seed.reasons && same(a.seed.pose, b.seed.pose));
    CHECK(a.site.affected_cells == b.site.affected_cells);
    for (std::size_t i = 0; i < kHeadings; ++i)
      for (std::size_t j = 0; j < kHeadings; ++j)
        CHECK(a.site.graph.cost(i, j) == b.site.graph.cost(i, j));
  }
  for (std::size_t k = 0; k < before.edges().size(); ++k) {
    const auto& a = before.edges()[k];
    const auto& b = after.edges()[k];
    CHECK(a.from == b.from && a.to == b.to && a.departure == b.departure && a.arrival == b.arrival);
    CHECK(a.checked_version == b.checked_version && a.motion.gear_out == b.motion.gear_out);
    CHECK(a.motion.affected_cells == b.motion.affected_cells && a.motion.cost.total() == b.motion.cost.total());
    CHECK(a.motion.segments.size() == b.motion.segments.size());
    for (std::size_t i = 0; i < a.motion.segments.size(); ++i) {
      const auto& p = a.motion.segments[i];
      const auto& q = b.motion.segments[i];
      CHECK(p.primitive.action == q.primitive.action && p.primitive.length_m == q.primitive.length_m);
      CHECK(p.primitive.delta_yaw_rad == q.primitive.delta_yaw_rad && p.samples.size() == q.samples.size());
      for (std::size_t n = 0; n < p.samples.size(); ++n) CHECK(same(p.samples[n], q.samples[n]));
    }
  }
}

struct AlteredMap final : TerrainMap {
  explicit AlteredMap(const Scene& scene, bool wall) : base(scene), wall(wall) {}
  const Scene& base;
  bool wall;
  double resolution_m() const override { return .2; }
  int cells_per_meter() const override { return 5; }
  TerrainQuery at(int i, int j) const override {
    if (!wall && j == 63) return {};
    auto q = base.at(i, j);
    if (wall && i == 45) {
      q.status = TerrainStatus::HardObstacle;
      q.cell.hard_obstacle = true;
    }
    return q;
  }
};

void attachments(const Scene& a) {
  // Each semicircle has a cheaper forward option. Both reverse alternatives
  // save a 4-unit shift on opposite ends of the one stored reverse road.
  const Vehicle fixed;
  Fixture f(a, fixed);
  f.cfg.radius_m = 5;
  f.cfg.motion.reverse_factor = 1.2;
  f.node(25, 75, 4);
  f.node(65, 75, 4);
  f.road(0, 1, 4, 4, {reverse(8)});
  const auto& g = f.graph;
  const auto before = g;
  const Pose start{5.1, 10.1, 0}, goal{13.1, 10.1, 0};
  const auto u = g.hubs()[0].pose(4), v = g.hubs()[1].pose(4);
  const auto r = run("two_semicircles", f.map, fixed, g, start, goal, f.cfg);
  CHECK(r.start_links == 2 && r.goal_links == 2 && r.direct_links == 0);
  CHECK(near(r.cost, 1.2 * (8 + 5 * kPi)) && r.legs.size() == 3);
  CHECK(!r.legs[0].from && r.legs[0].to == 0 && r.legs[1].edge_index == 0);
  CHECK(r.legs[2].from == 1 && !r.legs[2].to);
  for (auto cmd : r.commands()) CHECK(cmd.action == Action::Reverse);

  const auto missing_start = run("start_tight", f.map, fixed, g, {5.1, 11.1, 0}, v, f.cfg,
                                 Gear::None, RouteFailure::StartDisconnected, Verdict::Blocked);
  CHECK(!missing_start.start_links && missing_start.goal_links == 1);
  const auto missing_goal = run("goal_tight", f.map, fixed, g, u, {13.1, 11.1, 0}, f.cfg,
                                Gear::None, RouteFailure::GoalDisconnected, Verdict::Blocked);
  CHECK(!missing_goal.goal_links && missing_goal.start_links == 1);
  const auto no = run("reverse_only", f.map, fixed, g, v, u, f.cfg, Gear::None,
                      RouteFailure::NoPath, Verdict::Blocked);
  CHECK(no.start_links == 1 && no.goal_links == 1 && no.expanded == 1);
  auto cfg = f.cfg;
  cfg.max_expansions = 1;
  const auto limit = run("expansion_limit", f.map, fixed, g, start, goal, cfg, Gear::None,
                         RouteFailure::ExpansionLimit, Verdict::Timeout);
  CHECK(limit.expanded == 1);
  cfg = f.cfg;
  cfg.motion.footprint.max_samples = 30;
  run("link_limit", f.map, fixed, g, start, v, cfg, Gear::None,
      RouteFailure::SampleLimit, Verdict::Timeout);
  run("road_limit", f.map, fixed, g, u, v, cfg, Gear::Reverse,
      RouteFailure::SampleLimit, Verdict::Timeout);
  run("link_unknown", AlteredMap(a, false), fixed, g, start, v, f.cfg, Gear::None,
      RouteFailure::UnknownTerrain, Verdict::Unknown);
  run("stale_road", AlteredMap(a, true), fixed, g, u, v, f.cfg, Gear::Forward,
      RouteFailure::ReplayMismatch, Verdict::Invalid);
  cfg = f.cfg;
  cfg.motion.reverse_factor = 2;
  run("changed_price", f.map, fixed, g, u, v, cfg, Gear::None,
      RouteFailure::ReplayMismatch, Verdict::Invalid);
  cfg.motion.switch_cost = 1;
  run("invalid_config", f.map, fixed, g, u, v, cfg, Gear::None,
      RouteFailure::InvalidInput, Verdict::Invalid);
  const Pose bad{.1, 15.1, kPi};
  run("start_wall", f.map, fixed, g, bad, v, f.cfg, Gear::None,
      RouteFailure::StartRejected, Verdict::Blocked);
  run("goal_wall", f.map, fixed, g, u, bad, f.cfg, Gear::None,
      RouteFailure::GoalRejected, Verdict::Blocked);
  const auto repeat = run("repeat", f.map, fixed, g, start, goal, f.cfg);
  CHECK(repeat.cost == r.cost && repeat.expanded == r.expanded && repeat.legs.size() == r.legs.size());
  unchanged(before, g);
}

void queries(const Scene& a) {
  const SceneMap map(a);
  const Roadmap empty;
  RouteConfig cfg;
  cfg.max_expansions = 0;
  const Pose start{4.25, 8.87, .27};
  const Pose goal{start.x_m + 1.15 * std::cos(.27), start.y_m + 1.15 * std::sin(.27), .27};
  const auto direct = run("off_grid", map, car, empty, start, goal, cfg, Gear::Reverse);
  CHECK(direct.expanded == 0 && direct.direct_links && direct.legs.size() == 1);
  CHECK(near(direct.cost, 1.15 / .9 + 1) && direct.gear_out == Gear::Forward);
  const auto zero = run("identity", map, car, empty, start,
                        {start.x_m, start.y_m, start.yaw_rad + 2 * kPi}, cfg, Gear::Reverse);
  CHECK(zero.legs.empty() && zero.cost == 0 && zero.gear_out == Gear::Reverse);

  // A verified direct link is an upper bound. It can lose to a stored curve.
  Fixture f(a);
  f.cfg.radius_m = 5;
  f.cfg.motion.pivot_cost_per_rad = 4;
  f.node(25, 50);
  f.node(50, 50);
  f.road(0, 1, 0, 4, {arc(-north), arc(north), arc(kPi)});
  const auto u = f.graph.hubs()[0].pose(0), v = f.graph.hubs()[1].pose(4);
  const auto first = connect_local(map, car, u, v, Gear::None, f.cfg.motion);
  CHECK(first.ok() && near(first.cost.total(), 5 + 4 * kPi));
  const auto best = run("direct_beaten", map, car, f.graph, u, v, f.cfg);
  CHECK(best.direct_links && near(best.cost, 5 * kPi) && best.legs.at(0).edge_index == 0);
  f.cfg.max_expansions = 0;
  const auto limit = run("unsettled_direct", map, car, f.graph, u, v, f.cfg, Gear::None,
                         RouteFailure::ExpansionLimit, Verdict::Timeout);
  CHECK(limit.direct_links && limit.expanded == 0);
}

void boundary() {
  // A sub-tolerance displacement puts the next midpoint just west of x=5.8.
  // Execution must not jump to the hub. The graph still has fixed prices.
  const Scene noisy(SceneId::ANoisy, 42);
  Fixture f(noisy);
  f.cfg.motion.terrain_weight = 1;
  f.cfg.motion.footprint.max_translation_step_m = .025;
  f.node(25, 50);
  f.node(28, 50);
  f.node(29, 50);
  f.road(0, 1, 0, 0, {forward(.6 - 1e-10)});
  f.road(1, 2, 0, 0, {forward(.2)});
  const auto& hubs = f.graph.hubs();
  const auto r = run("boundary", f.map, car, f.graph, hubs[0].pose(0), hubs[2].pose(0), f.cfg);
  CHECK(r.legs.size() == 2 && near(r.graph_cost, enumerate(f, 0, 0, 2, 0, Gear::None)));
  CHECK(!near(r.graph_cost, r.cost));
  CHECK(r.legs[0].motion.end.x_m == r.legs[1].motion.segments.at(0).samples.front().x_m);
  CHECK(r.end.x_m < hubs[2].pose(0).x_m);
}

void slope() {
  const Scene b(SceneId::B);
  Fixture f(b);
  f.cfg.radius_m = 2;
  f.cfg.motion.terrain_weight = 1;
  f.node(75, 75);
  const Pose west{13.1, 15.1, 0}, east{17.1, 15.1, 0};
  const auto down = run("B_east", f.map, car, f.graph, west, east, f.cfg);
  CHECK(down.legs.size() == 2 && near(down.cost, 4 / .75));
  run("B_west_start", f.map, car, f.graph, east, f.graph.hubs()[0].pose(0), f.cfg,
      Gear::None, RouteFailure::StartDisconnected, Verdict::Blocked);
  run("B_west_goal", f.map, car, f.graph, f.graph.hubs()[0].pose(0), west, f.cfg,
      Gear::None, RouteFailure::GoalDisconnected, Verdict::Blocked);
}

void valley() {
  const Scene c(SceneId::C);
  Fixture split(c);
  split.node(74, 90, 2);
  split.node(74, 90, 6);
  const auto& hubs = split.graph.hubs();
  CHECK(hubs[0].seed.component == 0x04 && hubs[1].seed.component == 0x40);
  const auto n = hubs[0].pose(2), s = hubs[1].pose(6);
  const auto missing = run("C_split", split.map, car, split.graph, n, s, split.cfg,
                           Gear::None, RouteFailure::NoPath, Verdict::Blocked);
  CHECK(missing.start_links == 1 && missing.goal_links == 1 && !missing.direct_links);

  const auto built = build_sparse(c, car);
  const auto& g = built.graph;
  const auto before = g;
  const auto around = run("C_via_bay", split.map, car, g, n, s, {});
  CHECK(!around.direct_links && around.legs.size() > 2);
  double angle = 0;
  for (const auto& leg : around.legs) {
    for (const auto& seg : leg.motion.segments) {
      if (seg.primitive.action == Action::Pivot) {
        CHECK(seg.samples.front().y_m < 10);
        angle += std::abs(seg.primitive.delta_yaw_rad);
      } else {
        CHECK(seg.primitive.action == Action::Reverse);
        CHECK(seg.primitive.delta_yaw_rad == 0);
      }
    }
  }
  CHECK(near(angle, kPi) && around.gear_out == Gear::Reverse);
  const Pose blind{14.9, 24.1, north}, exit{14.9, 4.1, -north};
  const auto retreat = run("C_endpoints", split.map, car, g, blind, exit, {});
  CHECK(retreat.commands().front().action == Action::Reverse);
  CHECK(retreat.commands().back().action == Action::Forward);
  CHECK(retreat.gear_out == Gear::Forward && !retreat.direct_links);
  const auto repeat = run("C_repeat", split.map, car, g, n, s, {});
  CHECK(around.cost == repeat.cost && around.expanded == repeat.expanded);
  unchanged(before, g);
}

}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(9)
              << "case,hubs,edges,start_x,start_y,start_yaw,goal_x,goal_y,goal_yaw,gear_in,gear_out,"
                 "verdict,reason,start_links,goal_links,direct_links,expanded,legs,commands,"
                 "enumerated,graph_cost,replay_cost,travel,terrain,pivot,switches,shift_cost,audited,actions,samples\n";
    const Scene a(SceneId::A);
    counterexamples(a);
    attachments(a);
    queries(a);
    boundary();
    slope();
    valley();
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
