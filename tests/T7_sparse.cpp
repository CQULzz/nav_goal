#include "nav_goal/sparsify.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <queue>
#include <set>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

const Vehicle car{2, 1.2, 2.5, true};
constexpr double north = kPi / 2;
bool near(double a, double b) { return std::abs(a - b) < 1e-8; }

void record(const std::string& name, const CandidateReport& r, const char* source) {
  std::cout << name << ',' << source << ',' << r.revisited << ',' << r.cell.i << ',' << r.cell.j
            << ',' << unsigned(r.component) << ',' << admission_name(r.reason) << ',';
  if (r.comparison) {
    const auto& c = *r.comparison;
    std::cout << c.from << ',' << c.departure << ',' << c.entry_at_q << ',' << c.exit_at_q
              << ',' << c.arrival << ',' << c.to << ',' << c.via << ',';
    if (std::isinf(c.detour)) std::cout << "unreachable";
    else std::cout << c.detour;
  } else std::cout << "na,na,na,na,na,na,na,na";
  std::cout << ',' << r.neighbors << ',' << r.predecessors << ',' << r.successors << ','
            << r.attempts << ',' << r.truncated << ',' << r.timeouts << ',' << r.unknown << ','
            << r.expanded << ",na,na," << r.accepted() << ",na,na,na,na\n";
}

MotionPrimitive forward(double d) { return {Action::Forward, d, 0}; }
MotionPrimitive reverse(double d) { return {Action::Reverse, d, 0}; }
MotionPrimitive turn(double angle) { return {Action::Pivot, 0, angle}; }

// Manually choose the topology. Even the artificial edges are real T3
// traces. Disabling terrain surcharge gives exactly priced straight legs.
struct Fixture {
  const Scene& a;
  MotionConfig cfg;
  Roadmap graph{4};
  Hub q;

  Hub node(CellIndex cell) const {
    Seed s;
    s.cell = cell;
    s.pose = {(cell.i + .5) / 5, (cell.j + .5) / 5, 0};
    s.component = 0xff;
    return {s, build_rotations(a, car, s.pose.x_m, s.pose.y_m, cfg)};
  }

  explicit Fixture(const Scene& scene, CellIndex w = {75, 50}, CellIndex center = {50, 50})
      : a(scene), q(node(center)) {
    cfg.terrain_weight = 0;
    cfg.switch_cost = graph.switch_cost();
    graph.add_hub(node({25, 50}));
    graph.add_hub(node(w));
  }

  DirectedEdge edge(HubId from, HubId to, std::vector<MotionPrimitive> commands,
                    std::size_t departure = 0, std::size_t arrival = 0) const {
    const auto& hubs = graph.hubs();
    const auto start = (from == hubs.size() ? q : hubs.at(from)).pose(departure);
    const auto goal = (to == hubs.size() ? q : hubs.at(to)).pose(arrival);
    auto motion = evaluate_motion(a, car, start, commands, Gear::None, cfg, goal);
    CHECK(motion.ok());
    return {from, to, departure, arrival, std::move(motion)};
  }

  CandidateReport check(const std::string& name, Admission reason, double via, double old,
                        std::vector<MotionPrimitive> out = {forward(5)}, std::size_t exit = 0) const {
    const auto id = graph.hubs().size();
    const auto r = assess_candidate(graph, q, {edge(0, id, {forward(q.site.x_m - 5.1)})},
                                    {edge(id, 1, out, exit, exit)});
    CHECK(r.reason == reason && r.comparison);
    const auto& c = *r.comparison;
    CHECK(c.from == 0 && c.to == 1 && c.entry_at_q == 0 && c.exit_at_q == exit);
    CHECK(near(c.via, via) && (c.detour == old || near(c.detour, old)));
    record(name, r, "manual");
    return r;
  }
};

void check_rules(const Scene& a) {
  Fixture f(a);
  const auto in = f.edge(0, 2, {forward(5)}), out = f.edge(2, 1, {forward(5)});
  const auto lone = assess_candidate(f.graph, f.q, {}, {});
  const auto no_in = assess_candidate(f.graph, f.q, {}, {out});
  const auto no_out = assess_candidate(f.graph, f.q, {in}, {});
  CHECK(lone.reason == Admission::Uncovered && no_in.reason == Admission::Uncovered &&
        no_out.reason == Admission::Uncovered);
  record("isolated", lone, "manual");
  record("no_predecessor", no_in, "manual");
  record("no_successor", no_out, "manual");
  f.check("disconnected", Admission::Bridge, 10, std::numeric_limits<double>::infinity());
  f.graph.add_edge(f.edge(1, 0, {reverse(10)}));
  f.check("reverse_only", Admission::Bridge, 10, std::numeric_limits<double>::infinity());
  f.graph.add_edge(f.edge(0, 1, {turn(2), turn(-2), forward(10)}));
  f.check("old_14", Admission::Shortcut, 10, 14);
  f.graph.add_edge(f.edge(0, 1, {turn(1.5), turn(-1.5), forward(10)}));
  f.check("old_13", Admission::Redundant, 10, 13);
  f.graph.add_edge(f.edge(0, 1, {forward(10)}));
  f.check("old_10", Admission::Redundant, 10, 10);
  const auto limit = assess_candidate(f.graph, f.q, {in}, {out}, 1.3, 0);
  CHECK(limit.reason == Admission::Incomplete && limit.accepted() && !limit.comparison);
  CHECK(limit.expanded == 0 && limit.truncated == 1);
  record("search_limit", limit, "manual");
  f.q.seed.roles.insert(SeedRole::Portal);
  const auto anchor = assess_candidate(f.graph, f.q, {in}, {out});
  CHECK(anchor.reason == Admission::Protected && anchor.accepted());
  record("protected_redundant", anchor, "manual");

  // The first pair is redundant but a second predecessor needs a bridge.
  Fixture pairs(a);
  pairs.graph.add_hub(pairs.node({40, 50}));
  pairs.graph.add_edge(pairs.edge(0, 1, {forward(10)}));
  const auto later = assess_candidate(pairs.graph, pairs.q,
      {pairs.edge(0, 3, {forward(5)}), pairs.edge(2, 3, {forward(2)})},
      {pairs.edge(3, 1, {forward(5)})});
  CHECK(later.reason == Admission::Bridge && later.comparison && later.comparison->from == 2);
  CHECK(near(later.comparison->via, 7) && std::isinf(later.comparison->detour));
  record("second_predecessor", later, "manual");

  Fixture bypass(a);
  bypass.graph.add_hub(bypass.node({40, 50}));
  bypass.graph.add_edge(bypass.edge(0, 1, {turn(2), turn(-2), forward(10)}));
  bypass.graph.add_edge(bypass.edge(0, 2, {forward(3)}));
  bypass.graph.add_edge(bypass.edge(2, 1, {forward(7)}));
  bypass.check("shorter_two_hops", Admission::Redundant, 10, 10);

  Fixture rotate(a, {50, 75});
  rotate.graph.add_edge(rotate.edge(0, 1, {turn(1.2), turn(-1.2), forward(5), turn(north), forward(5)}, 0, 2));
  rotate.check("turn_at_q", Admission::Redundant, 10 + north, 12.4 + north, {forward(5)}, 2);

  Fixture change(a, {45, 50}, {55, 50});
  change.graph.add_edge(change.edge(0, 1, {forward(6), reverse(2)}));
  change.check("shift_at_q", Admission::Redundant, 14, 14, {reverse(2)});

  Fixture end(a);
  end.graph.add_edge(end.edge(0, 1, {forward(10), turn(north)}, 0, 2));
  end.check("old_end_turn", Admission::Shortcut, 10, 10 + kPi);
  end.graph.add_edge(end.edge(0, 1, {turn(-north), forward(10)}, 2, 0));
  end.check("old_start_turn", Admission::Shortcut, 10, 10 + kPi);

  Fixture shift(a);
  shift.graph.add_hub(shift.node({80, 50}));
  shift.graph.add_edge(shift.edge(0, 2, {forward(11)}));
  shift.graph.add_edge(shift.edge(2, 1, {reverse(1)}));
  shift.check("old_shift", Admission::Shortcut, 10, 17);

  // A more expensive reverse arrival saves the final shift. The two labels
  // have the same hub and yaw and must both remain in the search.
  Fixture gears(a);
  gears.graph.add_hub(gears.node({80, 50}));
  gears.graph.add_edge(gears.edge(0, 2, {turn(2.5 * kPi), turn(-2.5 * kPi), forward(11)}));
  gears.graph.add_edge(gears.edge(0, 2, {turn(kPi), reverse(11), turn(-kPi)}));
  gears.graph.add_edge(gears.edge(2, 1, {turn(.1), turn(-.1), reverse(1)}));
  gears.check("old_two_gears", Admission::Shortcut, 10, 24.2 + 2 * kPi);
}

bool reaches(const Roadmap& graph, HubId start, HubId end) {
  std::queue<HubId> todo;
  std::set<HubId> seen{start};
  todo.push(start);
  while (!todo.empty()) {
    const auto u = todo.front();
    todo.pop();
    if (u == end) return true;
    for (auto index : graph.outgoing(u)) {
      const auto v = graph.edges().at(index).to;
      if (seen.insert(v).second) todo.push(v);
    }
  }
  return false;
}

HubId find(const Roadmap& graph, CellIndex p, HeadingMask mask) {
  for (HubId i = 0; i < graph.hubs().size(); ++i) {
    const auto& seed = graph.hubs()[i].seed;
    if (seed.cell == p && seed.component == mask) return i;
  }
  throw std::runtime_error("missing hub " + std::to_string(p.i) + "/" + std::to_string(p.j));
}

void same_graph(const Roadmap& a, const Roadmap& b) {
  CHECK(a.hubs().size() == b.hubs().size() && a.edges().size() == b.edges().size());
  for (HubId i = 0; i < a.hubs().size(); ++i) {
    const auto& x = a.hubs()[i].seed;
    const auto& y = b.hubs()[i].seed;
    CHECK(x.cell == y.cell && x.component == y.component && x.roles == y.roles);
    CHECK(a.outgoing(i) == b.outgoing(i));
  }
  for (std::size_t i = 0; i < a.edges().size(); ++i) {
    const auto& x = a.edges()[i];
    const auto& y = b.edges()[i];
    CHECK(x.from == y.from && x.to == y.to && x.departure == y.departure && x.arrival == y.arrival);
    CHECK(x.motion.affected_cells == y.motion.affected_cells && x.motion.cost.total() == y.motion.cost.total());
    CHECK(x.motion.segments.size() == y.motion.segments.size());
    for (std::size_t j = 0; j < x.motion.segments.size(); ++j) {
      const auto& p = x.motion.segments[j].primitive;
      const auto& q = y.motion.segments[j].primitive;
      CHECK(p.action == q.action && p.length_m == q.length_m && p.delta_yaw_rad == q.delta_yaw_rad);
    }
  }
}

void verify(const std::string& name, const SparseResult& result, const TerrainMap& map,
            const SparseConfig& config) {
  const auto& graph = result.graph;
  const auto& s = result.stats;
  CHECK(s.candidates + s.revisited == result.reports.size());
  CHECK(s.accepted == graph.hubs().size());
  std::size_t id = 0, arcs = 0, attempts = 0, timeouts = 0, truncated = 0, expanded = 0;
  bool halton_started = false;
  std::set<std::pair<CellIndex, HeadingMask>> seen;
  for (const auto& r : result.reports) {
    record(name, r, r.halton ? "halton" : "seed");
    if (!r.revisited) {
      CHECK(!halton_started || r.halton);
      halton_started = r.halton;
      CHECK(seen.emplace(r.cell, r.component).second);
    } else CHECK(seen.count({r.cell, r.component}));
    CHECK(r.neighbors <= config.max_neighbors && r.expanded <= config.max_expansions);
    CHECK(r.predecessors <= r.neighbors && r.successors <= r.neighbors);
    attempts += r.attempts;
    timeouts += r.timeouts;
    truncated += r.truncated;
    expanded += r.expanded;
    if (!r.accepted()) continue;
    const auto& h = graph.hubs().at(id++);
    CHECK(h.version == config.version && !h.site.affected_cells.empty());
    CHECK(r.cell == h.seed.cell && r.component == h.seed.component);
    CHECK(h.seed.protected_anchor() == (r.reason == Admission::Protected));
    arcs += r.predecessors + r.successors;
  }
  CHECK(id == s.accepted && arcs == graph.edges().size() && attempts == s.attempts);
  CHECK(timeouts == s.timeouts && truncated == s.truncated && expanded == s.expanded);

  std::size_t segments = 0, dependencies = 0;
  for (const auto& e : graph.edges()) {
    CHECK(e.motion.ok() && e.checked_version == config.version);
    CHECK(e.motion.gear_in == Gear::None && !e.motion.affected_cells.empty());
    const auto start = graph.hubs().at(e.from).pose(e.departure);
    const auto goal = graph.hubs().at(e.to).pose(e.arrival);
    std::vector<MotionPrimitive> commands;
    for (const auto& seg : e.motion.segments) commands.push_back(seg.primitive);
    CHECK(!commands.empty());
    const auto gear = e.motion.gear_out == Gear::Reverse ? Gear::Forward : Gear::Reverse;
    const auto check = evaluate_motion(map, car, start, commands, gear, config.seeds.motion, goal);
    CHECK(check.ok() && check.gear_out == e.exit_gear(gear));
    CHECK(near(check.cost.total(), e.cost(gear, graph.switch_cost())));
    CHECK(check.affected_cells == e.motion.affected_cells);
    segments += commands.size();
    dependencies += check.affected_cells.size();
  }
  std::cout << name << ",total,na,na,na,na,na,na,na,na,na,na,na,na,na," << s.neighbors
            << ",na,na," << s.attempts << ',' << s.truncated << ',' << s.timeouts << ',' << s.unknown
            << ',' << s.expanded << ',' << s.candidates << ',' << s.revisited << ',' << s.accepted
            << ',' << arcs << ',' << segments << ',' << dependencies << ',' << s.skipped_cells << '\n';
}

void check_valley() {
  const Scene c(SceneId::C);
  SparseConfig cfg;
  cfg.version = 7;
  const auto first = build_sparse(c, car, cfg);
  const auto& g = first.graph;
  verify("C", first, SceneMap(c), cfg);
  const auto repeat = build_sparse(c, car, cfg);
  same_graph(g, repeat.graph);
  CHECK(first.stats.attempts == repeat.stats.attempts);
  auto reversed = find_seeds(c, car, cfg.seeds);
  std::reverse(reversed.begin(), reversed.end());
  const auto sorted = build_sparse(SceneMap(c), car, reversed, {{0, 0}, {150, 150}}, cfg);
  same_graph(g, sorted.graph);

  const auto n = find(g, {74, 50}, 0x04);
  const auto s = find(g, {74, 50}, 0x40);
  const auto bay = find(g, {74, 44}, 0xff);
  CHECK(g.hubs()[n].seed.roles.count(SeedRole::Portal) && g.hubs()[s].seed.roles.count(SeedRole::Portal));
  CHECK(g.hubs()[bay].seed.roles.count(SeedRole::Turnaround));
  for (auto id : {n, s, bay}) CHECK(g.hubs()[id].seed.protected_anchor());
  CHECK(reaches(g, find(g, {74, 124}, 4), n) && reaches(g, n, bay) && reaches(g, bay, s));
  CHECK(std::any_of(first.reports.begin(), first.reports.end(), [](const auto& r) {
    return r.revisited && r.reason == Admission::Bridge;
  }));
  bool retreat = false, reenter = false;
  for (const auto& edge : g.edges()) {
    CHECK(!(edge.from == n && edge.to == s) && !(edge.from == s && edge.to == n));
    if (edge.from == n && edge.to == bay)
      retreat = edge.motion.gear_out == Gear::Reverse && edge.arrival == 2;
    if (edge.from == bay && edge.to == s)
      reenter = edge.motion.gear_out == Gear::Reverse && edge.departure == 6;
  }
  CHECK(retreat && reenter && near(g.hubs()[bay].site.graph.cost(2, 6), kPi));
}

void check_slope() {
  const Scene b(SceneId::B);
  const SparseConfig cfg;
  const auto r = build_sparse(b, car, cfg);
  const auto& g = r.graph;
  verify("B", r, SceneMap(b), cfg);
  const auto west = find(g, {50, 6}, 1), east = find(g, {99, 6}, 1);
  CHECK(reaches(g, west, east) && !reaches(g, east, west));
  for (const auto& e : g.edges()) {
    const auto& p = g.hubs()[e.from].seed.pose;
    const auto& q = g.hubs()[e.to].seed.pose;
    if (p.x_m >= 10 && q.x_m < 20)
      CHECK(q.x_m >= p.x_m);
  }
}

struct Gap final : TerrainMap {
  explicit Gap(const Scene& a) : base(a) {}
  const Scene& base;
  double resolution_m() const override { return .2; }
  int cells_per_meter() const override { return 5; }
  TerrainQuery at(int i, int j) const override {
    if (i == 62 && j == 50) return {};
    return base.at(i, j);
  }
};

void check_limits(const Scene& a) {
  const CellWindow window{{0, 0}, {a.width(), a.height()}};
  const SceneMap map(a);
  const Gap gap(a);
  SparseConfig cfg;
  cfg.halton_samples = 0;
  cfg.max_heading_pairs = 1;
  Fixture f(a);
  const auto u = f.node({55, 50}).seed, v = f.node({70, 50}).seed;
  const auto normal = build_sparse(map, car, {v, u, u}, window, cfg);
  verify("one_neighbor", normal, map, cfg);
  CHECK(normal.stats.candidates == 2 && normal.stats.attempts == 2);
  CHECK(normal.reports.back().reason == Admission::Redundant);
  const auto unknown = build_sparse(gap, car, {v, u}, window, cfg);
  verify("unknown_gap", unknown, gap, cfg);
  CHECK(unknown.graph.edges().empty() && unknown.stats.unknown == 2);
  CHECK(unknown.reports.back().reason == Admission::Incomplete);
  cfg.seeds.motion.footprint.max_samples = 30;
  const auto timeout = build_sparse(map, car, {v, u}, window, cfg);
  verify("sweep_limit", timeout, map, cfg);
  CHECK(timeout.stats.timeouts == 2 && timeout.graph.edges().empty());
  CHECK(timeout.reports.back().reason == Admission::Incomplete);
  cfg.seeds.motion.footprint.max_samples = 65536;
  cfg.max_neighbors = 0;
  const auto cut = build_sparse(map, car, {v, u}, window, cfg);
  verify("neighbor_limit", cut, map, cfg);
  CHECK(cut.stats.truncated == 1 && cut.stats.attempts == 0 && cut.graph.edges().empty());
  cfg.max_neighbors = 1;
  cfg.radius_m = 2.99;
  const auto far = build_sparse(map, car, {v, u}, window, cfg);
  CHECK(far.stats.attempts == 0 && far.reports.back().reason == Admission::Uncovered);

  auto edge = f.edge(0, 1, {forward(10)});
  edge.arrival = 1;
  try { f.graph.add_edge(edge); CHECK(false); }
  catch (const std::invalid_argument&) {}
  edge.arrival = 0;
  edge.motion.affected_cells.clear();
  try { f.graph.add_edge(edge); CHECK(false); }
  catch (const std::invalid_argument&) {}
  CHECK(f.graph.edges().empty());
  cfg.stretch = .9;
  try { build_sparse(map, car, {}, window, cfg); CHECK(false); }
  catch (const std::invalid_argument&) {}
}

void check_halton(const Scene& a) {
  const SparseConfig cfg;
  const auto r = build_sparse(a, car, cfg);
  verify("A", r, SceneMap(a), cfg);
  CHECK(r.stats.candidates > 3 && r.stats.accepted < r.stats.candidates && !r.graph.edges().empty());
  CHECK(r.reports[0].cell == (CellIndex{75, 50}));
  CHECK(r.reports[1].cell == (CellIndex{37, 100}));
  CHECK(r.reports[2].cell == (CellIndex{112, 16}));
  for (const auto& report : r.reports) CHECK(report.halton);
}

}  // namespace

int main() {
  try {
    std::cout << std::setprecision(12)
              << "case,source,revisited,i,j,mask,reason,from,departure,entry_q,exit_q,arrival,to,"
                 "via,detour,neighbors,incoming,outgoing,attempts,truncated,timeouts,unknown,expanded,"
                 "candidates,rechecks,accepted,edges,segments,cell_refs,skipped_cells\n";
    const Scene a(SceneId::A);
    check_rules(a);
    check_limits(a);
    check_valley();
    check_halton(a);
    check_slope();
    return std::cout ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
