#include "nav_goal/rotation.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <random>
#include <set>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

constexpr double step = kPi / 4;
constexpr double inf = std::numeric_limits<double>::infinity();

bool near(double a, double b) { return std::abs(a - b) < 1e-10; }

void masks(const RotationGraph& g, std::initializer_list<unsigned> expected) {
  CHECK(g.components().size() == expected.size());
  unsigned combined = 0;
  std::size_t i = 0;
  for (auto mask : expected) {
    CHECK(mask && !(combined & mask) && g.components()[i++].mask == mask);
    combined |= mask;
  }
  CHECK(g.feasible_mask() == combined);
}

void record(const char* id, const RotationGraph& g, std::size_t from, std::size_t to,
            SweepFailure rejection = SweepFailure::None) {
  std::size_t transfers = 0, reachable = 0;
  for (const auto& c : g.components()) transfers += c.outgoing.size();
  for (std::size_t i = 0; i < 8; ++i)
    for (std::size_t j = 0; j < 8; ++j) reachable += std::isfinite(g.cost(i, j));
  std::cout << id << ",1," << g.components().size() << ',' << transfers << ',' << reachable
            << ',' << std::hex << std::setfill('0');
  for (std::size_t k = 0; k < g.components().size(); ++k) {
    if (k) std::cout << '|';
    std::cout << "0x" << std::setw(2) << static_cast<unsigned>(g.components()[k].mask);
  }
  std::cout << std::dec << ',' << from << ',' << to << ',';
  if (const auto path = g.path(from, to)) {
    std::size_t k = from;
    std::cout << k;
    for (const auto& arc : path->steps) {
      CHECK(arc.from == k);
      k = arc.to;
      std::cout << '>' << k;
    }
    CHECK(k == to);
    std::cout << ',' << path->cost;
  } else {
    std::cout << "unreachable,inf";
  }
  std::cout << ',' << sweep_failure_name(rejection) << '\n';
}

SweepFailure rejection(const LocalRotations& site, std::size_t from, std::size_t to) {
  for (const auto& r : site.rejected)
    if (r.from == from && r.to == to) return r.reason;
  throw std::runtime_error("missing rejected check");
}

void check_scenes() {
  const Scene a(SceneId::A), b(SceneId::B), c(SceneId::C);
  Vehicle car;
  const auto fixed = build_rotations(a, car, 15.1, 15.1);
  masks(fixed.graph, {1, 2, 4, 8, 16, 32, 64, 128});
  CHECK(fixed.rejected.size() == 16 && !fixed.graph.path(0, 1));
  CHECK(rejection(fixed, 0, 1) == SweepFailure::PivotUnsupported);
  record("A_fixed", fixed.graph, 0, 1, rejection(fixed, 0, 1));

  car.supports_pivot = true;
  MotionConfig cfg;
  cfg.pivot_cost_per_rad = 1.75;
  const auto open = build_rotations(a, car, 15.1, 15.1, cfg);
  masks(open.graph, {0xff});
  CHECK(open.graph.arcs().size() == 16 && open.rejected.empty());
  CHECK(open.graph.components().front().outgoing.empty());
  for (std::size_t i = 0; i < 8; ++i) {
    for (std::size_t j = 0; j < 8; ++j) {
      const auto path = open.graph.path(i, j);
      const auto turns = std::min((i + 8 - j) % 8, (j + 8 - i) % 8);
      CHECK(path && path->steps.size() == turns);
      CHECK(near(path->cost, 1.75 * step * turns) && near(open.graph.cost(i, j), path->cost));
      const Pose start{open.x_m, open.y_m, i * step}, goal{open.x_m, open.y_m, j * step};
      const auto edge = evaluate_motion(a, car, start, path->commands(), Gear::Reverse, cfg, goal);
      CHECK(edge.ok() && edge.gear_out == Gear::Reverse && edge.cost.switches == 0);
      CHECK(near(edge.cost.total(), path->cost));
      CHECK(std::includes(open.affected_cells.begin(), open.affected_cells.end(),
                          edge.affected_cells.begin(), edge.affected_cells.end()));
    }
  }
  record("A_half_turn", open.graph, 0, 4);
  record("A_identity", open.graph, 2, 2);
  record("A_wrap_ccw", open.graph, 7, 0);
  record("A_wrap_cw", open.graph, 0, 7);

  const auto slope = build_rotations(b, car, 15.1, 15.1);
  masks(slope.graph, {0x01});
  CHECK(!slope.graph.path(4, 4));
  record("B_west", slope.graph, 4, 4, rejection(slope, 4, 4));
  const auto valley = build_rotations(c, car, 14.9, 18.1);
  masks(valley.graph, {0x04, 0x40});
  CHECK(!valley.graph.path(2, 6) && !valley.graph.path(6, 2));
  CHECK(valley.graph.components()[0].outgoing.empty() && valley.graph.components()[1].outgoing.empty());
  record("C_north_south", valley.graph, 2, 6);
  record("C_south_north", valley.graph, 6, 2);
  const auto bay = build_rotations(c, car, 14.9, 4.1);
  masks(bay.graph, {0xff});
  CHECK(near(bay.graph.cost(2, 6), kPi));
  record("C_bay", bay.graph, 2, 6);
  const auto wall = build_rotations(c, car, 5.1, 5.1);
  masks(wall.graph, {});
  CHECK(wall.rejected.size() == 8 && !wall.graph.path(0, 0));
  CHECK(rejection(wall, 0, 0) == SweepFailure::HardObstacle);
  record("C_wall", wall.graph, 0, 0, rejection(wall, 0, 0));
}

// Two standable headings, with independently controllable terrain and corner obstacle.
struct TwoHeadings final : TerrainMap {
  TerrainQuery q;
  bool wall{};
  mutable std::set<CellIndex> reads;

  TwoHeadings() {
    q.status = TerrainStatus::Known;
    q.cell.score[0] = q.cell.score[1] = .9;
    q.cell.precision.fill(100);
  }
  int cells_per_meter() const override { return 5; }
  double resolution_m() const override { return .2; }
  TerrainQuery at(int i, int j) const override {
    reads.insert({i, j});
    auto value = q;
    if (wall && i == 31 && j == 25) value.cell.hard_obstacle = true;
    return value;
  }
};

void check_gates() {
  Vehicle car;
  car.supports_pivot = true;
  TwoHeadings map;
  auto probe = [&](const MotionConfig& config = {}) {
    map.reads.clear();
    auto r = build_rotations(map, car, 5.04, 5.10, config);
    CHECK(std::equal(map.reads.begin(), map.reads.end(), r.affected_cells.begin(), r.affected_cells.end()));
    return r;
  };
  MotionConfig bad;
  bad.pivot_cost_per_rad = -1;
  try { probe(bad); CHECK(false); }
  catch (const std::invalid_argument&) {}
  const auto banned = probe();
  masks(banned.graph, {1, 2});
  CHECK(!banned.graph.path(0, 1) && rejection(banned, 0, 1) == SweepFailure::PivotDisallowedByTerrain);
  record("terrain_ban", banned.graph, 0, 1, rejection(banned, 0, 1));
  map.q.pivot_allowed = true;
  map.q.cell.score[1] = .5;
  const auto low = probe();
  masks(low.graph, {1, 2});
  CHECK(rejection(low, 0, 1) == SweepFailure::PivotScoreTooLow);
  record("stand_only_050", low.graph, 0, 1, rejection(low, 0, 1));
  map.q.cell.score[1] = .65;
  const auto equal = probe();
  masks(equal.graph, {3});
  CHECK(near(equal.graph.cost(0, 1), step));
  record("pivot_threshold_065", equal.graph, 0, 1);

  // T2's grazing corner: both endpoints pass, the arc hits (31,25).
  map.wall = true;
  const auto grazed = probe();
  masks(grazed.graph, {1, 2});
  CHECK(rejection(grazed, 0, 1) == SweepFailure::HardObstacle);
  CHECK(rejection(grazed, 1, 0) == SweepFailure::HardObstacle);
  record("corner_graze", grazed.graph, 0, 1, rejection(grazed, 0, 1));
  map.wall = false;
  MotionConfig cfg;
  cfg.footprint.max_samples = 1;
  const auto limit = probe(cfg);
  masks(limit.graph, {1, 2});
  CHECK(rejection(limit, 0, 1) == SweepFailure::SampleLimitExceeded);
  record("turn_timeout", limit.graph, 0, 1, rejection(limit, 0, 1));
  map.q.cell.precision[1] = 0;
  const auto unknown = probe();
  masks(unknown.graph, {1});
  CHECK(rejection(unknown, 1, 1) == SweepFailure::UnknownTerrain);
  record("missing_heading", unknown.graph, 1, 1, rejection(unknown, 1, 1));
  map.q.cell.score[7] = .9;
  const auto wrap = probe();
  masks(wrap.graph, {0x81});
  CHECK(near(wrap.graph.cost(7, 0), step) && near(wrap.graph.cost(0, 7), step));
  record("wrap_only", wrap.graph, 7, 0);
}

void check_one_way() {
  // Two SCCs with a single arc between them, at the actual exit and entry bins.
  const RotationGraph g(0x87, {{1, 2, 4}, {2, 1, 3}, {0, 1, 2}, {0, 7, 6}, {7, 0, 1}});
  masks(g, {0x81, 0x06});
  CHECK(g.components()[0].outgoing.size() == 1 && g.components()[1].outgoing.empty());
  const auto& crossing = g.components()[0].outgoing.front();
  CHECK(crossing.from == 0 && crossing.to == 1 && crossing.cost == 2);
  CHECK(crossing.command().action == Action::Pivot && near(crossing.command().delta_yaw_rad, step));
  CHECK(g.cost(7, 2) == 1 + 2 + 4 && !g.path(1, 0) && !g.path(2, 7));
  CHECK(g.cost(1, 2) == 4 && g.cost(2, 1) == 3);
  record("directed_0_to_1", g, 0, 1);
  record("directed_1_to_0", g, 1, 0);
  record("between_components", g, 7, 2);

  std::vector<RotationArc> arcs{{0, 1, 20}};
  for (std::size_t i = 0; i < 8; ++i) arcs.push_back({i, (i + 7) % 8, 1});
  const RotationGraph ring(0xff, arcs);
  masks(ring, {0xff});
  const auto cheap = ring.path(0, 1);
  CHECK(cheap && cheap->steps.size() == 7 && cheap->cost == 7);
  for (const auto& cmd : cheap->commands()) CHECK(near(cmd.delta_yaw_rad, -step));
  record("weighted_long_way", ring, 0, 1);

  // A free cycle still needs real pivots. Reaching the same bin takes none.
  const RotationGraph free_turns(7, {{0, 1, 0}, {1, 0, 0}, {1, 2, 0}, {2, 1, 0}});
  masks(free_turns, {7});
  const auto free_path = free_turns.path(2, 0);
  CHECK(free_path && free_path->cost == 0 && free_path->steps.size() == 2);
  CHECK(free_turns.path(1, 1).value().steps.empty());
  record("zero_weight_cycle", free_turns, 2, 0);
}

struct Counts {
  unsigned graphs{}, components{}, transfers{}, reachable{};
};

using Weights = std::array<std::array<double, 8>, 8>;

// Any simple path on a ring goes in just one direction. Compare both walks,
// independently of the production shortest-path solver.
double walk(const Weights& w, int i, int j, int direction) {
  double total = 0;
  while (i != j) {
    const int next = (i + direction + 8) % 8;
    total += w[i][next];
    i = next;
  }
  return total;
}

void compare(const std::vector<RotationArc>& arcs, bool verify_commands, Counts& stats) {
  const RotationGraph g(0xff, arcs);
  Weights w;
  for (auto& row : w) row.fill(inf);
  bool reach[8][8]{};
  for (int i = 0; i < 8; ++i) reach[i][i] = true;
  for (const auto& arc : arcs) {
    w[arc.from][arc.to] = arc.cost;
    reach[arc.from][arc.to] = true;
  }
  // Boolean Warshall closure. No reuse of the graph's cost or path tables.
  for (int k = 0; k < 8; ++k)
    for (int i = 0; i < 8; ++i)
      for (int j = 0; j < 8; ++j)
        reach[i][j] |= reach[i][k] && reach[k][j];

  unsigned group[8]{};
  bool crossing[8][8]{};
  ++stats.graphs;
  for (const auto& c : g.components()) {
    CHECK(c.mask);
    ++stats.components;
    for (int i = 0; i < 8; ++i) {
      if (!(c.mask & (1u << i))) continue;
      CHECK(group[i] == 0);
      group[i] = c.mask;
    }
    for (const auto& arc : c.outgoing) {
      CHECK(arc.from < 8 && arc.to < 8 && (c.mask & (1u << arc.from)));
      CHECK(!crossing[arc.from][arc.to] && w[arc.from][arc.to] == arc.cost);
      crossing[arc.from][arc.to] = true;
      ++stats.transfers;
    }
  }
  for (int i = 0; i < 8; ++i) {
    CHECK(group[i]);
    for (int j = 0; j < 8; ++j) {
      CHECK((group[i] == group[j]) == (reach[i][j] && reach[j][i]));
      CHECK(crossing[i][j] == (std::isfinite(w[i][j]) && !reach[j][i]));
      CHECK(std::isfinite(g.cost(i, j)) == reach[i][j]);
      stats.reachable += reach[i][j];
      if (!verify_commands) continue;

      const auto path = g.path(i, j);
      CHECK(path.has_value() == reach[i][j]);
      CHECK(g.cost(i, j) == std::min(walk(w, i, j, -1), walk(w, i, j, 1)));
      if (!path) continue;
      CHECK(path->steps.size() < 8 && path->cost == g.cost(i, j));
      int k = i;
      double cost = 0;
      for (const auto& arc : path->steps) {
        const auto cmd = arc.command();
        CHECK(cmd.action == Action::Pivot && cmd.length_m == 0 && std::abs(cmd.delta_yaw_rad) == step);
        const int next = (k + (cmd.delta_yaw_rad > 0 ? 1 : 7)) % 8;
        CHECK(arc.from == static_cast<unsigned>(k) && arc.to == static_cast<unsigned>(next));
        CHECK(arc.cost == w[k][next]);
        cost += arc.cost;
        k = next;
      }
      CHECK(k == j && cost == path->cost);
    }
  }
}

void check_graphs() {
  std::mt19937 rng(42);
  for (bool weighted : {true, false}) {
    Counts totals;
    const unsigned count = weighted ? 256 : (1u << 16);
    for (unsigned case_no = 0; case_no < count; ++case_no) {
      const unsigned bits = weighted ? rng() : case_no;
      std::vector<RotationArc> arcs;
      for (unsigned bit = 0; bit < 16; ++bit) {
        if (!(bits & (1u << bit))) continue;
        const unsigned from = bit / 2, to = (from + (bit % 2 ? 7 : 1)) % 8;
        arcs.push_back({from, to, weighted ? static_cast<double>(rng() % 10) : 1.0});
      }
      compare(arcs, weighted, totals);
    }
    CHECK(totals.graphs == count);
    std::cout << (weighted ? "weighted_seed_42" : "all_topologies") << ',' << totals.graphs
              << ',' << totals.components << ',' << totals.transfers << ',' << totals.reachable
              << ",na,na,na,na,na,na\n";
  }
}

void check_invalid() {
  for (const auto& arc : std::vector<RotationArc>{{0, 0, 1}, {0, 2, 1}, {0, 8, 1}, {9, 0, 1},
                                                 {0, 1, -1}, {0, 1, inf}, {0, 1, std::nan("")}}) {
    try { RotationGraph(0xff, {arc}); CHECK(false); }
    catch (const std::invalid_argument&) {}
  }
  try { RotationGraph(1, {{0, 1, 1}}); CHECK(false); }
  catch (const std::invalid_argument&) {}
  try { RotationGraph(3, {{0, 1, 1}, {0, 1, 2}}); CHECK(false); }
  catch (const std::invalid_argument&) {}
  try { RotationGraph(1, {}).path(0, 8); CHECK(false); }
  catch (const std::out_of_range&) {}
}

}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(9)
              << "case,graphs,components,cross_arcs,reachable_pairs,masks,entry,exit,"
                 "heading_path,cost,rejection\n";
    check_scenes();
    check_gates();
    check_one_way();
    check_invalid();
    check_graphs();
    return std::cout ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
