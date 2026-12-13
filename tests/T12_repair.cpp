#include "nav_goal/fusion.hpp"
#include "nav_goal/repair.hpp"
#include "nav_goal/route.hpp"
#include "nav_goal/sparsify.hpp"

#include <algorithm>
#include <array>
#include <bitset>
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

// A slightly smaller body isolates a collision between two adjacent heading
// bins. All eight standing poses still fit, including the 45-degree pose.
const Vehicle car{1.9, 1.1, 2.5, true};
constexpr std::array<CellIndex, 8> sites{{
    {22, 38}, {38, 22},             // Diagonal across a tile corner.
    {15, 26}, {15, 13}, {26, 26},   // A northbound arrival and eastbound exit.
    {57, 15},                       // A frontier looking into the next tile.
    {104, 74}, {119, 74}            // Far road, never touched by these changes.
}};

struct Link {
  HubId from, to;
  std::size_t heading;
  Action action;
};
constexpr std::array<Link, 5> links{{
    {0, 1, 7, Action::Forward}, {1, 0, 7, Action::Reverse},
    {3, 2, 2, Action::Forward}, {2, 4, 0, Action::Forward}, {6, 7, 0, Action::Forward}
}};

Pose pose(std::size_t id, std::size_t heading) {
  const auto p = sites.at(id);
  return {(p.i + .5) / 5, (p.j + .5) / 5, heading * kPi / 4};
}

FrameSample sample(int i, int j, double score = .9, bool hard = false) {
  TerrainQuery q;
  q.status = hard ? TerrainStatus::HardObstacle : TerrainStatus::Known;
  q.cell.hard_obstacle = hard;
  q.pivot_allowed = !hard;
  q.source = TerrainSource::Synthetic;
  q.cell.score.fill(score);
  q.cell.precision.fill(1);
  return {(i + .5) / 5, (j + .5) / 5, q};
}

struct Input {
  FusionMap map{FusionConfig{1, 0, 0, 100}};
  std::uint64_t id{};

  Input() {
    std::vector<FrameSample> data;
    for (int i = 0; i < 128; ++i)
      for (int j = 0; j < 96; ++j)
        if (!(j == 15 && (i == 64 || i == 65))) data.push_back(sample(i, j));
    send(std::move(data));
    CHECK(map.consume().snapshot.version() == 1);
  }
  void send(std::vector<FrameSample> data) {
    ++id;
    const auto update = map.integrate({id, id * .1, {}, FrameAxes::World, FrameAxes::World,
                                       std::move(data)});
    CHECK(update.accepted && update.changed && update.version == id);
  }
  MapChanges change(std::vector<FrameSample> data) {
    send(std::move(data));
    return map.consume();
  }
};

MotionResult sweep(const MapSnapshot& map, const Link& link) {
  const auto a = pose(link.from, link.heading), b = pose(link.to, link.heading);
  const auto length = std::hypot(b.x_m - a.x_m, b.y_m - a.y_m);
  return evaluate_motion(map, car, a, {{link.action, length, 0}}, Gear::None, {}, b);
}

Roadmap initial(const MapSnapshot& map) {
  Roadmap g;
  for (std::size_t i = 0; i < sites.size(); ++i) {
    Seed seed;
    seed.cell = sites[i];
    seed.pose = pose(i, 0);
    seed.component = 0xff;
    if (i == 2) seed.roles.insert(SeedRole::Portal);
    g.add_hub({seed, build_rotations(map, car, seed.pose.x_m, seed.pose.y_m), map.version()});
  }
  for (const auto& link : links) {
    auto m = sweep(map, link);
    CHECK(m.ok());
    g.add_edge({link.from, link.to, link.heading, link.heading, std::move(m), map.version()});
  }
  return g;
}

const DirectedEdge* road(const RepairView& view, std::size_t id) {
  const auto pos = std::find(view.edges.begin(), view.edges.end(), id);
  return pos == view.edges.end() ? nullptr : &view.graph.edges().at(pos - view.edges.begin());
}

constexpr auto states = sites.size() * kHeadings;
using Reach = std::array<std::bitset<states>, states>;
std::size_t key(std::size_t s, std::size_t h) { return s * kHeadings + h; }

std::size_t close_pairs(Reach& adjacency) {
  for (std::size_t via = 0; via < states; ++via)
    for (auto& row : adjacency)
      if (row[via]) row |= adjacency[via];
  std::size_t count = 0;
  for (const auto& row : adjacency) count += row.count();
  return count;
}

// Compare all ordered site-heading pairs. One side uses fresh T4 arcs and
// every original T3 command, the other uses the compact view and its SCCs.
struct Audit {
  std::size_t incremental{}, full{};
  double max_error{};
  bool through{};
};

Audit compare(const MapSnapshot& map, const RepairView& view, const DependencyIndex& index,
              bool retired) {
  CHECK(index.consistent() && view.version == map.version());
  CHECK(view.sites.size() == view.graph.hubs().size() && view.edges.size() == view.graph.edges().size());
  Reach full{}, incremental{};
  using Part = std::pair<std::size_t, HeadingMask>;
  std::set<Part> expected, actual;
  std::set<std::size_t> roads;
  Audit result;
  for (std::size_t id = 0; id < sites.size(); ++id) {
    if (retired && id == 1) continue;
    const auto p = pose(id, 0);
    const auto turns = build_rotations(map, car, p.x_m, p.y_m);
    CHECK(turns.graph.feasible_mask() == 0xff);
    for (auto cell : turns.affected_cells)
      CHECK(index.dependencies({ObjectKind::Site, id}).count(tile_address(cell).key));
    for (const auto& component : turns.graph.components()) expected.emplace(id, component.mask);
    for (std::size_t k = 0; k < kHeadings; ++k) full[key(id, k)].set(key(id, k));
    for (const auto& arc : turns.graph.arcs()) full[key(id, arc.from)].set(key(id, arc.to));
    for (HubId i = 0; i < view.sites.size(); ++i) {
      if (view.sites[i] != id) continue;
      const auto& h = view.graph.hubs().at(i);
      CHECK(h.seed.cell == sites[id] && actual.emplace(id, h.seed.component).second);
      for (std::size_t a = 0; a < kHeadings; ++a)
        for (std::size_t b = 0; b < kHeadings; ++b) {
          CHECK(h.site.graph.cost(a, b) == turns.graph.cost(a, b));
          if ((h.seed.component & (1u << a)) && (h.seed.component & (1u << b)))
            incremental[key(id, a)].set(key(id, b));
        }
      for (auto e : view.graph.outgoing(i)) {
        const auto& edge = view.graph.edges().at(e);
        CHECK(edge.from == i && roads.insert(view.edges.at(e)).second);
        CHECK((h.seed.component & (1u << edge.departure)) &&
              (view.graph.hubs().at(edge.to).seed.component & (1u << edge.arrival)));
        incremental[key(id, edge.departure)].set(key(view.sites.at(edge.to), edge.arrival));
      }
    }
  }
  CHECK(expected == actual);
  for (std::size_t i = 0; i < links.size(); ++i) {
    if (retired && i <= 1) continue;
    const auto& link = links[i];
    const auto fresh = sweep(map, link);
    const auto* edge = road(view, i);
    CHECK(bool(edge) == fresh.ok());
    for (auto cell : fresh.affected_cells)
      CHECK(index.dependencies({ObjectKind::Edge, i}).count(tile_address(cell).key));
    if (!edge) continue;
    CHECK(roads.erase(i) == 1);
    CHECK(view.sites.at(edge->from) == link.from && view.sites.at(edge->to) == link.to);
    CHECK(edge->departure == link.heading && edge->arrival == link.heading);
    CHECK(edge->motion.ok() && edge->motion.gear_out == fresh.gear_out);
    CHECK(edge->motion.affected_cells == fresh.affected_cells);
    const auto delta = std::abs(edge->motion.cost.total() - fresh.cost.total());
    CHECK(delta < 1e-9);
    result.max_error = std::max(result.max_error, delta);
    full[key(link.from, link.heading)].set(key(link.to, link.heading));
  }
  CHECK(roads.empty());
  result.incremental = close_pairs(incremental);
  result.full = close_pairs(full);
  CHECK(incremental == full);
  result.through = incremental[key(3, 2)][key(4, 0)];
  return result;
}

void exercise() {
  Input input;
  const auto base = input.map.snapshot();
  const auto graph = initial(base);
  RepairGraph repair(graph, base, car);
  const auto& index = repair.index();
  bool retired = false;

  const auto update = [&](const char* name, MapChanges change) {
    repair.invalidate(change);
    const auto& map = change.snapshot;
    const auto safe = repair.view();
    const auto pending = repair.pending();
    CHECK(safe.version == map.version() && index.consistent());
    CHECK(road(safe, 4) && road(safe, 4)->checked_version == 1);
    CHECK(!repair.repair(0).edges && repair.pending() == pending);
    RepairStats partial{};
    if (change.hard_hits.count({1, 1})) {
      CHECK(!road(safe, 0) && !road(safe, 1) && pending == 2);
      partial = repair.repair(1);
      CHECK(partial.edges == 1 && repair.pending() == 1);
    }
    if (change.hard_hits.count({0, 1})) {
      CHECK(std::count(safe.sites.begin(), safe.sites.end(), 2) == 0);
      CHECK(!road(safe, 2) && !road(safe, 3));
    }
    auto stats = repair.repair();
    stats.edges += partial.edges;
    stats.blocked += partial.blocked;
    CHECK(repair.pending() == 0 && stats.sites + stats.edges == pending);
    const auto view = repair.view();
    const auto audit = compare(map, view, index, retired);
    const auto parts = std::count(view.sites.begin(), view.sites.end(), 2);
    const bool split = map.at(15, 32).cell.hard_obstacle;
    CHECK(parts == (split ? 4 : 1) && audit.through == !split);
    for (std::size_t i = 0; i < view.sites.size(); ++i)
      if (view.sites[i] == 2) CHECK(view.graph.hubs()[i].seed.protected_anchor());
    const auto* far = road(view, 4);
    CHECK(far && far->checked_version == 1);
    const auto* diagonal = road(view, 0);
    CHECK(bool(diagonal) == (!retired && !map.at(32, 32).cell.hard_obstacle));
    const bool frontier = map.at(65, 15).status == TerrainStatus::Unknown;
    CHECK(view.frontiers.size() == std::size_t(frontier));
    if (frontier) CHECK(view.sites.at(*view.frontiers.begin()) == 5);
    std::cout << name << ',' << map.version() << ',' << change.dirty.size() << ','
              << change.hard_hits.size() << ',' << pending << ',' << safe.sites.size() << ','
              << safe.edges.size() << ',' << stats.sites << ',' << stats.edges << ',' << stats.blocked
              << ',' << view.sites.size() << ',' << view.edges.size() << ',' << view.frontiers.size()
              << ',' << parts << ',' << audit.through << ',' << audit.incremental << ',' << audit.full
              << ',' << audit.max_error << ',';
    if (diagonal) std::cout << diagonal->motion.cost.total();
    else std::cout << "na";
    std::cout << ',' << far->checked_version << '\n';
    return stats;
  };

  update("initial", input.map.consume());
  // x+y=12.2, so no center sample can enter x>=6.4 and y>=6.4.
  const auto& first = graph.edges().at(0).motion;
  for (const auto& p : first.segments.at(0).samples)
    CHECK((tile_address(base.index(p.x_m, p.y_m)).key != TileKey{1, 1}));
  CHECK((index.affected({1, 1}) == std::set<ObjectId>{{ObjectKind::Edge, 0}, {ObjectKind::Edge, 1}}));
  const auto hit = update("corner_hit", input.change({sample(32, 32, .9, true)}));
  CHECK(hit.blocked == 2 && !hit.sites && hit.edges == 2);
  const auto recover = update("corner_clear", input.change({sample(32, 32)}));
  CHECK(recover.edges == 2 && !recover.blocked);

  // A soft score change at the midpoint leaves both directions feasible.
  update("reprice", input.change({sample(30, 30, .5)}));
  const auto priced = repair.view();
  CHECK(road(priced, 0)->motion.cost.total() > first.cost.total());
  CHECK(road(priced, 1)->motion.cost.total() > graph.edges()[1].motion.cost.total());

  // An obstacle at y=6.4 intersects the sweep between 45 and 90 degrees
  // but misses both discrete endpoint footprints.
  update("split", input.change({sample(15, 32, .9, true)}));
  update("merge", input.change({sample(15, 32)}));
  CHECK(index.dependencies({ObjectKind::Site, 5}).count({2, 0}));
  const auto reveal = update("frontier_reveal", input.change({sample(64, 15), sample(65, 15)}));
  CHECK(reveal.sites == 1 && !reveal.edges);

  // A hard hit followed by a clearing frame is still withdrawn before replay.
  input.send({sample(32, 32, .9, true)});
  const auto transient = update("transient", input.change({sample(32, 32)}));
  CHECK(transient.edges == 2 && !transient.blocked);

  // Erase a pending candidate, then its neighbor and incident candidate.
  repair.invalidate(input.change({sample(32, 32, .9, true)}));
  CHECK(repair.pending() == 2 && repair.erase_edge(0) && !repair.erase_edge(0));
  CHECK(repair.pending() == 1 && repair.erase_site(1) && !repair.erase_site(1));
  CHECK(!repair.pending() && index.consistent());
  for (ObjectId id : {ObjectId{ObjectKind::Edge, 0}, ObjectId{ObjectKind::Edge, 1},
                      ObjectId{ObjectKind::Site, 1}})
    CHECK(index.dependencies(id).empty());
  CHECK(index.affected({1, 1}).empty());
  retired = true;
  const auto erased = update("permanent_delete", input.change({sample(32, 32)}));
  CHECK(!erased.sites && !erased.edges);
}

// Exercise actual T7 admission and T8 search on a T11 snapshot. A consumer
// dropping one batch must not silently miss a wall outside the next delta.
void missed_update() {
  Input input;
  const auto start = input.map.snapshot();
  std::vector<Seed> seeds;
  for (int i : {10, 30, 50}) {
    Seed s;
    s.cell = {i, 15};
    s.pose = {(i + .5)/5, 3.1, 0};
    s.component = 0xff;
    s.roles.insert(SeedRole::Portal);
    seeds.push_back(s);
  }
  SparseConfig cfg;
  cfg.halton_samples = 0;
  cfg.version = start.version();
  const Vehicle standard{2, 1.2, 2.5, true};
  const auto built = build_sparse(start, standard, seeds, {{0,0},{128,96}}, cfg);
  CHECK(built.graph.hubs().size() == 3 && built.graph.edges().size() == 4);
  RepairGraph graph(built.graph, start, standard);
  const auto route = [&] {
    RouteConfig query;
    query.radius_m = 0;
    return search_route(input.map.snapshot(), graph.view().graph, standard,
                        seeds.front().pose, seeds.back().pose, Gear::None, query);
  };
  const auto before = route();
  CHECK(before.ok() && before.legs.size() == 2);
  const auto lost = input.change({sample(20,15,.9,true)});
  const auto next = input.change({sample(120,80,.8)});
  CHECK(next.base_version == 2 && next.dirty.size() == 1 && next.hard_hits.empty());
  graph.invalidate(next);
  const auto safe = graph.view();
  const auto due = graph.pending();
  CHECK(due == 7 && safe.graph.hubs().empty() && safe.edges.empty());
  CHECK(graph.repair(1).sites == 1 && graph.pending() == 6 && graph.view().edges.empty());
  const auto rest = graph.repair();
  const auto repaired = graph.view();
  CHECK(rest.sites == 2 && rest.edges == 4 && rest.blocked == 2);
  CHECK(repaired.graph.edges().size() == 2 && route().failure == RouteFailure::NoPath);
  bool rejected = false;
  try { graph.invalidate(lost); } catch (const std::invalid_argument&) { rejected = true; }
  CHECK(rejected && graph.view().version == next.snapshot.version());
  graph.invalidate(input.change({sample(20,15)}));
  graph.repair();
  const auto after = route();
  CHECK(after.ok() && std::abs(before.cost - after.cost) < 1e-9);
  std::cout << "missed_batch," << repaired.version << ',' << next.dirty.size() << ','
            << next.hard_hits.size() << ',' << due << ',' << safe.sites.size() << ',' << safe.edges.size()
            << ',' << 1 + rest.sites << ',' << rest.edges << ',' << rest.blocked << ','
            << repaired.sites.size() << ',' << repaired.edges.size() << ',' << repaired.frontiers.size()
            << ",na,na,na,na,na,na,na\n";
}
}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(9)
              << "case,version,dirty,hard,pending,safe_hubs,safe_edges,site_checks,edge_checks,blocked,"
                 "hubs,edges,frontiers,turn_parts,through_turn,incremental_pairs,full_pairs,max_error,"
                 "diagonal_cost,far_version\n";
    exercise();
    missed_update();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
