// T18 uses a frozen observation crop. Neither the planner nor the candidate
// generator receives the pristine scene used to audit the returned commands.
#include "nav_goal/frontier.hpp"
#include "nav_goal/sparsify.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <set>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;
const Vehicle car{2, 1.2, 2.5, true};
constexpr double north = kPi / 2;

struct Fixture {
  const char* name;
  SceneId id;
  CellWindow crop;
  Pose start, goal, unexplored;
};
constexpr Fixture fixtures[] = {
    {"A", SceneId::A, {{10, 30}, {130, 115}}, {5.1, 9.1, 0}, {23.1, 16.9, 0}, {28, 17, 0}},
    {"B", SceneId::B, {{20, 45}, {99, 95}}, {8.1, 14.9, 0}, {17.1, 14.9, 0}, {22, 13.1, 0}},
    {"C", SceneId::C, {{55, 10}, {95, 130}}, {14.9, 23.1, north}, {14.9, 4.1, -north}, {14.9, 28, north}},
    {"D", SceneId::D, {{55, 10}, {180, 190}}, {14.9, 24.1, north}, {32.1, 35.1, north}, {14.9, 38, north}}};

struct Config {
  bool split, portal, directed, turnaround, trap;
  double delta, stretch;
  int noise, headings;
};

// The same random draw is reused at all noise amplitudes. Scores alone
// change, by at most noise/100; bounds, unknowns and hard walls are fixed.
MapSnapshot observe(const Scene& scene, CellWindow crop, unsigned seed, int noise,
                    std::uint64_t& digest) {
  std::mt19937 rng(seed);
  digest = 14695981039346656037ULL;
  const auto mix = [&](unsigned v) { digest = (digest ^ v) * 1099511628211ULL; };
  std::vector<CellUpdate> cells;
  for (int j = crop.lower.j; j < crop.upper.j; ++j) {
    for (int i = crop.lower.i; i < crop.upper.i; ++i) {
      auto q = scene.at(i, j);
      mix(i);
      mix(j);
      mix(static_cast<unsigned>(q.status));
      mix(q.pivot_allowed);
      mix(q.forbid_westward);
      if (q.status == TerrainStatus::Known) {
        for (double& score : q.cell.score) {
          const auto dev = static_cast<int>(rng() % 2001) - 1000;
          score = std::clamp(score + dev * noise * .00001, 0., 1.);
          mix(static_cast<unsigned>(std::lround(score * 100000)));
        }
      }
      cells.push_back({{i, j}, q});
    }
  }
  TileMap map;
  map.apply(cells);
  return map.snapshot();
}

struct Counts {
  int dropped{}, portals{}, turns{}, rejected{};
};

// Probe boundary-adjacent centers on both sides of each metre. Fill on a
// 3 m grid with seed-dependent phase and add sites facing the crop boundary.
std::vector<Seed> candidates(const MapSnapshot& map, CellWindow crop, unsigned seed,
                             Config cfg, Counts& counts) {
  const auto [lo, hi] = crop;
  std::vector<CellIndex> probes;
  for (int j = lo.j; j < hi.j; ++j) {
    if (j % 5 != 0 && j % 5 != 4) continue;
    for (int i = lo.i; i < hi.i; ++i)
      if (i % 5 == 0 || i % 5 == 4) probes.push_back({i, j});
  }
  SeedConfig options;
  if (!cfg.turnaround) options.turn_search_m = 0;
  auto seeds = find_seeds(map, car, std::move(probes), options);
  if (!cfg.portal) {
    for (auto& s : seeds) {
      s.roles.erase(SeedRole::Portal);
      s.reasons.erase(SeedReason::Opening);
    }
    seeds.erase(std::remove_if(seeds.begin(), seeds.end(), [](const Seed& s) {
      return s.roles.empty();
    }), seeds.end());
  }
  std::set<CellIndex> fill;
  std::mt19937 rng(seed);
  const int x = lo.i + 6 + rng() % 6, y = lo.j + 6 + rng() % 6;
  for (int j = y; j < hi.j - 5; j += 15) {
    for (int i = x; i < hi.i - 5; i += 15) fill.insert({i, j});
  }
  for (int i = lo.i + 9; i < hi.i - 5; i += 20)
    fill.insert({i, hi.j - 7});
  for (int j = lo.j + 9; j < hi.j - 5; j += 20)
    fill.insert({hi.i - 7, j});
  for (const auto p : fill) {
    if (map.at(p.i, p.j).status != TerrainStatus::Known) continue;
    const double u = (p.i + .5) / 5, v = (p.j + .5) / 5;
    const auto local = build_rotations(map, car, u, v);
    for (const auto& part : local.graph.components()) {
      std::size_t k = 0;
      while (!(part.mask & (1u << k))) ++k;
      Seed s;
      s.cell = p;
      s.pose = {u, v, k * kPi / 4};
      s.component = part.mask;
      seeds.push_back(s);
    }
  }
  // Without splitting, keep the first (highest-priority) mode at each
  // physical site. Never invent a turn between disconnected headings.
  std::sort(seeds.begin(), seeds.end(), seed_precedes);
  std::set<CellIndex> sites;
  std::set<std::pair<CellIndex, HeadingMask>> seen;
  std::vector<Seed> result;
  for (const auto& s : seeds) {
    if (!seen.emplace(s.cell, s.component).second) continue;
    if (!cfg.split && !sites.insert(s.cell).second) {
      ++counts.dropped;
      continue;
    }
    counts.portals += s.roles.count(SeedRole::Portal);
    counts.turns += s.roles.count(SeedRole::Turnaround);
    result.push_back(s);
  }
  return result;
}

struct Check {
  std::string reason{"unavailable"};
  bool passed{};
  double cost{}, reverse_m{};
};

// Fixed T2/T3 defaults on clean terrain even when routing used noisy or
// interpolated scores. Always re-integrate from the initial pose and gear.
Check audit(const Scene& truth, Pose start, Pose end, const std::vector<MotionPrimitive>& commands) {
  const auto checked = evaluate_motion(truth, car, start, commands, Gear::None, {}, end);
  Check result{checked.reason(), checked.ok(), checked.cost.total()};
  if (result.passed)
    for (const auto& cmd : commands)
      if (cmd.action == Action::Reverse) result.reverse_m += cmd.length_m;
  return result;
}

struct Steering {
  int feasible{}, bin{-1};
  double score{std::numeric_limits<double>::infinity()};
  Pose end{};
  std::vector<MotionPrimitive> commands;
};

// Paired local-planning experiment. Candidate paths pivot as needed, then
// advance or reverse 3 m. This does not change the T7 graph's eight bins.
Steering plan_local(const MapSnapshot& map, Pose start, Pose goal, int headings) {
  Steering best;
  MotionConfig cfg;
  cfg.footprint.interpolate_half_bins = headings == 16;
  for (int k = 0; k < headings; ++k) {
    const double delta = shortest_yaw_delta(start.yaw_rad, k * 2 * kPi / headings);
    for (const auto gear : {Action::Forward, Action::Reverse}) {
      std::vector<MotionPrimitive> commands;
      if (std::abs(delta) > 1e-12) commands.push_back({Action::Pivot, 0, delta});
      commands.push_back({gear, 3, 0});
      const auto m = evaluate_motion(map, car, start, commands, Gear::None, cfg);
      if (!m.ok()) continue;
      ++best.feasible;
      const double score = m.cost.total() + 2 * std::hypot(goal.x_m - m.end.x_m, goal.y_m - m.end.y_m);
      if (score < best.score) {
        best.score = score;
        best.bin = k;
        best.end = m.end;
        best.commands = commands;
      }
    }
  }
  return best;
}

void run(const Fixture& f, unsigned seed, Config cfg) {
  const Scene truth(f.id, seed);
  std::uint64_t digest;
  const auto map = observe(truth, f.crop, seed, cfg.noise, digest);
  Counts stats;
  auto seeds = candidates(map, f.crop, seed, cfg, stats);
  SparseConfig settings;
  settings.halton_samples = 0;
  settings.max_heading_pairs = 2;
  settings.max_neighbors = 8;
  settings.radius_m = cfg.delta;
  settings.stretch = cfg.stretch;
  settings.directed_admission = cfg.directed;
  settings.version = map.version();
  auto sparse = build_sparse(map, car, std::move(seeds), f.crop, settings);
  for (const auto& r : sparse.reports) stats.rejected += !r.accepted();
  const auto route = search_route(map, sparse.graph, car, f.start, f.goal);
  const auto checked = route.ok() ? audit(truth, f.start, f.goal, route.commands()) : Check{};

  // Same graph and start, but a separate query with an unobserved goal.
  // T14 rechecks the actual heading and the unobstructed ray to unknown.
  // As in T16, all retained sites with a verified opposite direction
  // can act as return anchors. T6 can still add missing external sites.
  RepairView view{Roadmap(), {}, {}, {}, map.version()};
  for (auto hub : sparse.graph.hubs()) {
    const auto mask = hub.seed.component;
    if ((mask >> 4) & mask) hub.seed.roles.insert(SeedRole::Turnaround);
    view.frontiers.insert(view.graph.add_hub(std::move(hub)));
  }
  for (const auto& edge : sparse.graph.edges()) view.graph.add_edge(edge);
  FrontierConfig fc;
  fc.headings = 0x55;
  fc.route.radius_m = 3;
  if (!cfg.trap) fc.penalty = 0;
  const auto plan = plan_frontier(map, view, car, f.start, f.unexplored, Gear::None, fc);
  const auto* front = plan.selected ? &plan.candidates.at(*plan.selected) : nullptr;
  const auto prefix = front ? audit(truth, f.start, front->pose, plan.prefix.commands()) : Check{};
  int risky = 0;
  double penalties = 0;
  for (const auto& c : plan.candidates) {
    risky += c.risky;
    penalties += c.penalty;
  }
  const auto local = plan_local(map, f.start, f.goal, cfg.headings);
  const auto step = local.bin >= 0 ? audit(truth, f.start, local.end, local.commands) : Check{};

  std::cout << digest << ',' << stats.dropped << ',' << stats.portals << ',' << stats.turns << ','
            << sparse.stats.candidates << ',' << stats.rejected << ',' << sparse.stats.expanded << ','
            << view.graph.hubs().size() << ',' << view.graph.edges().size() << ','
            << route.reason() << ',' << checked.reason << ',' << checked.passed << ','
            << (route.ok() ? route.cost : -1) << ',' << (checked.passed ? checked.cost : -1) << ','
            << (checked.passed ? checked.reverse_m : -1) << ',' << plan.reason() << ','
            << plan.candidates.size() << ',' << risky << ',' << penalties << ','
            << (front ? static_cast<int>(front->hub) : -1) << ',' << (front && front->risky) << ','
            << (front ? front->score : -1) << ',' << prefix.reason << ',' << prefix.passed << ','
            << local.feasible << ',' << local.bin << ',' << (local.bin >= 0 ? local.score : -1)
            << ',' << step.reason << ',' << step.passed << '\n';
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 12) throw std::invalid_argument(
        "usage: ablate SCENE SEED SPLIT PORTAL DIRECTED TURNAROUND TRAP DELTA STRETCH NOISE HEADINGS");
    const auto flag = [](std::string arg) {
      if (arg != "0" && arg != "1") throw std::invalid_argument("expected 0/1 switch");
      return arg == "1";
    };
    const auto seed = std::stoul(argv[2]);
    Config cfg{flag(argv[3]), flag(argv[4]), flag(argv[5]), flag(argv[6]), flag(argv[7]),
               std::stod(argv[8]), std::stod(argv[9]), std::stoi(argv[10]), std::stoi(argv[11])};
    if (cfg.noise < 0 || cfg.noise > 100 || (cfg.headings != 8 && cfg.headings != 16))
      throw std::invalid_argument("invalid noise or heading count");
    std::cout << std::setprecision(12);
    for (const auto& f : fixtures) {
      if (argv[1] == std::string(f.name)) {
        run(f, seed, cfg);
        return 0;
      }
    }
    throw std::invalid_argument("unknown scene");
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
