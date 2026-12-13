// T19. Each invocation owns exactly one cold mission, including the observation loop.
#include "nav_goal/dense.hpp"
#include "nav_goal/fusion.hpp"
#include "nav_goal/lattice.hpp"
#include "nav_goal/local.hpp"
#include "nav_goal/observation.hpp"
#include "nav_goal/route.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif

namespace {
using namespace nav_goal;
using Clock = std::chrono::steady_clock;
constexpr Vehicle car{2, 1.2, 2.5, true};
constexpr SensorConfig sensor{5.3, 2 * kPi};

int number(const std::string& s) {
  int n{};
  const auto r = std::from_chars(s.data(), s.data() + s.size(), n);
  if (r.ec != std::errc{} || r.ptr != s.data() + s.size() || n < 0)
    throw std::invalid_argument("expected non-negative integer");
  return n;
}

struct Options {
  int length, seed;
  std::string difficulty, planner;
  int expansions, steps, wall_ms;
};

double cpu_us() {
#ifdef _WIN32
  // MSVC std::clock measures wall time.
  FILETIME create{}, exit{}, kernel{}, user{};
  if (!GetProcessTimes(GetCurrentProcess(), &create, &exit, &kernel, &user))
    throw std::runtime_error("process CPU clock unavailable");
  const auto ticks = [](FILETIME t) {
    return (static_cast<std::uint64_t>(t.dwHighDateTime) << 32) + t.dwLowDateTime;
  };
  return (ticks(kernel) + ticks(user)) / 10.;
#else
  const auto ticks = std::clock();
  if (ticks == std::clock_t(-1)) throw std::runtime_error("process CPU clock unavailable");
  return ticks * 1e6 / CLOCKS_PER_SEC;
#endif
}

std::string peak_rss() {
#ifdef __linux__
  // ru_maxrss may include the Python launcher's high-water mark before exec.
  // VmHWM describes the address space of the measured executable.
  std::ifstream status("/proc/self/status");
  std::string label;
  while (status >> label) {
    if (label == "VmHWM:") {
      std::string value, unit;
      if (status >> value >> unit && unit == "kB") return value;
      break;
    }
    std::string rest;
    std::getline(status, rest);
  }
#endif
  return "na";
}

struct Duration {
  double wall{}, cpu{};
};

struct Timer {
  Clock::time_point start{Clock::now()};
  double cpu{cpu_us()};

  double wall_us() const {
    return std::chrono::duration<double, std::micro>(Clock::now() - start).count();
  }
  double add(Duration& sum) const {
    sum.cpu += cpu_us() - cpu;
    const double wall = wall_us();
    sum.wall += wall;
    return wall;
  }
};

// Truth is held only by the sensor and the independent execution check.
// The narrow strip only admits longitudinal headings. A single wide pocket
// permits pivots. Both position and traversal scores vary with the paired seed.
struct Corridor final : TerrainMap {
  int width, bay;
  std::uint32_t seed;
  explicit Corridor(const Options& o)
      : width(5 * o.length),
        bay(5 * ((o.difficulty == "near" ? o.length - 10 : 6) +
                 (o.difficulty == "near" ? -2 : 2) * (o.seed % 3))),
        seed(o.seed) {}

  double resolution_m() const override { return .2; }
  int cells_per_meter() const override { return 5; }
  TerrainQuery at(int i, int j) const override {
    const bool pocket = std::abs(i - bay) <= 8;
    const bool clear = i >= 0 && i < width && std::abs(j - 20) <= (pocket ? 8 : 4);
    TerrainQuery q;
    q.source = TerrainSource::Synthetic;
    q.status = clear ? TerrainStatus::Known : TerrainStatus::HardObstacle;
    q.cell.visit = Visit::Scanned;
    q.cell.precision.fill(100);
    q.cell.hard_obstacle = !clear;
    if (!clear) return q;
    const auto hash = seed * 2654435761u + std::uint32_t(i) * 2246822519u;
    const auto score = (104 + (hash >> 29)) / 128.;
    q.pivot_allowed = pocket;
    if (pocket) q.cell.score.fill(score);
    else q.cell.score[0] = q.cell.score[4] = score;
    return q;
  }
};

struct Stats {
  Duration total, sensing, build, maintain, query, local, audit;
  std::vector<double> latencies;
  std::string state{"failed"}, reason;
  int steps{}, pivots{}, blocked{};
  std::size_t expanded{};
  double sim_s{}, sim_m{}, reverse{}, retreat{}, cost{};

  void print(const Options& o, int bay) const {
    const auto peak = peak_rss();
    std::cout << "size_m,difficulty,seed,bay_x_m,planner,compiler,build_type,expansion_limit,"
                 "step_limit,wall_limit_ms,state,reason,steps,queries,replans,blocked_replans,"
                 "expanded,pivots,sim_s,sim_m,reverse_m,retreat_m,cost,peak_rss_kib";
    for (auto name : {"total", "sensing", "build", "maintain", "query", "local", "audit"})
      std::cout << ',' << name << "_wall_us," << name << "_cpu_us";
    std::cout << ",query_samples_us\n" << std::fixed << std::setprecision(6)
              << o.length << ',' << o.difficulty << ',' << o.seed << ',' << (bay + .5) / 5
              << ',' << o.planner << ',' << BENCH_COMPILER << ',' << BENCH_BUILD << ','
              << o.expansions << ',' << o.steps << ',' << o.wall_ms << ',' << state << ','
              << reason << ',' << steps << ',' << latencies.size() << ','
              << (latencies.empty() ? 0 : latencies.size() - 1) << ',' << blocked << ','
              << expanded << ',' << pivots << ',' << sim_s << ',' << sim_m << ',' << reverse
              << ',' << retreat << ',' << cost << ',' << peak;
    for (auto d : {total, sensing, build, maintain, query, local, audit})
      std::cout << ',' << d.wall << ',' << d.cpu;
    std::cout << ',';
    for (std::size_t i = 0; i < latencies.size(); ++i)
      std::cout << (i ? "|" : "") << latencies[i];
    std::cout << '\n';
  }
};

// Identical subgoal, gear, motion prices, lattice spacing, axial actions,
// expansion limit and refresh policy. No world geometry passes this boundary.
std::vector<MotionPrimitive> plan(const MapSnapshot& map, const RepairView* graph,
                                  Pose pose, Pose goal, Gear gear, int limit, Stats& stats) {
  if (!check_pose(map, car, goal).ok()) {
    // For the straight corridor use a one-stride sensor-local subgoal.
    const double bearing = std::atan2(goal.y_m - pose.y_m, goal.x_m - pose.x_m);
    goal = {pose.x_m + 2 * std::cos(bearing), pose.y_m + 2 * std::sin(bearing), bearing};
  }
  if (graph) {
    RouteConfig cfg;
    cfg.radius_m = 0;
    cfg.max_expansions = limit;
    auto path = search_route(map, graph->graph, car, pose, goal, gear, cfg);
    stats.expanded += path.expanded;
    if (path.verdict == Verdict::Timeout) stats.state = "timeout";
    if (!path.ok()) stats.reason = path.reason();
    return path.commands();
  }
  DenseConfig cfg;
  cfg.spacing_m = 2;
  cfg.cardinal_only = true;
  cfg.max_expansions = limit;
  auto path = search_dense(map, {-512, -512, 512, 512}, car, pose, goal, gear, cfg);
  stats.expanded += path.expanded;
  if (path.verdict == Verdict::Timeout) stats.state = "timeout";
  if (!path.ok()) stats.reason = path.reason();
  std::vector<MotionPrimitive> commands;
  for (const auto& edge : path.edges)
    for (const auto& s : edge.segments) commands.push_back(s.primitive);
  return commands;
}

void mission(const Options& o, const Corridor& truth, const Timer& timer, Stats& s) {
  const Pose goal{o.length - 3.9, 4.1, kPi};
  Pose p{2.1, 4.1, 0};
  Gear gear = Gear::None;
  FusionMap fusion({1, 0, 1, 1});
  std::optional<ObservedLattice> lattice;
  std::optional<RepairView> graph;
  std::vector<MotionPrimitive> path;
  MotionConfig audit;
  audit.footprint.max_translation_step_m = audit.footprint.max_corner_step_m = .02;
  audit.footprint.max_rotation_step_rad = .015;
  int age = 0;
  for (;;) {
    if (timer.wall_us() >= 1000. * o.wall_ms) {
      s.state = "timeout";
      s.reason = "wall_limit";
      return;
    }
    if (std::hypot(goal.x_m - p.x_m, goal.y_m - p.y_m) <= .05 &&
        std::abs(shortest_yaw_delta(goal.yaw_rad, p.yaw_rad)) <= .02) {
      s.state = s.reason = "reached";
      return;
    }
    if (s.steps >= o.steps) {
      s.reason = "step_limit";
      return;
    }

    Timer scan;
    const auto frame = observe(truth, p, s.steps + 1, s.sim_s, sensor);
    if (!fusion.integrate(frame).accepted) throw std::runtime_error("frame rejected");
    const auto map = fusion.consume().snapshot;
    scan.add(s.sensing);

    if (o.planner == "sparse") {
      Timer update;
      if (!lattice) lattice.emplace(map.index(p.x_m, p.y_m), car);
      std::vector<CellIndex> cells;
      for (const auto& z : frame.samples) cells.push_back(map.index(z.x_m, z.y_m));
      graph = lattice->update(map, cells);
      update.add(s.steps ? s.maintain : s.build);
    }

    // On a failed local recheck, drop the stale tail and retry once without
    // advancing. Never use the evaluator to choose the next edge.
    LocalStep step;
    for (int attempt = 0; attempt < 2; ++attempt) {
      if (path.empty() || age >= 8) {
        Timer query;
        path = plan(map, graph ? &*graph : nullptr, p, goal, gear, o.expansions, s);
        s.latencies.push_back(query.add(s.query));
        if (path.empty()) {
          if (s.reason.empty()) s.reason = "empty_path";
          return;
        }
        age = 0;
      }
      Timer local;
      step = local_step(map, car, p, gear, path);
      path = std::move(step.remaining);
      local.add(s.local);
      if (step.motion.ok()) break;
      if (attempt == 1) {
        s.reason = "local_blocked";
        return;
      }
      ++s.blocked;
      path.clear();
    }

    Timer check;
    const auto& m = step.motion;
    const auto cmd = m.segments.at(0).primitive;
    if (!evaluate_motion(truth, car, p, {cmd}, gear, audit, m.end).ok()) {
      s.reason = "invalid_trajectory";
      check.add(s.audit);
      return;
    }
    check.add(s.audit);

    Timer advance;
    s.cost += m.cost.total();
    s.sim_m += cmd.length_m;
    s.sim_s += cmd.length_m + std::abs(cmd.delta_yaw_rad) / (kPi / 4);
    s.retreat += std::max(0., p.x_m - m.end.x_m);
    if (cmd.action == Action::Reverse) s.reverse += cmd.length_m;
    if (cmd.action == Action::Pivot) ++s.pivots;
    p = m.end;
    gear = m.gear_out;
    ++s.steps;
    ++age;
    std::vector<CellIndex> visits;
    for (auto q : m.segments.front().samples) {
      auto c = map.index(q.x_m, q.y_m);
      if (visits.empty() || c != visits.back()) visits.push_back(c);
    }
    fusion.mark_visited(visits);
    advance.add(s.local);
  }
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 8) throw std::invalid_argument(
        "expected SIZE near|far SEED sparse|dense EXPANSIONS STEPS WALL_MS");
    const Options o{number(argv[1]), number(argv[3]), argv[2], argv[4],
                    number(argv[5]), number(argv[6]), number(argv[7])};
    if (o.length < 30 || o.length > 200 || o.length % 2 ||
        (o.difficulty != "near" && o.difficulty != "far") ||
        (o.planner != "sparse" && o.planner != "dense"))
      throw std::invalid_argument("unsupported corridor or planner");
    Stats stats;
    const Corridor world(o);
    Timer timer;
    mission(o, world, timer, stats);
    timer.add(stats.total);
    if (stats.total.wall >= o.wall_ms * 1000.) {
      stats.state = "timeout";
      stats.reason = "wall_limit";
    }
    stats.print(o, world.bay);
  } catch (const std::exception& e) {
    std::cerr << "benchmark: " << e.what() << '\n';
    return 1;
  }
}
