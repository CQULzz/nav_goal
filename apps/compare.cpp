#include "nav_goal/baselines.hpp"
#include "nav_goal/fusion.hpp"
#include "nav_goal/observation.hpp"

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;
using Clock = std::chrono::steady_clock;
constexpr Vehicle car{2, 1.2, 2.5, true};
constexpr SensorConfig sensor{5.3, 2*kPi};
constexpr std::size_t budget = 5000, steps = 100;
constexpr double north = kPi/2;
constexpr unsigned seed = 42;

struct Task {
  char id;
  SceneId world;
  Pose start, goal, a, b;  // Ordered probe, and the opposite displacement at the same heading.
};
constexpr Task tasks[] = {
    {'A', SceneId::A, {4.1,14.1,0}, {24.1,14.1,0}, {10.1,14.1,0}, {14.1,14.1,0}},
    {'B', SceneId::B, {8.1,12.1,0}, {22.1,12.1,0}, {12.1,12.1,0}, {16.1,12.1,0}},
    {'C', SceneId::C, {14.9,24.1,north}, {14.9,4.1,3*north}, {14.9,18.1,north}, {14.9,14.1,north}},
    {'D', SceneId::D, {14.9,6.1,north}, {32.9,36.1,north}, {18.9,6.1,0}, {22.9,6.1,0}}};

struct Metrics {
  std::string state{"reached"}, reason{"ok"}, hash{"truth"};
  std::size_t moves{}, invalid{}, required{}, kept{}, false_links{}, unobserved{};
  double cost{}, reverse{}, ms{};
};

double elapsed(Clock::time_point t) {
  return std::chrono::duration<double, std::milli>(Clock::now()-t).count();
}

// Hash the complete fused, observed map, not the last sensor packet.
std::string digest(const MapSnapshot& map, const std::set<CellIndex>& cells) {
  std::uint64_t h = 14695981039346656037ull;
  const auto add = [&](std::uint64_t n) {
    for (int i = 0; i < 8; ++i, n >>= 8) h = (h ^ (n & 255)) * 1099511628211ull;
  };
  for (auto c : cells) {
    const auto q = map.at(c.i,c.j);
    add(c.i); add(c.j); add(static_cast<unsigned>(q.status));
    add(q.cell.hard_obstacle); add(q.pivot_allowed); add(q.forbid_westward);
    add(static_cast<unsigned>(q.cell.visit));
    for (double s : q.cell.score) add(std::llround(s*1e9));
    for (double p : q.cell.precision) add(std::llround(p*1e9));
  }
  return std::to_string(h);
}

MotionResult audit(const TerrainMap& truth, Pose from, Pose to,
                   const std::vector<MotionPrimitive>& cmds, Gear gear = Gear::None) {
  MotionConfig cfg;
  cfg.footprint.max_translation_step_m = cfg.footprint.max_corner_step_m = .02;
  cfg.footprint.max_rotation_step_rad = .015;
  return evaluate_motion(truth, car, from, cmds, gear, cfg, to);
}

// A fresh instance per policy, mode and task. No scene ID or truth access.
struct Online {
  FusionMap fusion{{1,0,1,1}};
  std::set<CellIndex> seen;
  ObservedLattice lattice;
  ObservedLattice::SiteFilter keep;
  NavigationConfig cfg;
  Navigator nav;
  RepairView view{Roadmap(), {}, {}, {}, 0};

  Online(Baseline policy, Pose start, Pose goal)
      : lattice(cell(start), car), keep(site_filter(policy, cell(start), cell(goal))),
        cfg(baseline_config(policy, budget)), nav(car, goal, cfg) {}

  CellIndex cell(Pose p) const { return fusion.snapshot().index(p.x_m, p.y_m); }

  void ingest(const ObservationFrame& frame) {
    if (!fusion.integrate(frame).accepted) throw std::runtime_error("measurement rejected");
    const auto map = fusion.consume().snapshot;
    std::vector<CellIndex> cells;
    for (const auto& sample : frame.samples) {
      cells.push_back(map.index(sample.x_m, sample.y_m));
      seen.insert(cells.back());
    }
    view = lattice.update(map, cells, keep);
  }
};

// Evaluate the same two ordered channels after the online run, without
// changing any decisions. The reference is computed separately on truth.
void probe(const Task& t, const TerrainMap& truth, const Online* online, Metrics& r,
           bool frame) {
  const auto settings = baseline_config(Baseline::Dense, budget).frontier;
  const Roadmap empty;
  for (bool back : {false, true}) {
    const auto a = back ? t.b : t.a, b = back ? t.a : t.b;
    const auto ref = settings.solve(truth, empty, car, a, b, Gear::None, settings.route);
    if ((!ref.ok() && ref.failure != RouteFailure::NoPath) ||
        (ref.ok() && !audit(truth, a, b, ref.commands()).ok()))
      throw std::runtime_error("uncertified channel reference");
    r.required += ref.ok();
    if (!online) { r.kept += ref.ok(); continue; }
    const auto map = online->fusion.snapshot();
    const auto& f = online->cfg.frontier;
    const auto begin = Clock::now();
    const auto q = f.solve(map, online->view.graph, car, a, b, Gear::None, f.route);
    if (frame) r.ms += elapsed(begin);
    if (ref.ok() && !evaluate_motion(map, car, a, ref.commands(), Gear::None, {}, b).ok())
      ++r.unobserved;
    if (q.ok()) {
      const auto check = audit(truth, a, b, q.commands());
      if (!ref.ok()) ++r.false_links;
      if (!check.ok() || !ref.ok()) ++r.invalid;
      else {
        ++r.kept;
        if (frame) {
          r.cost += q.cost;
          for (auto cmd : q.commands()) {
            ++r.moves;
            if (cmd.action == Action::Reverse) r.reverse += cmd.length_m;
          }
        }
      }
    } else if (frame && ref.ok()) {
      r.state = "miss"; r.reason = q.reason();
    }
  }
}

Metrics run(const Task& t, const TerrainMap& truth, Baseline method, bool frame) {
  Metrics r;
  const auto init = Clock::now();
  Online online(method, frame ? t.a : t.start, frame ? t.b : t.goal);
  r.ms = elapsed(init);
  if (frame) {
    const Pose mid{(t.a.x_m+t.b.x_m)/2, (t.a.y_m+t.b.y_m)/2, t.a.yaw_rad};
    auto scan = observe(truth, mid, 1, 0, sensor);
    const auto start = Clock::now();
    online.ingest(scan);
    r.ms += elapsed(start);
  } else {
    Pose at = t.start;
    Gear gear = Gear::None;
    for (;;) {
      const auto scan = observe(truth, at, r.moves+1, static_cast<double>(r.moves), sensor);
      const auto begin = Clock::now();
      online.ingest(scan);
      const auto map = online.fusion.snapshot();
      const auto d = online.nav.update(map, online.view, at, gear);
      r.ms += elapsed(begin);
      if (d.status == NavigationStatus::Reached) break;
      if (d.status == NavigationStatus::Stop) {
        r.state = "stopped"; r.reason = d.reason; break;
      }
      if (r.moves == steps) { r.state = "budget"; r.reason = "step_limit"; break; }
      if (!d.local.ok() || d.local.segments.size() != 1 || d.version != map.version())
        throw std::runtime_error("invalid local step");
      const auto cmd = d.local.segments.front().primitive;
      const auto check = audit(truth, at, d.local.end, {cmd}, gear);
      if (!check.ok() || check.gear_out != d.local.gear_out) { ++r.invalid; break; }
      ++r.moves;
      r.cost += d.local.cost.total();
      if (cmd.action == Action::Reverse) r.reverse += cmd.length_m;
      at = d.local.end;
      gear = d.local.gear_out;
      const auto mark = Clock::now();
      std::vector<CellIndex> visited;
      for (auto p : d.local.segments.front().samples) visited.push_back(map.index(p.x_m,p.y_m));
      online.fusion.mark_visited(visited);
      r.ms += elapsed(mark);
    }
  }
  r.hash = digest(online.fusion.snapshot(), online.seen);
  probe(t, truth, &online, r, frame);
  if (r.invalid) { r.state = "invalid"; r.reason = "audit"; }
  return r;
}

Metrics oracle(const Task& t, const TerrainMap& truth) {
  Metrics r;
  const auto cfg = baseline_config(Baseline::Dense, budget).frontier;
  const auto begin = Clock::now();
  const auto q = cfg.solve(truth, Roadmap{}, car, t.start, t.goal, Gear::None, cfg.route);
  r.ms = elapsed(begin);
  if (q.ok()) {
    if (!audit(truth, t.start, t.goal, q.commands()).ok())
      throw std::runtime_error("invalid oracle path");
    r.cost = q.cost;
    for (auto cmd : q.commands()) {
      ++r.moves;
      if (cmd.action == Action::Reverse) r.reverse += cmd.length_m;
    }
  } else { r.state = "miss"; r.reason = q.reason(); }
  probe(t, truth, nullptr, r, false);
  return r;
}

void emit(const Task& t, const char* mode, const char* policy, const Metrics& m) {
  std::cout << t.id << ',' << seed << ',' << mode << ',' << policy << ',' << m.hash << ','
            << m.state << ',' << m.reason << ',' << m.kept << ',' << m.required << ','
            << m.false_links << ',' << m.unobserved << ',' << m.invalid << ',' << m.moves
            << ',' << m.cost << ',' << m.reverse << ',' << m.ms << ',' << budget << ',' << steps
            << std::endl;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    const bool quick = argc == 2 && std::string(argv[1]) == "--quick";
    if (argc != 1 && !quick) throw std::invalid_argument("usage: compare [--quick]");
    std::cout << "scene,seed,mode,policy,map_hash,state,reason,kept,required,false_links,"
                 "unobserved,invalid,steps,cost,reverse_m,planner_ms,expansion_limit,step_limit\n"
              << std::setprecision(12);
    for (const auto& task : tasks) {
      Scene scene(task.world, seed);
      SceneMap truth(scene);
      const bool full = !quick || task.id == 'A';
      for (const auto& method : {std::pair{"dense",Baseline::Dense}, {"mean2d",Baseline::Mean2D},
                                {"max2d",Baseline::Max2D}, {"xytheta",Baseline::XYTheta}}) {
        emit(task, "frame", method.first, run(task, truth, method.second, true));
        if (full) emit(task, "loop", method.first, run(task, truth, method.second, false));
      }
      if (full) emit(task, "oracle", "truth_dense", oracle(task, truth));
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
