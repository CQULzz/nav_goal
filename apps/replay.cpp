#include "nav_goal/fusion.hpp"
#include "nav_goal/lattice.hpp"
#include "nav_goal/navigator.hpp"
#include "nav_goal/observation.hpp"
#include "replay_fixtures.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;
namespace fs = std::filesystem;
constexpr Vehicle car{2, 1.2, 2.5, true};
constexpr SensorConfig sensor{5.3, 2 * kPi};

struct Options {
  std::string scene{"D"};
  std::uint32_t seed{42}, steps{100};
  fs::path output{"build/replay"};
};

Options parse(int argc, char** argv) {
  Options cfg;
  for (int i = 1; i < argc; i += 2) {
    const std::string key = argv[i];
    if (i + 1 == argc) throw std::invalid_argument("missing argument for " + key);
    const std::string value = argv[i + 1];
    if (key == "--scene") cfg.scene = value;
    else if (key == "--output") cfg.output = value;
    else if (key == "--steps" || key == "--seed") {
      auto& n = key == "--steps" ? cfg.steps : cfg.seed;
      const auto end = value.data() + value.size();
      const auto result = std::from_chars(value.data(), end, n);
      if (result.ec != std::errc{} || result.ptr != end || (key == "--steps" && !n))
        throw std::invalid_argument("invalid " + key);
    } else throw std::invalid_argument("unknown argument " + key);
  }
  return cfg;
}

std::ofstream output(const fs::path& path) {
  std::ofstream stream;
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream.open(path);
  stream << std::fixed << std::setprecision(9);
  return stream;
}

// Hash the delivered measurement content, never the hidden world. FNV-1a,
// integer cell indices and fixed-point channels in a defined byte order.
std::uint64_t digest(const ObservationFrame& frame, const std::vector<CellIndex>& cells) {
  std::uint64_t value = 14695981039346656037ull;
  const auto add = [&](std::uint64_t n) {
    for (int i = 0; i < 8; ++i, n >>= 8) value = (value ^ (n & 255)) * 1099511628211ull;
  };
  for (std::size_t i = 0; i < cells.size(); ++i) {
    add(cells[i].i);
    add(cells[i].j);
    const auto& q = frame.samples[i].terrain;
    add(static_cast<unsigned>(q.status));
    add(q.cell.hard_obstacle);
    add(q.pivot_allowed);
    add(q.forbid_westward);
    for (double v : q.cell.score) add(std::llround(v * 1e9));
    for (double v : q.cell.precision) add(std::llround(v * 1e9));
  }
  return value;
}

// Distance to the nearest observed hard cell center on the forward ray.
// A missing reading is not evidence that the ray remains clear.
double wall_range(const ObservationFrame& frame) {
  const auto p = frame.pose;
  const double c = std::cos(p.yaw_rad), s = std::sin(p.yaw_rad);
  double nearest = sensor.range_m + 1;
  for (const auto& z : frame.samples) {
    if (!z.terrain.cell.hard_obstacle) continue;
    const double dx = z.x_m - p.x_m, dy = z.y_m - p.y_m;
    const double along = dx*c + dy*s;
    if (along > 0 && std::abs(dx*s - dy*c) < .1) nearest = std::min(nearest, along);
  }
  return nearest;
}

NavigationConfig settings() {
  NavigationConfig cfg;
  cfg.frontier.route.radius_m = 0;  // Exact lattice attachments only.
  cfg.frontier.headings = 0x55;
  cfg.frontier.rear_observation = sensor.fov_rad == 2 * kPi;
  cfg.frontier.distance_weight = 1.6;
  return cfg;
}

// Online side. Neither the scene identifier, its bounds nor the truth map
// enter this object. Only delivered samples can introduce new lattice sites.
struct Online {
  FusionMap fusion{{1, 0, 1, 1}};
  ObservedLattice lattice;
  Navigator navigator;
  std::set<CellIndex> seen;
  std::uint64_t hash{};
  std::size_t hubs{}, edges{};

  Online(Pose start, Pose goal)
      : lattice(fusion.snapshot().index(start.x_m, start.y_m), car), navigator(car, goal, settings()) {}

  Decision step(const ObservationFrame& frame, Gear gear, bool forced) {
    if (!fusion.integrate(frame).accepted) throw std::runtime_error("frame rejected");
    const auto map = fusion.consume().snapshot;
    std::vector<CellIndex> cells;
    for (const auto& s : frame.samples) {
      const auto cell = map.index(s.x_m, s.y_m);
      cells.push_back(cell);
      seen.insert(cell);
    }
    hash = digest(frame, cells);
    auto view = lattice.update(map, cells);
    hubs = view.graph.hubs().size();
    edges = view.graph.edges().size();
    if (!forced) return navigator.update(map, view, frame.pose, gear);

    // Explicit experimental initial condition. The same current-snapshot
    // sweep applies, including during the imposed part of the trajectory.
    Decision d;
    d.version = map.version();
    d.reason = "forced_prefix";
    d.local = local_step(map, car, frame.pose, gear, {{Action::Forward, 2, 0}}).motion;
    if (d.local.ok()) d.status = NavigationStatus::Move;
    return d;
  }

  void export_map(const fs::path& path) const {
    auto out = output(path);
    out << "i,j,kind\n";
    const auto map = fusion.snapshot();
    for (auto c : seen) {
      const auto q = map.at(c.i, c.j);
      const char* kind = q.cell.hard_obstacle ? "wall" :
          q.forbid_westward ? "slope" : q.pivot_allowed ? "free" : "valley";
      out << c.i << ',' << c.j << ',' << kind << '\n';
    }
  }
};

// Integrate independently from the reported T3 endpoint. Length is positive
// for both travel gears. A signed yaw change rotates the body in either gear.
Pose advance(Pose p, MotionPrimitive cmd) {
  const double yaw = p.yaw_rad + cmd.delta_yaw_rad;
  const double ds = cmd.action == Action::Reverse ? -cmd.length_m : cmd.length_m;
  if (cmd.delta_yaw_rad == 0) {
    p.x_m += ds * std::cos(p.yaw_rad);
    p.y_m += ds * std::sin(p.yaw_rad);
  } else {
    const auto radius = ds / cmd.delta_yaw_rad;
    p.x_m += radius * (std::sin(yaw) - std::sin(p.yaw_rad));
    p.y_m += radius * (std::cos(p.yaw_rad) - std::cos(yaw));
  }
  p.yaw_rad = wrap_yaw(yaw);
  return p;
}

void run(const Options& opt) {
  const auto mission = replay::mission(opt.scene);
  const replay::Truth world(opt.scene, opt.seed);
  Online online(mission.start, mission.goal);
  fs::create_directories(opt.output);
  auto trace = output(opt.output / (opt.scene + ".csv"));
  trace << "scene,seed,step,time_s,version,observed,frame_hash,hubs,edges,x,y,yaw,action,length,turn,"
           "end_x,end_y,end_yaw,reason,frontier_x,frontier_y,risky,known_ok,truth_ok,state,wall_m\n";
  Pose pose = mission.start;
  Gear gear = Gear::None;
  std::size_t pivots = 0, forced = 0, bad_known = 0, bad_truth = 0;
  double time = 0, forward = 0, reverse = 0;
  MotionConfig audit;
  audit.footprint.max_corner_step_m = .02;
  audit.footprint.max_translation_step_m = .02;
  audit.footprint.max_rotation_step_rad = .015;

  for (std::uint64_t step = 0;; ++step) {
    const auto frame = observe(world, pose, step + 1, time, sensor);
    auto decision = online.step(frame, gear, step < mission.forced_steps);
    const auto map = online.fusion.snapshot();
    if (decision.version != map.version()) throw std::runtime_error("stale decision");
    std::string state = "running", action = "stop";
    MotionPrimitive cmd;
    if (decision.status == NavigationStatus::Reached) state = "reached";
    else if (step == opt.steps) {
      state = "budget";
      decision.reason = "step_limit";
    } else if (decision.status == NavigationStatus::Stop) state = "stopped";
    else {
      if (!decision.local.ok() || decision.local.segments.size() != 1)
        throw std::runtime_error("invalid subgoal");
      cmd = decision.local.segments.front().primitive;
      action = cmd.action == Action::Forward ? "forward" :
               cmd.action == Action::Reverse ? "reverse" : "pivot";
    }

    const bool moving = state == "running";
    const Pose end = moving ? advance(pose, cmd) : pose;
    std::vector<MotionPrimitive> commands;
    if (moving) commands.push_back(cmd);
    const auto known = evaluate_motion(map, car, pose, commands, gear, {}, end);
    // The independent evaluator may veto the run, never suggest an action.
    const auto truth = evaluate_motion(world, car, pose, commands, gear, audit, end);
    bad_known += !known.ok();
    bad_truth += !truth.ok();
    trace << opt.scene << ',' << opt.seed << ',' << step << ',' << time << ',' << map.version()
          << ',' << frame.samples.size() << ',' << online.hash << ',' << online.hubs << ','
          << online.edges << ',' << pose.x_m << ',' << pose.y_m << ',' << pose.yaw_rad << ','
          << action << ',' << cmd.length_m << ',' << cmd.delta_yaw_rad << ',' << end.x_m << ','
          << end.y_m << ',' << end.yaw_rad << ',' << decision.reason << ',';
    if (decision.frontier) trace << decision.frontier->x_m << ',' << decision.frontier->y_m;
    else trace << "na,na";
    trace << ',' << decision.risky << ',' << known.ok() << ',' << truth.ok() << ',' << state << ',';
    const auto wall = wall_range(frame);
    if (wall <= sensor.range_m) trace << wall;
    else trace << "na";
    trace << '\n';
    if (bad_known || bad_truth || (moving && known.gear_out != decision.local.gear_out))
      throw std::runtime_error("trajectory audit failed at step " + std::to_string(step));

    if (!moving) {
      online.export_map(opt.output / (opt.scene + "_map.csv"));
      std::cout << "scene,seed,budget,steps,state,reason,forced_steps,forward_m,reverse_m,pivots,"
                   "version,goal_x,goal_y,goal_yaw,range_m,known_violations,truth_violations\n"
                << std::fixed << std::setprecision(9)
                << opt.scene << ',' << opt.seed << ',' << opt.steps << ',' << step << ',' << state
                << ',' << decision.reason << ',' << forced << ',' << forward << ',' << reverse
                << ',' << pivots << ',' << map.version() << ',' << mission.goal.x_m << ','
                << mission.goal.y_m << ',' << mission.goal.yaw_rad << ',' << sensor.range_m
                << ',' << bad_known << ',' << bad_truth << '\n';
      return;
    }
    forced += step < mission.forced_steps;
    if (cmd.action == Action::Forward) forward += cmd.length_m;
    else if (cmd.action == Action::Reverse) reverse += cmd.length_m;
    else ++pivots;
    time += cmd.action == Action::Pivot ? std::abs(cmd.delta_yaw_rad) / (kPi / 4) : cmd.length_m;
    std::vector<CellIndex> visited;
    for (const auto& sample : known.segments.front().samples) {
      const auto cell = map.index(sample.x_m, sample.y_m);
      if (visited.empty() || visited.back() != cell) visited.push_back(cell);
    }
    online.fusion.mark_visited(visited);
    pose = end;
    gear = known.gear_out;
  }
}
}  // namespace

int main(int argc, char** argv) {
  try {
    run(parse(argc, argv));
  } catch (const std::exception& e) {
    std::cerr << "replay: " << e.what() << '\n';
    return 1;
  }
}
