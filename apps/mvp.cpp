#include "nav_goal/dense.hpp"
#include "nav_goal/route.hpp"
#include "nav_goal/sparsify.hpp"

#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;
namespace fs = std::filesystem;

struct Case {
  const char* name;
  SceneId scene;
  Pose start, goal;
};
constexpr Pose blind{14.9, 24.1, kPi / 2}, south{14.9, 4.1, -kPi / 2};
constexpr Case cases[] = {
    {"A", SceneId::A, {4.1, 6.1, 0}, {24.1, 20.1, kPi / 2}},
    {"B", SceneId::B, {9.1, 15.1, 0}, {21.1, 15.1, 0}},
    {"C", SceneId::C, blind, south},
    {"C_exit", SceneId::CExit, blind, south},
    {"C_no_bay", SceneId::CNoBay, blind, south},
    {"D", SceneId::D, {14.9, 6.1, kPi / 2}, {32.1, 35.1, kPi / 2}}};
const Vehicle car{2, 1.2, 2.5, true};

std::ofstream csv(const fs::path& dir, const char* file, const char* header) {
  std::ofstream stream;
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  stream.open(dir / file);
  stream << header << '\n' << std::fixed << std::setprecision(9);
  return stream;
}

struct Files {
  std::ofstream metrics, terrain, hubs, edges, trace;

  explicit Files(const fs::path& dir)
      : metrics(csv(dir, "mvp.csv", "scene,start_x,start_y,start_yaw,goal_x,goal_y,goal_yaw,hubs,edges,"
                   "sparse,sparse_reason,sparse_cost,sparse_expanded,dense,dense_reason,dense_cost,"
                   "dense_expanded,commands,halton_samples")),
        terrain(csv(dir, "terrain.csv", "scene,x,y,width,height,kind")),
        hubs(csv(dir, "hubs.csv", "scene,id,x,y,mask")),
        edges(csv(dir, "edges.csv", "scene,from,to")),
        trace(csv(dir, "trace.csv", "scene,planner,leg,segment,action,x,y,yaw")) {}
};

std::string kind(const TerrainQuery& q) {
  if (q.cell.hard_obstacle) return "wall";
  if (q.forbid_westward) return "slope";
  return q.pivot_allowed ? "grass" : "corridor";
}

// Encode runs of identical rows directly from the generated scene.
void write_terrain(std::ostream& out, const char* name, const Scene& world) {
  const double r = Scene::kResolutionM;
  for (int y = 0; y < world.height();) {
    int top = y + 1;
    while (top < world.height()) {
      int i = 0;
      while (i < world.width() && kind(world.at(i, y)) == kind(world.at(i, top))) ++i;
      if (i < world.width()) break;
      ++top;
    }
    for (int x = 0; x < world.width();) {
      const auto type = kind(world.at(x, y));
      int right = x + 1;
      while (right < world.width() && kind(world.at(right, y)) == type) ++right;
      out << name << ',' << x*r << ',' << y*r << ',' << (right-x)*r << ',' << (top-y)*r << ',' << type << '\n';
      x = right;
    }
    y = top;
  }
}

// Independently integrate both planners from the same initial pose and price
// their actual commands on the same map, including shifts across boundaries.
template<class Legs, class Motion>
double playback(std::ostream& out, const Case& c, const Scene& world, const char* planner,
                const Legs& legs, Motion extract) {
  Pose p = c.start;
  Gear gear = Gear::None;
  std::size_t step = 0, leg = 0;
  double cost = 0;
  for (const auto& item : legs) {
    const auto& edge = extract(item);
    std::vector<MotionPrimitive> commands;
    for (const auto& segment : edge.segments) commands.push_back(segment.primitive);
    auto check = evaluate_motion(world, car, p, commands, gear, {}, edge.end);
    if (!check.ok() || edge.gear_in != gear || check.gear_out != edge.gear_out)
      throw std::runtime_error("invalid route junction");
    for (const auto& seg : check.segments) {
      const auto a = seg.primitive.action;
      const char action = a == Action::Forward ? 'F' : a == Action::Reverse ? 'R' : 'P';
      for (const auto& sample : seg.samples)
        out << c.name << ',' << planner << ',' << leg << ',' << step << ',' << action << ','
            << sample.x_m << ',' << sample.y_m << ',' << sample.yaw_rad << '\n';
      ++step;
    }
    p = check.end;
    gear = check.gear_out;
    cost += check.cost.total();
    ++leg;
  }
  if (!evaluate_motion(world, car, p, {}, gear, {}, c.goal).ok())
    throw std::runtime_error("playback did not reach goal");
  return cost;
}

void run(const Case& c, Files& f, const SparseConfig& cfg) {
  const Scene world(c.scene, 42);
  write_terrain(f.terrain, c.name, world);
  const auto built = build_sparse(world, car, cfg);
  const auto& graph = built.graph;
  for (HubId i = 0; i < graph.hubs().size(); ++i) {
    const auto& h = graph.hubs()[i];
    f.hubs << c.name << ',' << i << ',' << h.site.x_m << ',' << h.site.y_m << ',' << unsigned(h.seed.component) << '\n';
  }
  for (const auto& e : graph.edges()) f.edges << c.name << ',' << e.from << ',' << e.to << '\n';
  const auto sparse = search_route(world, graph, car, c.start, c.goal);
  const auto dense = search_dense(world, car, c.start, c.goal);
  auto& out = f.metrics;
  out << c.name << ',' << c.start.x_m << ',' << c.start.y_m << ',' << c.start.yaw_rad << ','
      << c.goal.x_m << ',' << c.goal.y_m << ',' << c.goal.yaw_rad << ','
      << graph.hubs().size() << ',' << graph.edges().size() << ','
      << verdict_name(sparse.verdict) << ',' << sparse.reason() << ',';
  if (sparse.ok()) {
    const auto cost = playback(f.trace, c, world, "sparse", sparse.legs,
                               [](const RouteLeg& leg) -> const MotionResult& { return leg.motion; });
    if (std::abs(cost - sparse.cost) > 1e-8) throw std::runtime_error("cost mismatch");
    out << cost;
  } else out << "na";
  out << ',' << sparse.expanded << ',' << verdict_name(dense.verdict) << ',' << dense.reason() << ',';
  if (dense.ok()) out << playback(f.trace, c, world, "dense", dense.edges,
                                  [](const MotionResult& m) -> const MotionResult& { return m; });
  else out << "na";
  out << ',' << dense.expanded << ',' << sparse.commands().size() << ',' << cfg.halton_samples << std::endl;
  std::cout << c.name << " static replay: " << graph.hubs().size() << " hubs, " << graph.edges().size()
            << " roads, sparse " << verdict_name(sparse.verdict) << " (" << sparse.reason()
            << "), dense " << verdict_name(dense.verdict) << " (" << dense.reason() << ")" << std::endl;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc != 3 && argc != 4) throw std::invalid_argument("usage: mvp all|A|B|C|C_exit|C_no_bay|D OUTPUT_DIR [HALTON_SAMPLES]");
    SparseConfig cfg;
    if (argc == 4) {
      const std::string n(argv[3]);
      const auto end = n.data() + n.size();
      const auto parsed = std::from_chars(n.data(), end, cfg.halton_samples);
      if (parsed.ec != std::errc{} || parsed.ptr != end)
        throw std::invalid_argument("expected a nonnegative number of samples");
    }
    const std::string name(argv[1]);
    const fs::path dir(argv[2]);
    std::vector<Case> selected;
    for (const auto& c : cases) if (name == "all" || name == c.name) selected.push_back(c);
    if (selected.empty()) throw std::invalid_argument("unknown scene");
    fs::create_directories(dir);
    Files files(dir);
    for (const auto& c : selected) run(c, files, cfg);
    for (auto file : {&files.metrics, &files.terrain, &files.hubs, &files.edges, &files.trace}) file->close();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
