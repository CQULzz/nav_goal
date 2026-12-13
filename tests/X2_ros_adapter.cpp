#include "nav_goal_ros/adapter.hpp"
#include "nav_goal/observation.hpp"
#include "replay_fixtures.hpp"

#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace {
using namespace nav_goal;
using nav_goal_ros::Adapter;
using nav_goal_ros::Input;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

bool near(double a, double b) { return std::abs(a - b) < 1e-8; }

constexpr std::int64_t now = 1700000000123456789LL;
Input probe() {
  Input f;
  f.frame_id = "map";
  f.sec = 1700000000;
  f.nanosec = 123456789;
  f.frame_seq = 1;
  f.pose = {1.1, -2.1, kPi/2};
  f.goal = {1.1, 1.9, kPi/2};
  f.body_coordinates = f.body_headings = true;
  f.cells.push_back({2, 1, {0, .1, .2, .3, .4, .5, .6, .7}, 0xfd, false, true, true});
  return f;
}

void registration() {
  for (bool body_xy : {true, false}) for (bool body_yaw : {true, false}) {
    Adapter adapter;
    auto f = probe();
    f.body_coordinates = body_xy;
    f.body_headings = body_yaw;
    CHECK(adapter.step(f, now).accepted);
    const auto map = adapter.snapshot();
    const auto q = body_xy ? map.at(0, -1) : map.at(10, 5);
    CHECK(q.status == TerrainStatus::Known && q.pivot_allowed && q.forbid_westward);
    CHECK(q.source == TerrainSource::Observation);
    for (int k = 0; k < 8; ++k) {
      const int j = (k + (body_yaw ? 2 : 0)) % 8;
      CHECK(q.cell.precision[j] == (k == 1 ? 0 : 1));
      CHECK(near(q.cell.score[j], k == 1 ? 0 : k / 10.));
    }
  }
  Adapter adapter;
  auto f = probe();
  f.body_coordinates = false;
  f.pose.yaw_rad = kPi/8;
  f.cells.push_back({-.1, .1, {}, 0, true, false, false});
  f.cells.push_back({-.1, -.1, {}, 0, false, false, false});
  CHECK(adapter.step(f, now).accepted);
  const auto map = adapter.snapshot();
  const auto q = map.at(10, 5);
  CHECK(near(q.cell.score[0], .35) && q.cell.precision[0] == 1);
  CHECK(q.cell.precision[1] == 0 && q.cell.precision[2] == 0);
  CHECK(map.at(-1, 0).status == TerrainStatus::HardObstacle);
  CHECK(map.at(-1, -1).status == TerrainStatus::Unknown);
  std::cout << "axes=4 bins=8 fractional_mask=ok hard_unknown=ok\n";
}

void admission() {
  Adapter adapter;
  const auto reject = [&](Input f, std::int64_t t, const char* why) {
    const auto before = adapter.snapshot().version();
    const auto r = adapter.step(f, t);
    CHECK(!r.accepted && r.decision.reason == why);
    CHECK(r.decision.local.segments.empty() && r.decision.version == before);
    CHECK(adapter.snapshot().version() == before);
  };
  auto f = probe();
  reject(f, now + 500000001, "stale");
  reject(f, now - 1, "future");
  f.schema_version = 2;
  reject(f, now, "schema");
  f = probe();
  f.frame_id = "odom";
  reject(f, now, "frame_id");
  f = probe();
  f.nanosec = 1000000000;
  reject(f, now, "stamp");
  f = probe();
  f.gear = 3;
  reject(f, now, "gear");
  f = probe();
  f.goal.yaw_rad = std::numeric_limits<double>::infinity();
  reject(f, now, "pose");
  f = probe();
  f.cells.clear();
  reject(f, now, "empty");
  f = probe();
  CHECK(adapter.step(f, now + 500000000).accepted);
  CHECK(adapter.snapshot().version() == 1);
  ++f.nanosec;
  reject(f, now + 1, "sequence");
  ++f.frame_seq;
  --f.nanosec;
  reject(f, now + 1, "order");
  ++f.nanosec;
  f.goal.x_m += 1;
  reject(f, now + 1, "goal");
  f.goal = probe().goal;
  f.cells.front().hard_obstacle = true;
  f.cells.emplace_back().scores[7] = std::numeric_limits<double>::quiet_NaN();
  reject(f, now + 1, "cell");
  f.cells.back().scores[7] = 1.01;
  reject(f, now + 1, "cell");
  f.cells.back().scores[7] = 0;
  f.cells.back().x_m = 1e100;
  reject(f, now + 1, "cell");
  f.cells.pop_back();
  CHECK(adapter.snapshot().at(0, -1).status == TerrainStatus::Known);
  CHECK(adapter.step(f, now + 1).accepted);
  CHECK(adapter.snapshot().at(0, -1).status == TerrainStatus::HardObstacle);
  std::cout << "age_limit_ns=500000000 skew_ns=1 ordering=ok rejected_atomic=ok\n";
}

void feedback() {
  const auto mission = replay::mission("C");
  const auto pose = mission.start;
  const replay::Truth world("C", 42);
  Input f;
  f.frame_id = "map";
  f.pose = pose;
  f.goal = mission.goal;
  for (const auto& z : observe(world, pose, 1, 0, {5.3, 2*kPi}).samples) {
    const auto& q = z.terrain;
    f.cells.push_back({z.x_m, z.y_m, q.cell.score, 0xff, q.cell.hard_obstacle,
                       q.pivot_allowed, q.forbid_westward});
  }
  Adapter defaults;
  CHECK(defaults.step(f, 0).decision.status == NavigationStatus::Stop);
  for (const bool wrong_gear : {false, true}) {
    Adapter adapter({500, true, true});
    auto request = f;
    const auto first = adapter.step(request, 0);
    CHECK(first.decision.status == NavigationStatus::Move);
    const auto center = adapter.snapshot().index(pose.x_m, pose.y_m);
    const auto visit = [&] { return adapter.snapshot().at(center.i, center.j).cell.visit; };
    CHECK(visit() == Visit::Scanned);
    ++request.nanosec;
    ++request.frame_seq;
    request.pose = first.decision.local.end;
    request.gear = 2;
    CHECK(!adapter.step(request, 500000002).accepted);
    CHECK(visit() == Visit::Scanned);
    if (wrong_gear) request.gear = 1;
    else request.pose = pose;
    CHECK(adapter.step(request, 1).accepted);
    CHECK(visit() == Visit::Scanned);
  }
  std::cout << "rear_default=off unconfirmed_visits=0\n";
}

// Feed only finite-range measurements. Expected actions come from archived
// traces, never from a second call to the adapter or the current replay binary.
void replay_trace(const std::string& name, const std::string& path, int rows) {
  std::ifstream csv(std::string(SOURCE_ROOT) + "/" + path);
  std::string line;
  CHECK(std::getline(csv, line));
  const auto mission = replay::mission(name);
  const replay::Truth sensor_world(name, 42);
  Adapter adapter({500, true, true});
  Pose pose = mission.start;
  Gear gear = Gear::None;
  int n = 0, changes = 0;
  double elapsed = 0;
  while (std::getline(csv, line)) {
    std::istringstream stream(line);
    std::vector<std::string> col;
    for (std::string s; std::getline(stream, s, ','); ) col.push_back(s);
    CHECK(col.size() == 26 && col[0] == name && std::stoi(col[2]) == n);
    CHECK(near(std::stod(col[3]), elapsed));
    CHECK(near(pose.x_m, std::stod(col[9])) && near(pose.y_m, std::stod(col[10])));
    CHECK(near(pose.yaw_rad, std::stod(col[11])));
    Input f;
    f.frame_id = "map";
    f.frame_seq = ++n;
    f.sec = static_cast<int>(std::round(elapsed));
    f.pose = pose;
    f.goal = mission.goal;
    f.gear = static_cast<std::uint8_t>(gear);
    const auto scan = observe(sensor_world, pose, n, elapsed, {5.3, 2*kPi});
    CHECK(scan.samples.size() == std::stoul(col[5]));
    for (const auto& s : scan.samples) {
      const auto& q = s.terrain;
      auto& z = f.cells.emplace_back();
      z = {s.x_m, s.y_m, q.cell.score, 0, q.cell.hard_obstacle, q.pivot_allowed, q.forbid_westward};
      for (int k = 0; k < 8; ++k) if (q.cell.precision[k] > 0) z.known_mask |= 1 << k;
    }
    const auto result = adapter.step(f, f.sec * 1000000000LL);
    const auto& d = result.decision;
    CHECK(result.accepted && d.version == std::stoull(col[4]));
    CHECK(d.reason == col[18] && d.risky == (col[21] == "1"));
    if (n == rows) {
      CHECK(d.status == NavigationStatus::Reached && col[24] == "reached");
      CHECK(d.local.segments.empty());
      continue;
    }
    CHECK(d.status == NavigationStatus::Move && d.local.segments.size() == 1);
    const auto& seg = d.local.segments.front();
    const auto cmd = seg.primitive;
    const bool pivot = col[12] == "pivot", rev = col[12] == "reverse";
    CHECK(cmd.action == (pivot ? Action::Pivot : rev ? Action::Reverse : Action::Forward));
    CHECK(near(cmd.length_m, std::stod(col[13])) && near(cmd.delta_yaw_rad, std::stod(col[14])));
    const auto next = pivot ? gear : rev ? Gear::Reverse : Gear::Forward;
    CHECK(d.local.gear_in == gear && d.local.gear_out == next);
    CHECK(d.local.cost.switches == (gear != Gear::None && gear != next ? 1u : 0u));
    changes += d.local.cost.switches;
    CHECK(seg.samples.size() >= 2);
    pose = seg.samples.back();
    CHECK(near(pose.x_m, std::stod(col[15])) && near(pose.y_m, std::stod(col[16])));
    CHECK(near(pose.yaw_rad, std::stod(col[17])));
    gear = next;
    elapsed += pivot ? std::abs(cmd.delta_yaw_rad)/(kPi/4) : cmd.length_m;
  }
  CHECK(n == rows && changes > 0);
  std::cout << name << " frames=" << n << " shifts=" << changes << " trace=matched\n";
}
}  // namespace

int main() {
  registration();
  admission();
  feedback();
  replay_trace("C", "research/valley_c/offline/C.csv", 15);
  replay_trace("D_free", "progress/runs/T16/D_free.csv", 57);
}
