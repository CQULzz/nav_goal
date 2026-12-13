#include "nav_goal_ros/adapter.hpp"
#include "nav_goal/baselines.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace nav_goal_ros {
using namespace nav_goal;
namespace {

// Leave room for the lattice stride, probes and footprint around each index.
bool valid_xy(double x, double y) {
  return std::abs(x) <= 1e7 && std::abs(y) <= 1e7;
}

bool valid_pose(Pose p) {
  return valid_xy(p.x_m, p.y_m) && std::isfinite(p.yaw_rad);
}

bool matches(Pose a, Pose b) {
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m) <= 1e-8 &&
         std::abs(shortest_yaw_delta(a.yaw_rad, b.yaw_rad)) <= 1e-9;
}

TerrainQuery terrain(const CellInput& z) {
  TerrainQuery q;
  q.source = TerrainSource::Observation;
  q.status = z.hard_obstacle ? TerrainStatus::HardObstacle : TerrainStatus::Known;
  q.cell.hard_obstacle = z.hard_obstacle;
  q.pivot_allowed = z.pivot_allowed;
  q.forbid_westward = z.forbid_westward;
  q.cell.score = z.scores;
  for (std::size_t k = 0; k < kHeadings; ++k)
    if (z.known_mask & (1u << k)) q.cell.precision[k] = 1;
  return q;
}

}  // namespace

Adapter::Adapter(Config config) : config_(config) {
  if (config.max_age_ms < 0 || config.max_age_ms > std::numeric_limits<std::int64_t>::max()/1000000)
    throw std::invalid_argument("invalid max_age_ms");
}

Result Adapter::step(const Input& f, std::int64_t now_ns) {
  const auto reject = [&](const char* why) {
    Result r;
    r.decision.version = snapshot().version();
    r.decision.reason = why;
    return r;
  };
  if (f.schema_version != 1) return reject("schema");
  if (f.frame_id != "map") return reject("frame_id");
  if (f.sec < 0 || f.nanosec >= 1000000000) return reject("stamp");
  const std::int64_t ns = f.sec * 1000000000LL + f.nanosec;
  if (ns > now_ns) return reject("future");
  if (now_ns - ns > config_.max_age_ms * 1000000) return reject("stale");
  if (navigator_ && f.frame_seq <= seq_) return reject("sequence");
  if (navigator_ && ns <= stamp_ns_) return reject("order");
  if (f.gear > 2) return reject("gear");
  if (!valid_pose(f.pose) || !valid_pose(f.goal)) return reject("pose");
  if (navigator_ && !matches(f.goal, goal_)) return reject("goal");
  if (f.cells.empty()) return reject("empty");

  const Gear gear = f.gear == 0 ? Gear::None : f.gear == 1 ? Gear::Forward : Gear::Reverse;
  ObservationFrame frame{f.frame_seq, ns * 1e-9, f.pose,
                         f.body_coordinates ? FrameAxes::Body : FrameAxes::World,
                         f.body_headings ? FrameAxes::Body : FrameAxes::World, {}};
  frame.samples.reserve(f.cells.size());
  for (const auto& z : f.cells) {
    if (!valid_xy(z.x_m, z.y_m)) return reject("cell");
    frame.samples.push_back({z.x_m, z.y_m, terrain(z)});
  }

  // Validate the whole scan with T10 before mutating mission state. The
  // lattice needs registered world indices even when the input uses body XY.
  const auto before = snapshot();
  std::vector<CellIndex> observed;
  observed.reserve(frame.samples.size());
  try {
    for (const auto& z : register_frame(frame, before)) observed.push_back(z.cell);
  } catch (const std::invalid_argument&) {
    return reject("cell");
  }
  if (!navigator_) {
    const Vehicle car{2, 1.2, 2.5, config_.supports_pivot};
    auto cfg = baseline_config(Baseline::XYTheta, RouteConfig{}.max_expansions);
    cfg.frontier.rear_observation = config_.rear_observation;
    goal_ = f.goal;
    lattice_.emplace(before.index(f.pose.x_m, f.pose.y_m), car);
    navigator_.emplace(car, goal_, cfg);
  }

  // T16 marks center cells after execution. A debug publication alone
  // confirms nothing. Require the same endpoint and gear feedback as T15.
  if (!pending_.empty() && gear == pending_gear_ && matches(f.pose, pending_.back())) {
    std::vector<CellIndex> visited;
    for (auto p : pending_) {
      const auto cell = before.index(p.x_m, p.y_m);
      if (visited.empty() || visited.back() != cell) visited.push_back(cell);
    }
    fusion_.mark_visited(visited);
  }
  pending_.clear();
  if (!fusion_.integrate(frame).accepted) throw std::logic_error("unexpected duplicate frame");
  stamp_ns_ = ns;
  seq_ = f.frame_seq;
  const auto map = fusion_.consume().snapshot;
  const auto view = lattice_->update(map, observed);
  auto d = navigator_->update(map, view, f.pose, gear);
  if (d.status == NavigationStatus::Move) {
    if (!d.local.ok() || d.local.segments.size() != 1)
      throw std::logic_error("expected one verified primitive");
    pending_ = d.local.segments.front().samples;
    pending_gear_ = d.local.gear_out;
  }
  return {true, std::move(d)};
}

}  // namespace nav_goal_ros
