#include "nav_goal/rotation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace nav_goal {
namespace {

static_assert(kHeadings <= std::numeric_limits<HeadingMask>::digits,
              "HeadingMask must hold every heading");
constexpr double kStep = kPi / 4;
constexpr double kInfinity = std::numeric_limits<double>::infinity();

HeadingMask bit(std::size_t k) {
  return static_cast<HeadingMask>(1u << k);
}

double signed_step(std::size_t from, std::size_t to) {
  if (from < kHeadings && to < kHeadings) {
    if ((from + 1) % kHeadings == to) return kStep;
    if ((to + 1) % kHeadings == from) return -kStep;
  }
  throw std::invalid_argument("rotation needs adjacent heading bins");
}

}  // namespace

MotionPrimitive RotationArc::command() const {
  return {Action::Pivot, 0, signed_step(from, to)};
}

std::vector<MotionPrimitive> RotationPath::commands() const {
  std::vector<MotionPrimitive> result;
  result.reserve(steps.size());
  for (const auto& arc : steps) result.push_back(arc.command());
  return result;
}

RotationGraph::RotationGraph(HeadingMask feasible, std::vector<RotationArc> arcs)
    : feasible_(feasible), arcs_(std::move(arcs)) {
  std::array<HeadingMask, kHeadings> seen{};
  for (const auto& arc : arcs_) {
    signed_step(arc.from, arc.to);  // Validate indices before shifting or indexing.
    if (!(feasible & bit(arc.from)) || !(feasible & bit(arc.to)) ||
        (seen[arc.from] & bit(arc.to)) || !std::isfinite(arc.cost) || arc.cost < 0)
      throw std::invalid_argument("invalid or duplicate rotation arc");
    seen[arc.from] |= bit(arc.to);
  }

  // Eight small Dijkstra searches. Each predecessor points to an already
  // settled vertex, so equal costs and zero-weight cycles cannot loop on replay.
  for (std::size_t src = 0; src < kHeadings; ++src) {
    auto& dist = cost_[src];
    dist.fill(kInfinity);
    if (!(feasible & bit(src))) continue;
    dist[src] = 0;
    HeadingMask settled = 0;
    while (true) {
      std::size_t u = kHeadings;
      double best = kInfinity;
      for (std::size_t k = 0; k < kHeadings; ++k) {
        if (!(settled & bit(k)) && dist[k] < best) {
          best = dist[k];
          u = k;
        }
      }
      if (u == kHeadings) break;
      settled |= bit(u);
      for (std::size_t edge = 0; edge < arcs_.size(); ++edge) {
        const auto& arc = arcs_[edge];
        if (arc.from != u || (settled & bit(arc.to))) continue;
        const double candidate = best + arc.cost;
        if (!std::isfinite(candidate)) throw std::overflow_error("rotation cost overflow");
        if (candidate < dist[arc.to]) {
          dist[arc.to] = candidate;
          predecessor_arc_[src][arc.to] = static_cast<std::uint8_t>(edge);
        }
      }
    }
  }

  // Mutual reachability is exactly SCC membership. Keep the original endpoints
  // and price of every crossing arc, even if a cheaper indirect route exists.
  HeadingMask assigned = 0;
  for (std::size_t i = 0; i < kHeadings; ++i) {
    if (!(feasible & bit(i)) || (assigned & bit(i))) continue;
    RotationComponent component;
    for (std::size_t j = 0; j < kHeadings; ++j)
      if (std::isfinite(cost_[i][j]) && std::isfinite(cost_[j][i])) component.mask |= bit(j);
    assigned |= component.mask;
    for (const auto& arc : arcs_)
      if ((component.mask & bit(arc.from)) && !(component.mask & bit(arc.to)))
        component.outgoing.push_back(arc);
    components_.push_back(std::move(component));
  }
}

double RotationGraph::cost(std::size_t entry, std::size_t exit) const {
  return cost_.at(entry).at(exit);
}

std::optional<RotationPath> RotationGraph::path(std::size_t entry, std::size_t exit) const {
  const double total = cost(entry, exit);
  if (!std::isfinite(total)) return std::nullopt;
  RotationPath path{total, {}};
  auto to = exit;
  while (to != entry) {
    const auto& arc = arcs_[predecessor_arc_[entry][to]];
    path.steps.push_back(arc);
    to = arc.from;
  }
  std::reverse(path.steps.begin(), path.steps.end());
  return path;
}

LocalRotations build_rotations(const TerrainMap& map, const Vehicle& vehicle,
                               double x_m, double y_m, const MotionConfig& config) {
  if (!std::isfinite(config.pivot_cost_per_rad) || config.pivot_cost_per_rad < 0)
    throw std::invalid_argument("invalid pivot cost");

  HeadingMask feasible = 0;
  std::vector<RotationArc> arcs;
  std::vector<RotationRejection> rejected;
  std::vector<CellIndex> cells;
  const auto accept = [&](std::size_t from, std::size_t to, const SweepResult& check) {
    cells.insert(cells.end(), check.affected_cells.begin(), check.affected_cells.end());
    if (!check.ok()) rejected.push_back({from, to, check.failure});
    return check.ok();
  };

  for (std::size_t k = 0; k < kHeadings; ++k) {
    const auto pose = check_pose(map, vehicle, {x_m, y_m, k * kStep}, config.footprint);
    if (accept(k, k, pose)) feasible |= bit(k);
  }
  for (std::size_t from = 0; from < kHeadings; ++from) {
    if (!(feasible & bit(from))) continue;
    for (const auto to : {(from + 1) % kHeadings, (from + kHeadings - 1) % kHeadings}) {
      if (!(feasible & bit(to))) continue;
      const auto turn = check_adjacent_rotation(map, vehicle, x_m, y_m, from, to, config.footprint);
      if (accept(from, to, turn))
        arcs.push_back({from, to, config.pivot_cost_per_rad * std::abs(turn.swept_yaw_rad)});
    }
  }

  std::sort(cells.begin(), cells.end());
  cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
  cells.shrink_to_fit();  // The 24 overlapping checks share most of their cells.
  return {x_m, y_m, RotationGraph(feasible, std::move(arcs)), std::move(rejected), std::move(cells)};
}

}  // namespace nav_goal
