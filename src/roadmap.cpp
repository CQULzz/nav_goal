#include "nav_goal/roadmap.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace nav_goal {
namespace {

bool matches(const Pose& a, const Pose& b) {
  return std::hypot(a.x_m - b.x_m, a.y_m - b.y_m) <= 1e-8 &&
         std::abs(shortest_yaw_delta(a.yaw_rad, b.yaw_rad)) <= 1e-9;
}

}  // namespace

Pose Hub::pose(std::size_t heading) const {
  if (heading >= kHeadings || !(seed.component & (1u << heading)))
    throw std::invalid_argument("heading outside hub component");
  return {site.x_m, site.y_m, heading * (kPi / 4)};
}

double DirectedEdge::cost(Gear incoming, double switch_cost) const {
  const double base = motion.cost.total();
  if (incoming != Gear::None) {
    for (const auto& segment : motion.segments) {
      const auto action = segment.primitive.action;
      if (action == Action::Pivot) continue;
      const auto first = action == Action::Reverse ? Gear::Reverse : Gear::Forward;
      return base + (first == incoming ? 0.0 : switch_cost);
    }
  }
  return base;
}

Gear DirectedEdge::exit_gear(Gear incoming) const {
  return motion.gear_out == Gear::None ? incoming : motion.gear_out;
}

Roadmap::Roadmap(double switch_cost) : switch_cost_(switch_cost) {
  if (!std::isfinite(switch_cost) || switch_cost < 0)
    throw std::invalid_argument("invalid switch cost");
}

void Hub::validate() const {
  const auto& parts = site.graph.components();
  if (std::none_of(parts.begin(), parts.end(), [&](const auto& c) { return c.mask == seed.component; }) ||
      !matches(seed.pose, pose(heading_bin(seed.pose.yaw_rad))))
    throw std::invalid_argument("hub does not match a rotation component");
}

HubId Roadmap::add_hub(Hub hub) {
  hub.validate();
  const HubId id = hubs_.size();
  hubs_.push_back(std::move(hub));
  outgoing_.emplace_back();
  return id;
}

void DirectedEdge::validate(const Hub& source, const Hub& destination) const {
  if (from == to || !motion.ok() || motion.gear_in != Gear::None ||
      !std::isfinite(motion.cost.total()) || motion.cost.total() < 0 ||
      motion.segments.empty() || motion.segments.front().samples.empty() || motion.affected_cells.empty() ||
      !matches(source.pose(departure), motion.segments.front().samples.front()) ||
      !matches(destination.pose(arrival), motion.end))
    throw std::invalid_argument("invalid directed edge");
}

void Roadmap::add_edge(DirectedEdge edge) {
  edge.validate(hubs_.at(edge.from), hubs_.at(edge.to));
  outgoing_[edge.from].push_back(edges_.size());
  edges_.push_back(std::move(edge));
}

}  // namespace nav_goal
