#pragma once

#include "nav_goal/seeds.hpp"

#include <cstdint>
#include <vector>

namespace nav_goal {

using HubId = std::size_t;

struct Hub {
  Seed seed;                 // One exact SCC, including its roles and protection.
  LocalRotations site;       // T4 transitions, costs and swept cells at this site.
  std::uint64_t version{};

  Pose pose(std::size_t heading) const;
  void validate() const;
};

// A checked T3 trace priced from Gear::None. The first travel command,
// possibly after pivots, determines the extra charge at a junction.
struct DirectedEdge {
  HubId from, to;
  std::size_t departure, arrival;
  MotionResult motion;
  std::uint64_t checked_version{};

  double cost(Gear incoming, double switch_cost) const;
  Gear exit_gear(Gear incoming) const;
  void validate(const Hub& source, const Hub& destination) const;
};

// IDs are stable insertion indices. Local turns within a component are
// implicit in T4. Cross-component actions require explicit directed edges.
class Roadmap {
 public:
  explicit Roadmap(double switch_cost = 1.0);
  double switch_cost() const { return switch_cost_; }
  const std::vector<Hub>& hubs() const { return hubs_; }
  const std::vector<DirectedEdge>& edges() const { return edges_; }
  const std::vector<std::size_t>& outgoing(HubId id) const { return outgoing_.at(id); }

  HubId add_hub(Hub hub);
  void add_edge(DirectedEdge edge);

 private:
  double switch_cost_;
  std::vector<Hub> hubs_;
  std::vector<DirectedEdge> edges_;
  std::vector<std::vector<std::size_t>> outgoing_;
};

}  // namespace nav_goal
