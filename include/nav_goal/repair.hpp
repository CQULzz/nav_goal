#pragma once

#include "nav_goal/index.hpp"
#include "nav_goal/roadmap.hpp"

#include <limits>
#include <map>
#include <set>

namespace nav_goal {

// Roadmap indices are compact and local to this view. A stable site ID and
// a heading identify the current component across splits and merges.
struct RepairView {
  Roadmap graph;
  std::vector<std::size_t> sites;  // By graph hub ID, shared by co-located SCCs.
  std::vector<std::size_t> edges;  // By graph edge index.
  std::set<HubId> frontiers;
  std::uint64_t version{};
};

struct RepairStats {
  std::size_t sites{}, edges{}, blocked{};  // Actual rechecks and failed edge sweeps.
};

// Fixed candidate sites and directed command sequences imported from T7.
// Failed checks stay indexed for recovery. Only erase_* retires a handle.
// Use changes from one map, in version order. Obtain a fresh view after
// invalidation: a previously returned view represents its old snapshot.
class RepairGraph {
 public:
  RepairGraph(const Roadmap& initial, const MapSnapshot& snapshot, const Vehicle& vehicle,
              const MotionConfig& config = {});
  void invalidate(const MapChanges& changes);
  RepairStats repair(std::size_t budget = std::numeric_limits<std::size_t>::max());
  RepairView view() const;
  bool erase_edge(std::size_t id);
  bool erase_site(std::size_t id);
  std::size_t pending() const { return sites_due_.size() + edges_due_.size(); }
  const DependencyIndex& index() const { return index_; }

 private:
  struct Site {
    std::vector<Seed> seeds;
    std::set<std::size_t> incident;
    std::vector<Hub> components;
    HeadingMask frontier{};
  };
  struct Candidate {
    std::size_t from, to, departure, arrival;
    std::vector<MotionPrimitive> commands;
    MotionResult checked;
    std::uint64_t version{};
  };
  void check_site(std::size_t id);
  void check_edge(std::size_t id);
  void withdraw(ObjectId object);

  MapSnapshot snapshot_;
  Vehicle vehicle_;
  MotionConfig config_;
  DependencyIndex index_;
  std::map<std::size_t, Site> sites_;
  std::map<std::size_t, Candidate> edges_;
  std::set<std::size_t> sites_due_, edges_due_;
};

}  // namespace nav_goal
