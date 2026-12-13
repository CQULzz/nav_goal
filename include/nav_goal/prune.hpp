#pragma once

#include "nav_goal/repair.hpp"

#include <optional>
#include <vector>

namespace nav_goal {

struct PrunePolicy {
  // All IDs are stable T12 handles. Outside history, nothing is removed.
  std::set<std::size_t> history, retreat_sites, retreat_edges;
  // Additional junction restriction for the audit. T3 internal motion and
  // mandatory gear-change prices remain unchanged.
  std::set<std::size_t> no_shift_sites;
  double stretch{1.3};
  std::size_t max_expansions{500000};  // Per proposal, including both baselines.
};

enum class PruneReason {
  Removed, Missing, OutsideHistory, Portal, Turnaround, Frontier, Retreat,
  NoPassage, Timeout, LostPair, LocalStretch, CumulativeStretch
};
const char* prune_reason(PruneReason reason);

struct PassageState {
  std::size_t site, heading;
  Gear gear;
};

struct PassageStep {
  PassageState from, to;
  // Absent for an original adjacent T4 rotation at the same site.
  std::optional<std::size_t> edge;
  double cost;
};

struct Alternative {
  PassageState from, to;
  double before, after;
  std::vector<PassageStep> steps;
};

struct PairAudit {
  std::size_t pairs{}, lost{};
  double local_ratio{1}, cumulative_ratio{1};
};

struct PruneDecision {
  ObjectId candidate{};
  PruneReason reason{PruneReason::Missing};
  std::size_t expanded{};
  // Trial statistics and paths refer to this deletion step only. No partial
  // proof is published on timeout. Infinity denotes an unavailable detour.
  std::optional<PairAudit> trial;
  std::vector<Alternative> alternatives;
};

struct PruneResult {
  RepairView view;
  std::vector<PruneDecision> decisions;
  // Last accepted comparison against the original, or empty if unchanged.
  std::optional<PairAudit> accepted;
  double hub_compression{}, edge_compression{};
};

// One ordered batch on a frozen view. The reference includes even sites
// later deleted as intermediates. Compare every reachable ordered pair of
// surviving (site, heading, gear) states, including exact final gear.
// The filtered output never retires recovery candidates in RepairGraph.
// Re-run from a fresh unpruned view on any map, candidate or policy change.
PruneResult prune_history(const RepairView& reference, const PrunePolicy& policy,
                          const std::vector<ObjectId>& proposals);
// Automatic order: historical roads by descending base cost, then sites by ID.
PruneResult prune_history(const RepairView& reference, const PrunePolicy& policy);

}  // namespace nav_goal
