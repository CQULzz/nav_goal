#pragma once

#include "nav_goal/roadmap.hpp"

#include <optional>

namespace nav_goal {

enum class Admission { Protected, Uncovered, Bridge, Shortcut, Redundant, Incomplete, Unfiltered };
const char* admission_name(Admission reason);

struct Comparison {
  HubId from, to;
  std::size_t departure, entry_at_q, exit_at_q, arrival;
  double via, detour;  // Infinity only after exhausting the old graph.
};

struct CandidateReport {
  CellIndex cell;
  HeadingMask component{};
  bool halton{}, revisited{};
  Admission reason{Admission::Redundant};
  std::optional<Comparison> comparison;
  std::size_t neighbors{}, predecessors{}, successors{};
  std::size_t attempts{}, timeouts{}, unknown{}, truncated{}, expanded{};
  bool accepted() const { return reason != Admission::Redundant; }
};

struct SparseConfig {
  SeedConfig seeds{};
  double radius_m{5.0};
  double stretch{1.3};
  std::size_t halton_samples{64};
  std::size_t max_neighbors{12};
  std::size_t max_heading_pairs{8};  // Per ordered pair of hubs.
  std::size_t max_expansions{4096};  // Total old-graph expansions per candidate.
  std::uint64_t version{};
  bool directed_admission{true};  // T18 off keeps all candidates. Edges still require T3.
};

struct SparseStats {
  std::size_t candidates{}, revisited{}, accepted{}, neighbors{}, attempts{}, truncated{}, timeouts{};
  std::size_t unknown{}, expanded{}, skipped_cells{};
};

struct SparseResult {
  Roadmap graph;
  std::vector<CandidateReport> reports;
  SparseStats stats;
};

// Compare an uncommitted hub (ID = graph.hubs().size()) with the old graph.
// The proposed edges must be independently checked, directed traces.
CandidateReport assess_candidate(const Roadmap& graph, const Hub& candidate,
                                 const std::vector<DirectedEdge>& incoming,
                                 const std::vector<DirectedEdge>& outgoing,
                                 double stretch = 1.3, std::size_t max_expansions = 4096);

struct CellWindow {
  CellIndex lower, upper;  // Half-open Halton sampling domain.
};

// T6 seeds must come from the same snapshot and vehicle. Process them in
// priority order, followed by centers of Halton cells (bases 2 and 3).
SparseResult build_sparse(const TerrainMap& map, const Vehicle& vehicle,
                          std::vector<Seed> seeds, CellWindow window,
                          const SparseConfig& config = {});
SparseResult build_sparse(const Scene& scene, const Vehicle& vehicle,
                          const SparseConfig& config = {});

}  // namespace nav_goal
