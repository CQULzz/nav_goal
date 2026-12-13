#include "nav_goal/sparsify.hpp"
#include "sweep_detail.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace nav_goal {
namespace {

constexpr double kInfinity = std::numeric_limits<double>::infinity();

// Both alternatives start at the same departure heading with no prior
// gear and finish at the same arrival heading. Only the terminal gear is free.
std::optional<double> detour(const Roadmap& graph, const DirectedEdge& in,
                             const DirectedEdge& out, std::size_t limit, std::size_t& expanded) {
  using State = std::tuple<HubId, std::size_t, Gear>;
  using Item = std::pair<double, State>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
  std::map<State, double> distance;
  const State start{in.from, in.departure, Gear::None};
  distance[start] = 0;
  queue.emplace(0, start);
  double best = kInfinity;
  while (!queue.empty()) {
    const auto [cost, state] = queue.top();
    queue.pop();
    if (cost >= best) break;
    if (cost != distance.at(state)) continue;
    const auto [id, heading, gear] = state;
    const auto& turns = graph.hubs()[id].site.graph;
    if (id == out.to) {
      best = std::min(best, cost + turns.cost(heading, out.arrival));
      if (cost >= best) break;
    }
    if (expanded == limit) return std::nullopt;
    ++expanded;
    for (auto index : graph.outgoing(id)) {
      const auto& edge = graph.edges()[index];
      const double next = cost + turns.cost(heading, edge.departure) +
                          edge.cost(gear, graph.switch_cost());
      if (next >= best) continue;
      const State dest{edge.to, edge.arrival, edge.exit_gear(gear)};
      auto pos = distance.try_emplace(dest, kInfinity).first;
      if (next < pos->second) {
        pos->second = next;
        queue.emplace(next, dest);
      }
    }
  }
  return best;
}

}  // namespace

const char* admission_name(Admission reason) {
  switch (reason) {
    case Admission::Protected: return "protected";
    case Admission::Uncovered: return "uncovered";
    case Admission::Bridge: return "bridge";
    case Admission::Shortcut: return "shortcut";
    case Admission::Redundant: return "redundant";
    case Admission::Incomplete: return "incomplete";
    case Admission::Unfiltered: return "unfiltered";
  }
  throw std::invalid_argument("invalid admission reason");
}

CandidateReport assess_candidate(const Roadmap& graph, const Hub& candidate,
                                 const std::vector<DirectedEdge>& incoming,
                                 const std::vector<DirectedEdge>& outgoing,
                                 double stretch, std::size_t max_expansions) {
  if (!std::isfinite(stretch) || stretch < 1) throw std::invalid_argument("invalid stretch");
  candidate.validate();
  const HubId q = graph.hubs().size();
  std::set<HubId> neighbors;
  for (const auto& edge : incoming) {
    if (edge.to != q || edge.from >= q) throw std::invalid_argument("not a predecessor");
    edge.validate(graph.hubs()[edge.from], candidate);
    neighbors.insert(edge.from);
  }
  for (const auto& edge : outgoing) {
    if (edge.from != q || edge.to >= q) throw std::invalid_argument("not a successor");
    edge.validate(candidate, graph.hubs()[edge.to]);
    neighbors.insert(edge.to);
  }
  CandidateReport report;
  report.cell = candidate.seed.cell;
  report.component = candidate.seed.component;
  report.neighbors = neighbors.size();
  report.predecessors = incoming.size();
  report.successors = outgoing.size();
  if (candidate.seed.protected_anchor()) {
    report.reason = Admission::Protected;
    return report;
  }
  if (incoming.empty() || outgoing.empty()) {
    report.reason = Admission::Uncovered;
    return report;
  }

  for (const auto& in : incoming) {
    for (const auto& out : outgoing) {
      if (in.from == out.to) continue;
      const auto turn = candidate.site.graph.cost(in.arrival, out.departure);
      const double via = in.motion.cost.total() + turn +
                         out.cost(in.exit_gear(Gear::None), graph.switch_cost());
      if (!std::isfinite(via)) throw std::invalid_argument("invalid passage through candidate");
      const auto old = detour(graph, in, out, max_expansions, report.expanded);
      if (!old) {
        // Retain conservatively. A budget cutoff cannot prove a bridge.
        report.reason = Admission::Incomplete;
        report.comparison.reset();
        ++report.truncated;
        return report;
      }
      report.comparison = Comparison{in.from, out.to, in.departure, in.arrival, out.departure,
                                     out.arrival, via, *old};
      if (!std::isfinite(*old)) {
        report.reason = Admission::Bridge;
        return report;
      }
      if (*old > stretch * via) {
        report.reason = Admission::Shortcut;
        return report;
      }
    }
  }
  report.reason = Admission::Redundant;
  return report;
}

namespace {

double halton(std::size_t index, std::size_t base) {
  double value = 0, factor = 1;
  for (; index != 0; index /= base) {
    factor /= static_cast<double>(base);
    value += factor * (index % base);
  }
  return value;
}

std::size_t bin_distance(std::size_t a, std::size_t b) {
  const auto gap = std::max(a, b) - std::min(a, b);
  return std::min(gap, kHeadings - gap);
}

struct Attempts {
  std::size_t count{}, truncated{}, timeouts{}, unknown{};
};

// Try actual endpoint headings in order of agreement with forward or
// reverse displacement. T3 still decides which motion, if any, is legal.
std::optional<DirectedEdge> connect(const TerrainMap& map, const Vehicle& car,
                                    const SparseConfig& cfg, const Hub& a, HubId from,
                                    const Hub& b, HubId to, Attempts& log) {
  const auto& motion = cfg.seeds.motion;
  const bool same_site = a.seed.cell == b.seed.cell;
  const auto bearing = heading_bin(std::atan2(b.site.y_m - a.site.y_m, b.site.x_m - a.site.x_m));
  using Pair = std::tuple<std::size_t, std::size_t, std::size_t>;
  std::vector<Pair> pairs;
  for (std::size_t i = 0; i < kHeadings; ++i) {
    if (!(a.seed.component & (1u << i))) continue;
    for (std::size_t j = 0; j < kHeadings; ++j) {
      if (!(b.seed.component & (1u << j))) continue;
      if (same_site) {
        // Different components at one cell can only cross on an actual T4 arc.
        const auto& arcs = a.site.graph.arcs();
        if (std::any_of(arcs.begin(), arcs.end(), [=](const RotationArc& arc) {
              return arc.from == i && arc.to == j;
            })) pairs.emplace_back(0, i, j);
      } else {
        const auto error = [=](std::size_t k) { return bin_distance(i, k) + bin_distance(j, k); };
        const auto forward = error(bearing), reverse = error((bearing + 4) % 8);
        pairs.emplace_back(std::min(2 * forward, 2 * reverse + 1), i, j);
      }
    }
  }
  std::sort(pairs.begin(), pairs.end());
  for (std::size_t n = 0; n < pairs.size(); ++n) {
    if (n == cfg.max_heading_pairs) {
      ++log.truncated;
      break;
    }
    const auto [rank, i, j] = pairs[n];
    ++log.count;
    auto edge = connect_local(map, car, a.pose(i), b.pose(j), Gear::None, motion);
    if (edge.ok()) return DirectedEdge{from, to, i, j, std::move(edge), cfg.version};
    if (edge.verdict == Verdict::Invalid) throw std::invalid_argument("invalid local motion");
    log.timeouts += edge.verdict == Verdict::Timeout;
    log.unknown += edge.verdict == Verdict::Unknown;
  }
  return std::nullopt;
}

struct Builder {
  const TerrainMap& map;
  const Vehicle& car;
  const SparseConfig& cfg;
  SparseResult result;
  std::set<std::pair<CellIndex, HeadingMask>> seen;
  struct Deferred {
    Hub hub;
    HubId first_new;
    bool halton;
  };
  std::vector<Deferred> deferred;

  void propose(Hub hub, bool halton_sample, std::optional<HubId> first_new = {}) {
    const auto& seed = hub.seed;
    if (!first_new && !seen.emplace(seed.cell, seed.component).second) return;
    auto& graph = result.graph;
    const HubId q = graph.hubs().size();
    std::vector<std::pair<double, HubId>> neighbors;
    for (HubId id = 0; id < q; ++id) {
      const auto& p = graph.hubs()[id].seed.pose;
      const double d = std::hypot(p.x_m - seed.pose.x_m, p.y_m - seed.pose.y_m);
      if (d <= cfg.radius_m + 1e-10) neighbors.emplace_back(d, id);
    }
    std::sort(neighbors.begin(), neighbors.end());
    Attempts log;
    if (neighbors.size() > cfg.max_neighbors) {
      neighbors.resize(cfg.max_neighbors);
      ++log.truncated;
    }
    if (first_new && std::none_of(neighbors.begin(), neighbors.end(),
        [&](const auto& n) { return n.second >= *first_new; })) return;
    std::vector<DirectedEdge> incoming, outgoing;
    for (const auto& neighbor : neighbors) {
      const auto id = neighbor.second;
      const auto& other = graph.hubs()[id];
      if (auto edge = connect(map, car, cfg, other, id, hub, q, log))
        incoming.push_back(std::move(*edge));
      if (auto edge = connect(map, car, cfg, hub, q, other, id, log))
        outgoing.push_back(std::move(*edge));
    }
    CandidateReport report{};
    if (cfg.directed_admission) {
      report = assess_candidate(graph, hub, incoming, outgoing, cfg.stretch, cfg.max_expansions);
    } else {
      report.cell = seed.cell;
      report.component = seed.component;
      report.reason = Admission::Unfiltered;
      report.predecessors = incoming.size();
      report.successors = outgoing.size();
    }
    report.halton = halton_sample;
    report.revisited = first_new.has_value();
    report.neighbors = neighbors.size();
    report.attempts = log.count;
    report.timeouts = log.timeouts;
    report.unknown = log.unknown;
    report.truncated += log.truncated;
    if (report.reason == Admission::Uncovered && (log.truncated || log.timeouts || log.unknown))
      report.reason = Admission::Incomplete;

    if (report.accepted()) {
      graph.add_hub(std::move(hub));
      for (auto& edge : incoming) graph.add_edge(std::move(edge));
      for (auto& edge : outgoing) graph.add_edge(std::move(edge));
    } else if (!first_new) {
      // A redundant sample may see only one bank of a gap on its first
      // visit. Recheck it once if a new neighbor appears in the same pass.
      deferred.push_back({std::move(hub), q, halton_sample});
    }
    result.reports.push_back(report);
    auto& stats = result.stats;
    if (first_new) ++stats.revisited;
    else ++stats.candidates;
    stats.accepted += report.accepted();
    stats.neighbors += report.neighbors;
    stats.attempts += report.attempts;
    stats.truncated += report.truncated;
    stats.timeouts += report.timeouts;
    stats.unknown += report.unknown;
    stats.expanded += report.expanded;
  }

  void sample(CellIndex cell, const Seed* supplied) {
    const double x = map.origin_x_m() + (cell.i + .5) * map.resolution_m();
    const double y = map.origin_y_m() + (cell.j + .5) * map.resolution_m();
    const auto site = build_rotations(map, car, x, y, cfg.seeds.motion);
    if (supplied) {
      propose({*supplied, site, cfg.version}, false);
      return;
    }
    if (!site.graph.feasible_mask()) ++result.stats.skipped_cells;
    for (const auto& c : site.graph.components()) {
      std::size_t k = 0;
      while (!(c.mask & (1u << k))) ++k;
      Seed seed;
      seed.cell = cell;
      seed.component = c.mask;
      seed.pose = {x, y, k * (kPi / 4)};
      propose({std::move(seed), site, cfg.version}, true);
    }
  }
};

}  // namespace

SparseResult build_sparse(const TerrainMap& map, const Vehicle& vehicle,
                          std::vector<Seed> seeds, CellWindow window, const SparseConfig& config) {
  const auto& motion = config.seeds.motion;
  const auto [lo, hi] = window;
  if (!detail::valid_motion_config({map, vehicle, motion.footprint}, motion) ||
      !std::isfinite(config.radius_m) || config.radius_m <= 0 ||
      !std::isfinite(config.stretch) || config.stretch < 1 ||
      lo.i >= hi.i || lo.j >= hi.j || lo.i < -100000000 || lo.j < -100000000 ||
      hi.i > 100000000 || hi.j > 100000000)
    throw std::invalid_argument("invalid sampling domain or sparse configuration");

  Builder builder{map, vehicle, config, {Roadmap(motion.switch_cost), {}, {}}, {}, {}};
  for (const auto& seed : seeds)
    if (!std::isfinite(seed.opposite_gap) || !std::isfinite(seed.pose.yaw_rad))
      throw std::invalid_argument("nonfinite seed ordering key");
  std::sort(seeds.begin(), seeds.end(), seed_precedes);
  for (const auto& seed : seeds) builder.sample(seed.cell, &seed);
  for (std::size_t i = 0; i < config.halton_samples; ++i) {
    const auto axis = [i](int low, int high, int base) {
      return std::min(high - 1, low + static_cast<int>((high - low) * halton(i + 1, base)));
    };
    builder.sample({axis(lo.i, hi.i, 2), axis(lo.j, hi.j, 3)}, nullptr);
  }
  for (auto& pending : builder.deferred)
    builder.propose(std::move(pending.hub), pending.halton, pending.first_new);
  return std::move(builder.result);
}

SparseResult build_sparse(const Scene& scene, const Vehicle& vehicle, const SparseConfig& config) {
  return build_sparse(SceneMap(scene), vehicle, find_seeds(scene, vehicle, config.seeds),
                      {{0, 0}, {scene.width(), scene.height()}}, config);
}

}  // namespace nav_goal
