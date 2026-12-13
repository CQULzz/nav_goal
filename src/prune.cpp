#include "nav_goal/prune.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>
#include <stdexcept>
#include <utility>

namespace nav_goal {
namespace {

using Id = std::size_t;
using Pairs = std::set<std::pair<Id, Id>>;
constexpr auto inf = std::numeric_limits<double>::infinity();
constexpr Gear gears[]{Gear::None, Gear::Forward, Gear::Reverse};

// Fixed numbering over the original view, including removed objects.
Id state(HubId hub, Id heading, Gear gear) {
  return (hub * kHeadings + heading) * 3 + static_cast<Id>(gear);
}

HubId hub_of(Id s) { return s / (3 * kHeadings); }

struct Mask {
  std::vector<bool> hubs, edges;
  explicit Mask(const Roadmap& graph)
      : hubs(graph.hubs().size(), true), edges(graph.edges().size(), true) {}
};

struct Label {
  double cost{inf};
  Id parent{};
  std::optional<Id> edge;  // Compact edge index in the reference.
};

struct Audit {
  const RepairView& ref;
  const PrunePolicy& policy;
  const Roadmap& graph;
  std::set<Id> retreat;
  bool missing_retreat{};

  Audit(const RepairView& view, const PrunePolicy& cfg)
      : ref(view), policy(cfg), graph(view.graph), retreat(cfg.retreat_sites) {
    if (!std::isfinite(cfg.stretch) || cfg.stretch < 1 ||
        ref.sites.size() != graph.hubs().size() || ref.edges.size() != graph.edges().size())
      throw std::invalid_argument("invalid pruning policy or view");
    auto pending = policy.retreat_edges;
    for (Id i = 0; i < ref.edges.size(); ++i) {
      if (!pending.erase(ref.edges[i])) continue;
      const auto& e = graph.edges()[i];
      retreat.insert(ref.sites[e.from]);
      retreat.insert(ref.sites[e.to]);
    }
    // The missing handle may be temporarily disabled. Its endpoints cannot
    // be inferred from the active graph, so defer this batch.
    missing_retreat = !pending.empty();
  }

  PassageState describe(Id s) const {
    return {ref.sites[hub_of(s)], s / 3 % kHeadings, static_cast<Gear>(s % 3)};
  }

  bool allowed(const DirectedEdge& e, Gear gear) const {
    if (gear == Gear::None || !policy.no_shift_sites.count(ref.sites[e.from])) return true;
    for (const auto& seg : e.motion.segments) {
      const auto a = seg.primitive.action;
      if (a != Action::Pivot) return gear == (a == Action::Forward ? Gear::Forward : Gear::Reverse);
    }
    return true;
  }

  // Form the exact boundary states a replacement must join. An isolated
  // component or one-sided stub has no witnessed bypass and stays intact.
  PruneReason propose(ObjectId proposal, Mask& trial, Pairs& required) const {
    if (proposal.kind != ObjectKind::Site && proposal.kind != ObjectKind::Edge)
      throw std::invalid_argument("unknown pruning candidate kind");
    if (missing_retreat) return PruneReason::Retreat;
    if (proposal.kind == ObjectKind::Edge) {
      const auto it = std::find(ref.edges.begin(), ref.edges.end(), proposal.id);
      if (it == ref.edges.end()) return PruneReason::Missing;
      const Id i = it - ref.edges.begin();
      if (!trial.edges[i]) return PruneReason::Missing;
      if (policy.retreat_edges.count(proposal.id)) return PruneReason::Retreat;
      const auto& e = graph.edges()[i];
      if (!policy.history.count(ref.sites[e.from]) || !policy.history.count(ref.sites[e.to]))
        return PruneReason::OutsideHistory;
      for (auto g : gears)
        if (allowed(e, g))
          required.emplace(state(e.from, e.departure, g), state(e.to, e.arrival, e.exit_gear(g)));
      trial.edges[i] = false;
      return PruneReason::Removed;
    }
    if (!policy.history.count(proposal.id)) return PruneReason::OutsideHistory;
    if (retreat.count(proposal.id)) return PruneReason::Retreat;
    std::set<HubId> remove;
    for (HubId h = 0; h < ref.sites.size(); ++h) {
      if (!trial.hubs[h] || ref.sites[h] != proposal.id) continue;
      const auto& roles = graph.hubs()[h].seed.roles;
      if (roles.count(SeedRole::Portal)) return PruneReason::Portal;
      if (roles.count(SeedRole::Turnaround)) return PruneReason::Turnaround;
      if (ref.frontiers.count(h)) return PruneReason::Frontier;
      remove.insert(h);
    }
    if (remove.empty()) return PruneReason::Missing;
    for (auto h : remove) {
      std::set<Id> incoming, outgoing, covered;
      for (Id i = 0; i < trial.edges.size(); ++i) {
        if (!trial.edges[i]) continue;
        const auto& e = graph.edges()[i];
        if (e.to != h && e.from != h) continue;
        if (!policy.history.count(ref.sites[e.to]) || !policy.history.count(ref.sites[e.from]))
          return PruneReason::OutsideHistory;
        if (remove.count(e.from) && remove.count(e.to)) return PruneReason::NoPassage;
        (e.to == h ? incoming : outgoing).insert(i);
      }
      if (incoming.empty() || outgoing.empty()) return PruneReason::NoPassage;
      for (auto i : incoming) {
        const auto& a = graph.edges()[i];
        for (auto j : outgoing) {
          const auto& b = graph.edges()[j];
          if (a.from == b.to) continue;
          for (auto g : gears) {
            const auto arrival = a.exit_gear(g);
            if (!allowed(a, g) || !allowed(b, arrival)) continue;
            required.emplace(state(a.from, a.departure, g),
                             state(b.to, b.arrival, b.exit_gear(arrival)));
            covered.insert(i);
            covered.insert(j);
          }
        }
      }
      if (covered.size() != incoming.size() + outgoing.size()) return PruneReason::NoPassage;
      for (auto i : covered) trial.edges[i] = false;
      trial.hubs[h] = false;
    }
    return PruneReason::Removed;
  }

  bool search(Id start, const Mask& live, std::vector<Label>& labels, Id& expanded) const {
    using Item = std::pair<double, Id>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
    labels.assign(live.hubs.size() * kHeadings * 3, Label{});
    labels[start].cost = 0;
    queue.emplace(0, start);
    while (!queue.empty()) {
      const auto [cost, at] = queue.top();
      queue.pop();
      if (cost != labels[at].cost) continue;
      if (expanded == policy.max_expansions) return false;
      ++expanded;
      const auto h = hub_of(at);
      const auto& hub = graph.hubs()[h];
      const auto s = describe(at);
      const auto relax = [&](Id dest, double price, std::optional<Id> road) {
        auto& label = labels[dest];
        if (cost + price < label.cost) {
          label = {cost + price, at, road};
          queue.emplace(label.cost, dest);
        }
      };
      for (const auto& turn : hub.site.graph.arcs())
        if (turn.from == s.heading && (hub.seed.component & (1u << turn.to)))
          relax(state(h, turn.to, s.gear), turn.cost, {});
      for (auto i : graph.outgoing(h)) {
        const auto& e = graph.edges()[i];
        if (live.edges[i] && e.departure == s.heading && allowed(e, s.gear))
          relax(state(e.to, e.arrival, e.exit_gear(s.gear)), e.cost(s.gear, graph.switch_cost()), i);
      }
    }
    return true;
  }

  Alternative witness(Id a, Id b, double before, const std::vector<Label>& labels) const {
    Alternative path{describe(a), describe(b), before, labels[b].cost, {}};
    if (!std::isfinite(path.after)) return path;
    for (Id v = b; v != a;) {
      const auto& step = labels[v];
      const auto u = step.parent;
      std::optional<Id> stable;
      if (step.edge) stable = ref.edges[*step.edge];
      path.steps.push_back({describe(u), describe(v), stable, step.cost - labels[u].cost});
      v = u;
    }
    std::reverse(path.steps.begin(), path.steps.end());
    return path;
  }

  static double ratio(double after, double before) {
    if (before == 0) return after == 0 ? 1. : inf;
    return after / before;
  }

  PruneReason compare(const Mask& current, const Mask& trial, const Pairs& required,
                      PruneDecision& decision) const {
    const Mask original(graph);
    PairAudit audit;
    std::vector<Alternative> alternatives;
    std::vector<Label> base, prior, next;
    // Keep one row per graph. Deleted sites are excluded only as endpoints:
    // they remain usable as intermediate states in earlier graphs.
    for (HubId h = 0; h < trial.hubs.size(); ++h) {
      if (!trial.hubs[h]) continue;
      for (Id k = 0; k < kHeadings; ++k) {
        if (!(graph.hubs()[h].seed.component & (1u << k))) continue;
        for (const auto g : gears) {
          const auto a = state(h, k, g);
          if (!search(a, original, base, decision.expanded) ||
              !search(a, current, prior, decision.expanded) ||
              !search(a, trial, next, decision.expanded)) return PruneReason::Timeout;
          for (Id b = 0; b < base.size(); ++b) {
            if (!trial.hubs[hub_of(b)] || !std::isfinite(base[b].cost)) continue;
            ++audit.pairs;
            const double cost = next[b].cost;
            if (!std::isfinite(cost)) ++audit.lost;
            audit.local_ratio = std::max(audit.local_ratio, ratio(cost, prior[b].cost));
            audit.cumulative_ratio = std::max(audit.cumulative_ratio, ratio(cost, base[b].cost));
            if (required.count({a, b}))
              alternatives.push_back(witness(a, b, prior[b].cost, next));
          }
        }
      }
    }
    decision.trial = audit;
    decision.alternatives = std::move(alternatives);
    if (audit.lost) return PruneReason::LostPair;
    if (required.empty() || decision.alternatives.size() != required.size()) return PruneReason::NoPassage;
    if (audit.local_ratio > policy.stretch) return PruneReason::LocalStretch;
    if (audit.cumulative_ratio > policy.stretch) return PruneReason::CumulativeStretch;
    return PruneReason::Removed;
  }

  RepairView materialize(const Mask& live) const {
    RepairView out{Roadmap(graph.switch_cost()), {}, {}, {}, ref.version};
    std::vector<HubId> ids(live.hubs.size());
    for (HubId i = 0; i < live.hubs.size(); ++i) {
      if (!live.hubs[i]) continue;
      ids[i] = out.graph.add_hub(graph.hubs()[i]);
      out.sites.push_back(ref.sites[i]);
      if (ref.frontiers.count(i)) out.frontiers.insert(ids[i]);
    }
    for (Id i = 0; i < live.edges.size(); ++i) {
      if (!live.edges[i]) continue;
      auto e = graph.edges()[i];
      e.from = ids[e.from];
      e.to = ids[e.to];
      out.graph.add_edge(std::move(e));
      out.edges.push_back(ref.edges[i]);
    }
    return out;
  }
};

}  // namespace

const char* prune_reason(PruneReason reason) {
  switch (reason) {
    case PruneReason::Removed: return "removed";
    case PruneReason::Missing: return "missing";
    case PruneReason::OutsideHistory: return "outside_history";
    case PruneReason::Portal: return "portal";
    case PruneReason::Turnaround: return "turnaround";
    case PruneReason::Frontier: return "frontier";
    case PruneReason::Retreat: return "retreat";
    case PruneReason::NoPassage: return "no_passage";
    case PruneReason::Timeout: return "timeout";
    case PruneReason::LostPair: return "lost_pair";
    case PruneReason::LocalStretch: return "local_stretch";
    case PruneReason::CumulativeStretch: return "cumulative_stretch";
  }
  throw std::invalid_argument("invalid pruning decision");
}

PruneResult prune_history(const RepairView& reference, const PrunePolicy& policy,
                          const std::vector<ObjectId>& proposals) {
  const Audit check(reference, policy);
  Mask live(reference.graph);
  std::vector<PruneDecision> decisions;
  std::optional<PairAudit> accepted;
  for (auto candidate : proposals) {
    auto trial = live;
    Pairs required;
    PruneDecision d;
    d.candidate = candidate;
    d.reason = check.propose(candidate, trial, required);
    if (d.reason == PruneReason::Removed) {
      d.reason = check.compare(live, trial, required, d);
      if (d.reason == PruneReason::Removed) {
        live = std::move(trial);
        accepted = d.trial;
      }
    }
    decisions.push_back(std::move(d));
  }
  const auto compression = [](const std::vector<bool>& kept) {
    return kept.empty() ? 0. : double(std::count(kept.begin(), kept.end(), false)) / kept.size();
  };
  return {check.materialize(live), std::move(decisions), accepted,
          compression(live.hubs), compression(live.edges)};
}

PruneResult prune_history(const RepairView& ref, const PrunePolicy& policy) {
  std::vector<std::pair<double, Id>> order;
  for (Id i = 0; i < ref.graph.edges().size(); ++i) {
    const auto& e = ref.graph.edges()[i];
    if (policy.history.count(ref.sites.at(e.from)) && policy.history.count(ref.sites.at(e.to)))
      order.emplace_back(-e.motion.cost.total(), ref.edges.at(i));
  }
  std::sort(order.begin(), order.end());
  std::vector<ObjectId> proposals;
  for (auto item : order) proposals.push_back({ObjectKind::Edge, item.second});
  const std::set<Id> sites(ref.sites.begin(), ref.sites.end());
  for (auto id : sites)
    if (policy.history.count(id)) proposals.push_back({ObjectKind::Site, id});
  return prune_history(ref, policy, proposals);
}

}  // namespace nav_goal
