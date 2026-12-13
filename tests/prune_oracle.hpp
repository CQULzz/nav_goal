#pragma once

#include "nav_goal/repair.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <vector>

namespace prune_oracle {

struct Stats {
  std::size_t pairs{}, lost{};
  double max_ratio{1};
};

namespace detail {
using State = std::tuple<std::size_t, std::size_t, nav_goal::Gear>;
constexpr double infinity = std::numeric_limits<double>::infinity();

struct Table {
  std::map<State, std::size_t> ids;
  std::vector<std::vector<double>> costs;

  void arc(State from, State to, double price) {
    auto& distance = costs.at(ids.at(from)).at(ids.at(to));
    distance = std::min(distance, price);
  }

  double distance(State from, State to) const {
    const auto a = ids.find(from), b = ids.find(to);
    if (a == ids.end() || b == ids.end()) return infinity;
    return costs[a->second][b->second];
  }
};

// Independent small-graph oracle. Expand each T4 arc explicitly and never
// use the production turn tables, route search, or edge pricing helpers.
inline Table enumerate(const nav_goal::RepairView& view, const std::set<std::size_t>& no_shift_sites) {
  using namespace nav_goal;
  Table table;
  const auto gears = {Gear::None, Gear::Forward, Gear::Reverse};
  const auto& hubs = view.graph.hubs();
  for (HubId i = 0; i < hubs.size(); ++i)
    for (std::size_t k = 0; k < kHeadings; ++k)
      if (hubs[i].seed.component & (1u << k))
        for (auto g : gears)
          table.ids.emplace(State{view.sites.at(i), k, g}, table.ids.size());

  const auto n = table.ids.size();
  auto& d = table.costs;
  d.assign(n, std::vector<double>(n, infinity));
  for (std::size_t i = 0; i < n; ++i) d[i][i] = 0;
  for (HubId i = 0; i < hubs.size(); ++i) {
    const auto site = view.sites.at(i);
    const auto mask = hubs[i].seed.component;
    for (const auto& turn : hubs[i].site.graph.arcs()) {
      if (!(mask & (1u << turn.from)) || !(mask & (1u << turn.to))) continue;
      for (auto g : gears) table.arc({site, turn.from, g}, {site, turn.to, g}, turn.cost);
    }
  }
  for (const auto& edge : view.graph.edges()) {
    const auto from = view.sites.at(edge.from), to = view.sites.at(edge.to);
    Gear first = Gear::None, last = Gear::None;
    for (const auto& segment : edge.motion.segments) {
      const auto action = segment.primitive.action;
      if (action == Action::Pivot) continue;
      last = action == Action::Forward ? Gear::Forward : Gear::Reverse;
      if (first == Gear::None) first = last;
    }
    for (auto g : gears) {
      const bool shift = g != Gear::None && first != Gear::None && first != g;
      if (shift && no_shift_sites.count(from)) continue;
      const double cost = edge.motion.cost.total() + (shift ? view.graph.switch_cost() : 0.);
      table.arc({from, edge.departure, g}, {to, edge.arrival, last == Gear::None ? g : last}, cost);
    }
  }
  for (std::size_t k = 0; k < n; ++k)
    for (std::size_t i = 0; i < n; ++i)
      if (std::isfinite(d[i][k]))
        for (std::size_t j = 0; j < n; ++j)
          d[i][j] = std::min(d[i][j], d[i][k] + d[k][j]);
  return table;
}
}  // namespace detail

inline Stats compare(const nav_goal::RepairView& reference, const nav_goal::RepairView& after,
                     const std::set<std::size_t>& no_shift_sites = {}) {
  // A deleted site can still be an intermediate on the reference shortest
  // path. Filter only the ordered endpoints after both closures are complete.
  const auto before = detail::enumerate(reference, no_shift_sites);
  const auto current = detail::enumerate(after, no_shift_sites);
  const std::set<std::size_t> live(after.sites.begin(), after.sites.end());
  Stats stats;
  for (const auto& [from, i] : before.ids) {
    if (!live.count(std::get<0>(from))) continue;
    for (const auto& [to, j] : before.ids) {
      const double old = before.costs[i][j];
      if (!std::isfinite(old) || !live.count(std::get<0>(to))) continue;
      ++stats.pairs;
      const double now = current.distance(from, to);
      if (!std::isfinite(now)) ++stats.lost;
      const double ratio = old > 0 ? now / old : (now == 0 ? 1. : detail::infinity);
      stats.max_ratio = std::max(stats.max_ratio, ratio);
    }
  }
  return stats;
}

}  // namespace prune_oracle
