#include "nav_goal/repair.hpp"
#include "sweep_detail.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace nav_goal {
namespace {

std::set<TileKey> blocks(const std::vector<CellIndex>& cells) {
  std::set<TileKey> result;
  for (auto cell : cells) result.insert(tile_address(cell).key);
  return result;
}

}  // namespace

RepairGraph::RepairGraph(const Roadmap& initial, const MapSnapshot& snapshot,
                         const Vehicle& vehicle, const MotionConfig& config)
    : snapshot_(snapshot), vehicle_(vehicle), config_(config) {
  if (!detail::valid_motion_config({snapshot, vehicle, config.footprint}, config) ||
      initial.switch_cost() != config.switch_cost)
    throw std::invalid_argument("inconsistent repair configuration");
  std::map<CellIndex, std::size_t> ids;
  std::vector<std::size_t> site_of;
  for (const auto& hub : initial.hubs()) {
    const auto cell = hub.seed.cell;
    if (snapshot.index(hub.site.x_m, hub.site.y_m) != cell)
      throw std::invalid_argument("roadmap and snapshot grids disagree");
    const auto id = ids.try_emplace(cell, ids.size()).first->second;
    auto& site = sites_[id];
    if (!site.seeds.empty() &&
        std::hypot(hub.site.x_m - site.seeds.front().pose.x_m,
                   hub.site.y_m - site.seeds.front().pose.y_m) > 1e-8)
      throw std::invalid_argument("different hub positions in one cell");
    site.seeds.push_back(hub.seed);
    site_of.push_back(id);
    sites_due_.insert(id);
  }
  for (const auto& e : initial.edges()) {
    const auto id = edges_.size();
    Candidate candidate{site_of.at(e.from), site_of.at(e.to), e.departure, e.arrival, {}, {}};
    for (const auto& seg : e.motion.segments) candidate.commands.push_back(seg.primitive);
    sites_.at(candidate.from).incident.insert(id);
    sites_.at(candidate.to).incident.insert(id);
    edges_.emplace(id, std::move(candidate));
    edges_due_.insert(id);
  }
  repair();  // Do not trust initial motion certificates on a different snapshot.
}

void RepairGraph::withdraw(ObjectId object) {
  if (object.kind == ObjectKind::Edge) {
    edges_due_.insert(object.id);
  } else if (sites_due_.insert(object.id).second) {
    const auto& incident = sites_.at(object.id).incident;
    edges_due_.insert(incident.begin(), incident.end());
  }
}

void RepairGraph::invalidate(const MapChanges& changes) {
  if (changes.snapshot.version() < snapshot_.version() ||
      changes.base_version > changes.snapshot.version() ||
      changes.snapshot.resolution_m() != snapshot_.resolution_m() ||
      changes.snapshot.origin_x_m() != snapshot_.origin_x_m() ||
      changes.snapshot.origin_y_m() != snapshot_.origin_y_m())
    throw std::invalid_argument("incompatible snapshot");
  if (changes.snapshot.version() == snapshot_.version()) return;
  if (changes.base_version > snapshot_.version()) {
    // A consumption was missed. The latest dirty set alone is insufficient.
    for (const auto& site : sites_) withdraw({ObjectKind::Site, site.first});
  } else {
    for (const auto& keys : {&changes.dirty, &changes.hard_hits})
      for (auto key : *keys)
        for (auto object : index_.affected(key)) withdraw(object);
  }
  snapshot_ = changes.snapshot;
}

void RepairGraph::check_site(std::size_t id) {
  auto& site = sites_.at(id);
  const auto p = site.seeds.front().pose;
  auto turns = build_rotations(snapshot_, vehicle_, p.x_m, p.y_m, config_);
  auto deps = blocks(turns.affected_cells);
  std::vector<Hub> components;
  HeadingMask frontier = 0;
  for (const auto& part : turns.graph.components()) {
    Seed seed;
    seed.cell = site.seeds.front().cell;
    std::size_t representative = kHeadings;
    // Split/merge by heading overlap. Preserve protection conservatively.
    // Old entrance trajectories are not executable certificates on this map.
    for (const auto& old : site.seeds) {
      if (!(part.mask & old.component)) continue;
      seed.component = part.mask;
      const auto old_heading = heading_bin(old.pose.yaw_rad);
      if (representative == kHeadings && (part.mask & (1u << old_heading)))
        representative = old_heading;
      seed.roles.insert(old.roles.begin(), old.roles.end());
      seed.reasons.insert(old.reasons.begin(), old.reasons.end());
      seed.opposite_gap = std::max(seed.opposite_gap, old.opposite_gap);
    }
    if (!seed.component) continue;
    for (std::size_t k = 0; k < kHeadings; ++k) {
      if (!(part.mask & (1u << k))) continue;
      const double yaw = k * kPi / 4;
      if (representative == kHeadings) representative = k;
      const auto ahead = snapshot_.index(p.x_m + 1.5 * std::cos(yaw), p.y_m + 1.5 * std::sin(yaw));
      deps.insert(tile_address(ahead).key);
      if (snapshot_.at(ahead.i, ahead.j).status == TerrainStatus::Unknown) frontier |= 1u << k;
    }
    seed.pose = {p.x_m, p.y_m, representative * kPi / 4};
    components.push_back({std::move(seed), turns, snapshot_.version()});
  }
  index_.replace({ObjectKind::Site, id}, deps);
  site.components = std::move(components);
  site.frontier = frontier;
}

void RepairGraph::check_edge(std::size_t id) {
  auto& edge = edges_.at(id);
  const auto pose = [&](std::size_t site, std::size_t heading) {
    const auto& p = sites_.at(site).seeds.front().pose;
    return Pose{p.x_m, p.y_m, heading * kPi / 4};
  };
  auto checked = evaluate_motion(snapshot_, vehicle_, pose(edge.from, edge.departure),
                                 edge.commands, Gear::None, config_, pose(edge.to, edge.arrival));
  // The failed sweep includes the blocking/unknown sample. Its later
  // change will schedule this exact directed candidate for another try.
  index_.replace({ObjectKind::Edge, id}, blocks(checked.affected_cells));
  edge.checked = std::move(checked);
  edge.version = snapshot_.version();
}

RepairStats RepairGraph::repair(std::size_t budget) {
  RepairStats stats;
  while (budget && !sites_due_.empty()) {
    check_site(*sites_due_.begin());
    sites_due_.erase(sites_due_.begin());
    ++stats.sites;
    --budget;
  }
  while (budget && !edges_due_.empty()) {
    const auto id = *edges_due_.begin();
    check_edge(id);
    stats.blocked += !edges_.at(id).checked.ok();
    edges_due_.erase(edges_due_.begin());
    ++stats.edges;
    --budget;
  }
  return stats;
}

RepairView RepairGraph::view() const {
  RepairView out{Roadmap(config_.switch_cost), {}, {}, {}, snapshot_.version()};
  std::map<std::pair<std::size_t, std::size_t>, HubId> by_heading;
  for (const auto& [id, site] : sites_) {
    if (sites_due_.count(id)) continue;
    for (const auto& hub : site.components) {
      const auto index = out.graph.add_hub(hub);
      out.sites.push_back(id);
      if (site.frontier & hub.seed.component) out.frontiers.insert(index);
      for (std::size_t k = 0; k < kHeadings; ++k)
        if (hub.seed.component & (1u << k)) by_heading[{id, k}] = index;
    }
  }
  for (const auto& [id, e] : edges_) {
    if (edges_due_.count(id) || !e.checked.ok()) continue;
    const auto a = by_heading.find({e.from, e.departure}), b = by_heading.find({e.to, e.arrival});
    if (a == by_heading.end() || b == by_heading.end() || a->second == b->second) continue;
    out.graph.add_edge({a->second, b->second, e.departure, e.arrival, e.checked, e.version});
    out.edges.push_back(id);
  }
  return out;
}

bool RepairGraph::erase_edge(std::size_t id) {
  const auto it = edges_.find(id);
  if (it == edges_.end()) return false;
  sites_.at(it->second.from).incident.erase(id);
  sites_.at(it->second.to).incident.erase(id);
  index_.erase({ObjectKind::Edge, id});
  edges_due_.erase(id);
  edges_.erase(it);
  return true;
}

bool RepairGraph::erase_site(std::size_t id) {
  const auto it = sites_.find(id);
  if (it == sites_.end()) return false;
  auto& incident = it->second.incident;
  while (!incident.empty()) erase_edge(*incident.begin());
  index_.erase({ObjectKind::Site, id});
  sites_due_.erase(id);
  sites_.erase(it);
  return true;
}

}  // namespace nav_goal
