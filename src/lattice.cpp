#include "nav_goal/lattice.hpp"
#include "sweep_detail.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace nav_goal {
namespace {

constexpr int stride = 10;
constexpr int di[] = {stride, 0, -stride, 0}, dj[] = {0, stride, 0, -stride};
constexpr double probe_m = 1.5;

bool same_terrain(const TerrainQuery& a, const TerrainQuery& b) {
  return a.status == b.status && a.cell.hard_obstacle == b.cell.hard_obstacle &&
         a.pivot_allowed == b.pivot_allowed && a.forbid_westward == b.forbid_westward &&
         a.cell.score == b.cell.score && a.cell.precision == b.cell.precision;
}

std::set<TileKey> tiles(const std::vector<CellIndex>& cells) {
  std::set<TileKey> keys;
  for (auto cell : cells) keys.insert(tile_address(cell).key);
  return keys;
}

}  // namespace

ObservedLattice::ObservedLattice(CellIndex origin, Vehicle car, MotionConfig cfg)
    : origin_(origin), car_(car), cfg_(cfg) {}

void ObservedLattice::refresh(const MapSnapshot& map, const std::vector<CellIndex>& observed) {
  if (map.cells_per_meter() != 5 || !detail::valid_motion_config({map, car_, cfg_.footprint}, cfg_) ||
      (previous_ && (previous_->version() > map.version() ||
                     previous_->origin_x_m() != map.origin_x_m() ||
                     previous_->origin_y_m() != map.origin_y_m())))
    throw std::invalid_argument("incompatible lattice snapshot or motion configuration");

  // T12's tile index narrows the search. Check individual swept cells as
  // the observation boundary often advances within an already active tile.
  std::set<ObjectId> stale;
  std::set<CellIndex> added;
  for (auto p : observed) {
    const auto q = map.at(p.i, p.j);
    if (q.status == TerrainStatus::Known &&
        (std::int64_t(p.i) - origin_.i) % stride == 0 &&
        (std::int64_t(p.j) - origin_.j) % stride == 0 && !ids_.count(p))
      added.insert(p);
    if (!previous_ || same_terrain(q, previous_->at(p.i, p.j))) continue;
    for (const auto obj : index_.affected(tile_address(p).key)) {
      if (stale.count(obj)) continue;
      const auto& cells = obj.kind == ObjectKind::Site
          ? sites_[obj.id].turns->affected_cells
          : sites_[obj.id / 8].roads[obj.id % 8].motion->affected_cells;
      if (std::binary_search(cells.begin(), cells.end(), p)) stale.insert(obj);
    }
  }
  for (auto obj : stale) {
    index_.erase(obj);
    if (obj.kind == ObjectKind::Site) sites_[obj.id].turns.reset();
    else sites_[obj.id / 8].roads[obj.id % 8].motion.reset();
  }
  for (auto cell : added) {
    ids_.emplace(cell, sites_.size());
    sites_.emplace_back().cell = cell;
  }
  previous_ = map;
}

RepairView ObservedLattice::update(const MapSnapshot& map, const std::vector<CellIndex>& observed,
                                   const SiteFilter& keep) {
  refresh(map, observed);
  stats_ = {};
  RepairView out{Roadmap(cfg_.switch_cost), {}, {}, {}, map.version()};
  for (std::size_t id = 0; id < sites_.size(); ++id) {
    auto& site = sites_[id];
    site.enabled = !keep || keep(site.cell, map.at(site.cell.i, site.cell.j));
    if (!site.enabled) continue;
    const double x = map.origin_x_m() + (site.cell.i + .5) / 5;
    const double y = map.origin_y_m() + (site.cell.j + .5) / 5;
    if (!site.turns) {
      site.turns = build_rotations(map, car_, x, y, cfg_);
      site.version = map.version();
      index_.replace({ObjectKind::Site, id}, tiles(site.turns->affected_cells));
      ++stats_.sites;
    }

    for (const auto& part : site.turns->graph.components()) {
      Seed seed;
      seed.cell = site.cell;
      seed.component = part.mask;
      bool frontier = false;
      for (std::size_t k = 0; k < kHeadings; ++k) {
        if (!(part.mask & (1u << k))) continue;
        site.hub[k] = out.graph.hubs().size();
        const double yaw = k * kPi / 4;
        seed.pose = {x, y, yaw};
        if (part.mask & (1u << ((k + 4) % kHeadings))) seed.roles.insert(SeedRole::Turnaround);
        if (k % 2 == 0) {
          const auto p = map.index(x + probe_m * std::cos(yaw), y + probe_m * std::sin(yaw));
          if (map.at(p.i, p.j).status == TerrainStatus::Unknown) frontier = true;
        }
      }
      const auto hub = out.graph.add_hub({std::move(seed), *site.turns, site.version});
      out.sites.push_back(id);
      if (frontier) out.frontiers.insert(hub);
    }
  }

  for (std::size_t id = 0; id < sites_.size(); ++id) {
    auto& site = sites_[id];
    if (!site.enabled) continue;
    for (std::size_t d = 0; d < 4; ++d) {
      const auto it = ids_.find({site.cell.i + di[d], site.cell.j + dj[d]});
      if (it == ids_.end()) continue;
      const auto& other = sites_[it->second];
      if (!other.enabled) continue;
      const auto shared = site.turns->graph.feasible_mask() & other.turns->graph.feasible_mask();
      for (std::size_t reverse = 0; reverse < 2; ++reverse) {
        const auto k = (2*d + 4*reverse) % kHeadings;
        if (!(shared & (1u << k))) continue;
        const auto from = site.hub[k], to = other.hub[k];
        const auto slot = 2*d + reverse, edge = 8*id + slot;
        auto& road = site.roads[slot];
        if (!road.motion) {
          const auto action = reverse ? Action::Reverse : Action::Forward;
          road.motion = evaluate_motion(map, car_, out.graph.hubs()[from].pose(k),
                                        {{action, stride * map.resolution_m(), 0}}, Gear::None,
                                        cfg_, out.graph.hubs()[to].pose(k));
          road.version = map.version();
          // Keep failed sweeps indexed too. New observations can reopen them.
          index_.replace({ObjectKind::Edge, edge}, tiles(road.motion->affected_cells));
          ++stats_.edges;
          stats_.blocked += !road.motion->ok();
        }
        if (!road.motion->ok()) continue;
        out.graph.add_edge({from, to, k, k, *road.motion, road.version});
        out.edges.push_back(edge);
      }
    }
  }
  return out;
}

}  // namespace nav_goal
