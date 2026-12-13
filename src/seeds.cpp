#include "nav_goal/seeds.hpp"
#include "sweep_detail.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <optional>
#include <stdexcept>
#include <utility>

namespace nav_goal {
namespace {

constexpr double kStep = kPi / 4;
constexpr int kGridLimit = 100000000;  // T2's coordinate range, also bounds probe offsets.
constexpr int dx[] = {1, 1, 0, -1, -1, -1, 0, 1};
constexpr int dy[] = {0, 1, 1, 1, 0, -1, -1, -1};

CellIndex along(CellIndex p, std::size_t k, int steps) {
  return {p.i + steps * dx[k], p.j + steps * dy[k]};
}

HeadingMask component_at(const RotationGraph& graph, std::size_t k) {
  for (const auto& c : graph.components())
    if (c.mask & (1u << k)) return c.mask;
  return 0;
}

bool wall(const TerrainQuery& q) {
  return q.status == TerrainStatus::HardObstacle ||
         (q.status == TerrainStatus::Known && q.cell.hard_obstacle);
}

bool known(const TerrainQuery& q) {
  return q.status == TerrainStatus::Known && !q.cell.hard_obstacle;
}

struct Evidence {
  bool walls{}, narrow{}, locked{}, open{};
  double gap{};
};

// Only physical or terrain rejections count. In particular a missing pose,
// a truncated pivot or a vehicle without pivot support is not a terrain lock.
bool blocked(const LocalRotations& site, std::size_t from, std::size_t to) {
  for (const auto& r : site.rejected) {
    if (r.from != from || r.to != to) continue;
    return r.reason == SweepFailure::HardObstacle || r.reason == SweepFailure::TraversabilityTooLow ||
           r.reason == SweepFailure::PivotDisallowedByTerrain || r.reason == SweepFailure::PivotScoreTooLow;
  }
  return false;
}

struct Proposal {
  Seed seed;
  std::array<bool, 2> outward{};  // Reachable openings in forward, reverse order.
};

struct Detector {
  const TerrainMap& map;
  const Vehicle& car;
  const SeedConfig& cfg;
  double res;

  Pose pose(CellIndex p, std::size_t k) const {
    return {map.origin_x_m() + (p.i + .5) * res, map.origin_y_m() + (p.j + .5) * res, k * kStep};
  }

  // Screen centers before requesting the full T4 sweep. The lateral samples
  // are point probes, not additional inflated vehicle footprints.
  Evidence inspect(CellIndex p, const TerrainQuery& q, std::size_t k) const {
    if (!known(q)) return {};
    const auto& fp = cfg.motion.footprint;
    const auto score = [&](std::size_t bin) -> std::optional<double> {
      double risk;
      const auto status = detail::heading_risk(q.cell, bin, fp, risk);
      if (status == SweepFailure::InvalidInput) throw std::invalid_argument("invalid heading score");
      if (status == SweepFailure::UnknownTerrain) return std::nullopt;
      return risk;
    };
    const auto current = score(k);
    if (!current || *current < fp.pass_threshold) return {};
    const auto left = score((k + 1) % 8), right = score((k + 7) % 8);
    const auto lateral = (k + 2) % 8;
    const int offset = static_cast<int>(std::round(cfg.side_widths * car.width_m /
                                                  (res * std::hypot(dx[k], dy[k]))));
    const auto a = along(p, lateral, offset), b = along(p, lateral, -offset);
    const auto l = map.at(a.i, a.j), r = map.at(b.i, b.j);
    Evidence e;
    e.walls = wall(l) && wall(r);
    e.narrow = (left && *left < fp.pass_threshold) || (right && *right < fp.pass_threshold);
    e.locked = car.supports_pivot && (!q.pivot_allowed || *current < fp.pivot_threshold ||
               (left && right && std::max(*left, *right) < fp.pivot_threshold));
    e.open = known(l) && known(r) && left && right && !e.locked &&
             std::min(*left, *right) >= fp.pass_threshold;
    if (cfg.use_opposite_gap) {
      const auto opposite = score((k + 4) % 8);
      if (opposite && *current - *opposite >= cfg.min_opposite_gap)
        e.gap = *current - *opposite;
    }
    return e;
  }

  void collect(CellIndex p, std::vector<Proposal>& proposals) const {
    const auto q = map.at(p.i, p.j);
    if (!known(q)) return;
    std::optional<LocalRotations> site;
    for (std::size_t k = 0; k < kHeadings; ++k) {
      const auto e = inspect(p, q, k);
      if (!e.walls && !e.narrow && !e.locked && !e.gap) continue;
      const auto start = pose(p, k);
      if (!site) site = build_rotations(map, car, start.x_m, start.y_m, cfg.motion);
      const auto component = component_at(site->graph, k);
      if (!component) continue;

      Proposal proposal;
      auto& s = proposal.seed;
      s.cell = p;
      s.pose = start;
      s.component = component;
      const auto left = (k + 1) % 8, right = (k + 7) % 8;
      const bool no_left = blocked(*site, left, left), no_right = blocked(*site, right, right);
      if (e.walls) s.reasons.insert(SeedReason::SideWalls);
      if (no_left || no_right) s.reasons.insert(SeedReason::NarrowHeadings);
      if (car.supports_pivot && (no_left || blocked(*site, k, left)) &&
          (no_right || blocked(*site, k, right)))
        s.reasons.insert(SeedReason::TurnLocked);
      if (!s.reasons.empty()) s.roles.insert(SeedRole::Bottleneck);
      if (e.gap > 0) {
        s.roles.insert(SeedRole::Directional);
        s.reasons.insert(SeedReason::OppositeGap);
        s.opposite_gap = e.gap;
      }
      if (s.roles.empty()) continue;

      const double length = res * std::hypot(dx[k], dy[k]);
      int exits = 0, denied = 0;
      for (int n : {0, 1}) {
        const auto next = along(p, k, n == 0 ? 1 : -1);
        const auto goal = pose(next, k);
        const MotionPrimitive step{n == 0 ? Action::Forward : Action::Reverse, length, 0};
        const auto edge = evaluate_motion(map, car, start, {step}, Gear::None, cfg.motion, goal);
        exits += edge.ok();
        denied += edge.verdict == Verdict::Blocked && edge.sweep_failure != SweepFailure::OutOfBounds;
        if (!s.roles.count(SeedRole::Bottleneck) ||
            !inspect(next, map.at(next.i, next.j), k).open) continue;
        // A one-way entrance may only admit travel into the restricted area.
        // It can be a portal but provides no evidence of a way back out.
        const MotionPrimitive back{n == 0 ? Action::Reverse : Action::Forward, length, 0};
        if (!edge.ok() && !evaluate_motion(map, car, goal, {back}, Gear::None, cfg.motion, start).ok())
          continue;
        s.roles.insert(SeedRole::Portal);
        s.reasons.insert(SeedReason::Opening);
        proposal.outward[n] = edge.ok();
      }
      if (!exits) continue;
      if (denied) s.reasons.insert(SeedReason::OneExit);
      proposals.push_back(std::move(proposal));
    }
  }

  std::optional<Seed> turn_site(const Seed& portal, int direction) const {
    const auto k = heading_bin(portal.pose.yaw_rad);
    const auto opposite = (k + 4) % 8;
    const double stride = res * std::hypot(dx[k], dy[k]);
    const int steps = static_cast<int>(std::floor(cfg.turn_search_m / stride + 1e-10));
    for (int n = 1; n <= steps; ++n) {
      const auto p = along(portal.cell, k, direction * n);
      const auto target = pose(p, k);
      const MotionPrimitive travel{direction > 0 ? Action::Forward : Action::Reverse, n * stride, 0};
      if (!evaluate_motion(map, car, portal.pose, {travel}, Gear::None, cfg.motion, target).ok())
        break;
      const auto site = build_rotations(map, car, target.x_m, target.y_m, cfg.motion);
      const auto component = component_at(site.graph, k);
      if (!(component & (1u << opposite))) continue;
      auto commands = site.graph.path(k, opposite)->commands();
      commands.insert(commands.begin(), travel);
      if (!evaluate_motion(map, car, portal.pose, commands, Gear::None, cfg.motion,
                           pose(p, opposite)).ok()) continue;
      return Seed{p, target, component, {SeedRole::Turnaround}, {SeedReason::ReachableTurn},
                  0, {{portal.pose, portal.component, std::move(commands)}}};
    }
    return std::nullopt;
  }
};

}  // namespace

bool seed_precedes(const Seed& a, const Seed& b) {
  if (a.priority() != b.priority()) return a.priority() > b.priority();
  if (a.opposite_gap != b.opposite_gap) return a.opposite_gap > b.opposite_gap;
  if (a.cell != b.cell) return a.cell < b.cell;
  return a.pose.yaw_rad < b.pose.yaw_rad;
}

bool Seed::protected_anchor() const {
  return roles.count(SeedRole::Portal) || roles.count(SeedRole::Turnaround);
}

int Seed::priority() const {
  // Protection outweighs any combination of the seven independent reasons.
  return (protected_anchor() ? 8 : 0) + static_cast<int>(reasons.size());
}

std::vector<Seed> find_seeds(const TerrainMap& map, const Vehicle& vehicle,
                             std::vector<CellIndex> cells, const SeedConfig& config) {
  const auto& motion = config.motion;
  const double res = map.resolution_m();
  const auto nonnegative = [](double x) { return std::isfinite(x) && x >= 0; };
  if (!detail::valid_motion_config({map, vehicle, motion.footprint}, motion) ||
      !nonnegative(config.spacing_m) ||
      !nonnegative(config.turn_search_m) || config.turn_search_m / res > kGridLimit ||
      !nonnegative(config.side_widths) || config.side_widths == 0 ||
      config.side_widths * vehicle.width_m / res > kGridLimit ||
      !(config.min_opposite_gap > 0 && config.min_opposite_gap <= 1))
    throw std::invalid_argument("invalid seed configuration");

  Detector detector{map, vehicle, config, res};
  std::sort(cells.begin(), cells.end());
  cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
  std::vector<Proposal> proposals;
  for (const auto p : cells) {
    if (p.i < -kGridLimit || p.i > kGridLimit || p.j < -kGridLimit || p.j > kGridLimit)
      throw std::invalid_argument("seed cell outside grid range");
    detector.collect(p, proposals);
  }
  std::sort(proposals.begin(), proposals.end(), [](const Proposal& a, const Proposal& b) {
    return seed_precedes(a.seed, b.seed);
  });

  std::map<std::pair<CellIndex, HeadingMask>, Seed> unique;
  const auto merge = [&](Seed s) {
    auto& kept = unique[{s.cell, s.component}];
    if (kept.roles.empty()) {
      kept = std::move(s);
      return;
    }
    kept.roles.insert(s.roles.begin(), s.roles.end());
    kept.reasons.insert(s.reasons.begin(), s.reasons.end());
    kept.opposite_gap = std::max(kept.opposite_gap, s.opposite_gap);
    for (auto& link : s.links) kept.links.push_back(std::move(link));
  };

  // Thin only equally classified proposals of the same orientation. Distinct
  // approaches to the same outside SCC must retain their own proofs.
  std::vector<const Proposal*> retained;
  for (const auto& p : proposals) {
    const auto& s = p.seed;
    if (config.spacing_m > 0 && std::any_of(retained.begin(), retained.end(), [&](const Proposal* other) {
      const auto& t = other->seed;
      return s.component == t.component && s.pose.yaw_rad == t.pose.yaw_rad &&
             s.reasons == t.reasons && p.outward == other->outward &&
             std::hypot(s.cell.i - t.cell.i, s.cell.j - t.cell.j) * res < config.spacing_m;
    })) continue;
    retained.push_back(&p);
    merge(s);
    if (!vehicle.supports_pivot) continue;
    for (int n : {0, 1}) {
      if (!p.outward[n]) continue;
      if (auto turn = detector.turn_site(s, n == 0 ? 1 : -1)) merge(std::move(*turn));
    }
  }
  std::vector<Seed> seeds;
  for (auto& item : unique) seeds.push_back(std::move(item.second));
  std::sort(seeds.begin(), seeds.end(), seed_precedes);
  return seeds;
}

std::vector<Seed> find_seeds(const Scene& scene, const Vehicle& vehicle, const SeedConfig& config) {
  std::vector<CellIndex> cells;
  for (int i = 0; i < scene.width(); ++i)
    for (int j = 0; j < scene.height(); ++j) cells.push_back({i, j});
  return find_seeds(SceneMap(scene), vehicle, std::move(cells), config);
}

}  // namespace nav_goal
