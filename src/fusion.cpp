#include "nav_goal/fusion.hpp"
#include "sweep_detail.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace nav_goal {

std::optional<double> risk_score(const TerrainQuery& q, std::size_t heading,
                                 const FootprintConfig& cfg) {
  if (heading >= kHeadings || !std::isfinite(cfg.risk_kappa) || cfg.risk_kappa < 0 ||
      !std::isfinite(cfg.min_precision) || cfg.min_precision < 0)
    throw std::invalid_argument("invalid risk parameters");
  if (q.cell.hard_obstacle || q.status == TerrainStatus::HardObstacle) return 0.;
  if (q.status != TerrainStatus::Known) return std::nullopt;
  double score;
  const auto failure = detail::heading_risk(q.cell, heading, cfg, score);
  if (failure == SweepFailure::InvalidInput) throw std::invalid_argument("invalid observation");
  if (failure == SweepFailure::UnknownTerrain) return std::nullopt;
  return score;
}

FusionMap::FusionMap(const FusionConfig& cfg, double res, double ox, double oy)
    : cfg_(cfg), map_(res, ox, oy) {
  if (!std::isfinite(cfg.sigma0) || cfg.sigma0 <= 0 || !std::isfinite(cfg.beta) || cfg.beta < 0 ||
      !(cfg.gamma >= 0 && cfg.gamma <= 1) || !std::isfinite(cfg.precision_cap) ||
      cfg.precision_cap <= 0)
    throw std::invalid_argument("invalid fusion parameters");
}

FusionUpdate FusionMap::integrate(const ObservationFrame& frame) {
  const auto before = snapshot();
  if (seen_.count(frame.id)) return {false, false, before.version()};
  std::map<CellIndex, TerrainQuery> batch;
  for (const auto& z : register_frame(frame, before)) {
    const auto& obs = z.terrain;
    if (obs.status == TerrainStatus::Unknown) continue;
    const auto [pos, first] = batch.try_emplace(z.cell);
    auto& q = pos->second;
    if (first) {
      const auto prior = before.at(z.cell.i, z.cell.j);
      q.status = TerrainStatus::Known;
      q.cell.visit = prior.cell.visit == Visit::Visited ? Visit::Visited : Visit::Scanned;
      if (prior.status == TerrainStatus::Known) {
        q.cell.score = prior.cell.score;
        q.cell.precision = prior.cell.precision;
        for (auto& p : q.cell.precision) p *= cfg_.gamma;
      }
      q.pivot_allowed = true;
    }
    // A hard return dominates every other sample in this frame. A later
    // confirmed free observation starts with a fresh prior at that cell.
    if (q.cell.hard_obstacle) continue;
    q.source = obs.source;
    if (obs.cell.hard_obstacle) {
      q.status = TerrainStatus::HardObstacle;
      q.cell.hard_obstacle = true;
      q.cell.precision.fill(0);
      q.cell.score.fill(0);
      q.pivot_allowed = false;
      continue;
    }
    q.pivot_allowed &= obs.pivot_allowed;
    q.forbid_westward |= obs.forbid_westward;
    const auto w = 1. / (cfg_.sigma0 * cfg_.sigma0 * (1 + cfg_.beta * z.range_m * z.range_m));
    if (!std::isfinite(w) || w <= 0) throw std::invalid_argument("invalid observation weight");
    for (std::size_t k = 0; k < kHeadings; ++k) {
      if (obs.cell.precision[k] == 0) continue;
      auto& lambda = q.cell.precision[k];
      auto& mean = q.cell.score[k];
      lambda += w;
      if (!std::isfinite(lambda)) throw std::overflow_error("precision overflow");
      mean += (w / lambda) * (obs.cell.score[k] - mean);
    }
  }
  std::vector<CellUpdate> updates;
  for (auto& [cell, q] : batch) {
    for (auto& p : q.cell.precision) p = std::min(p, cfg_.precision_cap);
    updates.push_back({cell, q});
  }
  const bool changed = map_.apply(updates);
  seen_.insert(frame.id);
  return {true, changed, changed ? before.version() + 1 : before.version()};
}

bool FusionMap::mark_visited(const std::vector<CellIndex>& cells) {
  const auto before = snapshot();
  std::vector<CellUpdate> updates;
  for (auto cell : cells) {
    auto q = before.at(cell.i, cell.j);
    if (q.status != TerrainStatus::Known) continue;
    q.cell.visit = Visit::Visited;
    updates.push_back({cell, q});
  }
  return map_.apply(updates);
}

}  // namespace nav_goal
