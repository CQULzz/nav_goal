#include "nav_goal/footprint.hpp"
#include "sweep_detail.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace nav_goal {

SweepFailure detail::heading_risk(const Cell& cell, std::size_t bin, const FootprintConfig& config,
                                  double& risk) {
  if (bin >= kHeadings) return SweepFailure::InvalidInput;
  const double score = cell.score[bin], prec = cell.precision[bin];
  if (!std::isfinite(score) || score < 0.0 || score > 1.0 || !std::isfinite(prec) || prec < 0.0)
    return SweepFailure::InvalidInput;
  if (prec <= config.min_precision) return SweepFailure::UnknownTerrain;
  risk = score;
  if (config.risk_kappa > 0)
    risk = std::clamp(score - config.risk_kappa / std::sqrt(prec), 0.0, 1.0);
  return SweepFailure::None;
}

namespace {

constexpr double kMaxCellCoord = 1e8;
constexpr double kZeroMotionEps = 1e-12;
constexpr std::size_t kCompactThreshold = 16384;

bool valid_vehicle(const Vehicle& vehicle) {
  return std::isfinite(vehicle.length_m) && vehicle.length_m > 0.0 &&
         std::isfinite(vehicle.width_m) && vehicle.width_m > 0.0 &&
         std::isfinite(vehicle.min_turn_radius_m) && vehicle.min_turn_radius_m >= 0.0;
}

bool valid_map(const TerrainMap& map) {
  return std::isfinite(map.resolution_m()) && map.resolution_m() > 0.0 &&
         std::isfinite(map.origin_x_m()) && std::isfinite(map.origin_y_m()) &&
         map.cells_per_meter() >= 0;
}

bool valid_config(const FootprintConfig& config) {
  return std::isfinite(config.margin_m) && config.margin_m >= 0.0 &&
         std::isfinite(config.max_translation_step_m) && config.max_translation_step_m > 0.0 &&
         std::isfinite(config.max_rotation_step_rad) && config.max_rotation_step_rad > 0.0 &&
         std::isfinite(config.max_corner_step_m) && config.max_corner_step_m > 0.0 &&
         config.max_samples > 0 &&
         std::isfinite(config.pass_threshold) && config.pass_threshold >= 0.0 &&
         config.pass_threshold <= 1.0 &&
         std::isfinite(config.pivot_threshold) && config.pivot_threshold >= 0.0 &&
         config.pivot_threshold <= 1.0 &&
         std::isfinite(config.min_precision) && config.min_precision >= 0.0 &&
         std::isfinite(config.risk_kappa) && config.risk_kappa >= 0.0;
}

bool valid_pose(const Pose& pose) {
  return std::isfinite(pose.x_m) && std::isfinite(pose.y_m) && std::isfinite(pose.yaw_rad);
}

double cell_min(int index, double origin, double res, int cpm) {
  if (cpm > 0) return origin + static_cast<double>(index) / cpm;
  return origin + static_cast<double>(index) * res;
}

double cell_center(int index, double origin, double res, int cpm) {
  if (cpm > 0) return origin + (static_cast<double>(index) + 0.5) / cpm;
  return origin + (static_cast<double>(index) + 0.5) * res;
}

bool world_to_cell_axis(double coord, double origin, double res, int cpm, int& out) {
  const double scaled = (cpm > 0) ? (coord - origin) * cpm : (coord - origin) / res;
  if (!std::isfinite(scaled) || scaled < -kMaxCellCoord || scaled > kMaxCellCoord) return false;
  int idx = static_cast<int>(std::floor(scaled));
  if (coord < cell_min(idx, origin, res, cpm)) {
    --idx;
  } else if (coord >= cell_min(idx + 1, origin, res, cpm)) {
    ++idx;
  }
  out = idx;
  return true;
}

void compact_cells(std::vector<CellIndex>& cells) {
  std::sort(cells.begin(), cells.end());
  cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
}

void append_cells(std::vector<CellIndex>& dst, const std::vector<CellIndex>& src) {
  dst.insert(dst.end(), src.begin(), src.end());
  if (dst.size() > kCompactThreshold) compact_cells(dst);
}

// Compute all grid cells overlapped by the vehicle OBB (strictly positive overlap up to tiny
// floating-point noise tolerance). Returns false only when coordinates exceed int cell bounds.
bool rasterize_footprint(const TerrainMap& map, const Vehicle& vehicle, const Pose& pose,
                         double margin_m, std::vector<CellIndex>& out, CellIndex& center_out) {
  out.clear();
  const double res = map.resolution_m();
  const double ox = map.origin_x_m();
  const double oy = map.origin_y_m();
  const int cpm = map.cells_per_meter();

  const double hx = 0.5 * vehicle.length_m + margin_m;
  const double hy = 0.5 * vehicle.width_m + margin_m;
  const double yaw = wrap_yaw(pose.yaw_rad);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double ex = hx * std::abs(c) + hy * std::abs(s);
  const double ey = hx * std::abs(s) + hy * std::abs(c);

  int ic = 0, jc = 0, i_min = 0, i_max = 0, j_min = 0, j_max = 0;
  if (!world_to_cell_axis(pose.x_m, ox, res, cpm, ic) ||
      !world_to_cell_axis(pose.y_m, oy, res, cpm, jc) ||
      !world_to_cell_axis(pose.x_m - ex, ox, res, cpm, i_min) ||
      !world_to_cell_axis(pose.x_m + ex, ox, res, cpm, i_max) ||
      !world_to_cell_axis(pose.y_m - ey, oy, res, cpm, j_min) ||
      !world_to_cell_axis(pose.y_m + ey, oy, res, cpm, j_max)) {
    return false;
  }
  center_out = {ic, jc};

  const double r_h = 0.5 * res;
  const double r_proj = r_h * (std::abs(c) + std::abs(s));
  const double scale = std::max(1.0, std::max(std::abs(pose.x_m), std::abs(pose.y_m)));
  const double touch_eps = std::min(1e-12 * scale, 1e-6 * std::min(r_h, std::min(hx, hy)));

  bool has_center = false;
  for (int i = i_min - 1; i <= i_max + 1; ++i) {
    const double dx = cell_center(i, ox, res, cpm) - pose.x_m;
    if (std::abs(dx) >= r_h + ex - touch_eps) continue;
    for (int j = j_min - 1; j <= j_max + 1; ++j) {
      const double dy = cell_center(j, oy, res, cpm) - pose.y_m;
      if (std::abs(dy) >= r_h + ey - touch_eps) continue;
      const double u = dx * c + dy * s;
      if (std::abs(u) >= hx + r_proj - touch_eps) continue;
      const double v = -dx * s + dy * c;
      if (std::abs(v) >= hy + r_proj - touch_eps) continue;
      out.push_back({i, j});
      if (i == ic && j == jc) has_center = true;
    }
  }
  if (!has_center) {
    out.push_back(center_out);
    std::sort(out.begin(), out.end());
  }
  return true;
}

SweepResult make_invalid() {
  SweepResult r;
  r.verdict = Verdict::Invalid;
  r.failure = SweepFailure::InvalidInput;
  return r;
}

int failure_priority(SweepFailure failure) {
  // InvalidInput > HardObstacle > OutOfBounds > UnknownTerrain ("硬障碍优先").
  switch (failure) {
    case SweepFailure::InvalidInput: return 4;
    case SweepFailure::HardObstacle: return 3;
    case SweepFailure::OutOfBounds: return 2;
    case SweepFailure::UnknownTerrain: return 1;
    default: return 0;
  }
}

Verdict verdict_for(SweepFailure failure) {
  switch (failure) {
    case SweepFailure::None: return Verdict::Feasible;
    case SweepFailure::InvalidInput: return Verdict::Invalid;
    case SweepFailure::SampleLimitExceeded: return Verdict::Timeout;
    case SweepFailure::UnknownTerrain: return Verdict::Unknown;
    case SweepFailure::HardObstacle:
    case SweepFailure::OutOfBounds:
    case SweepFailure::TraversabilityTooLow:
    case SweepFailure::PivotUnsupported:
    case SweepFailure::PivotDisallowedByTerrain:
    case SweepFailure::PivotScoreTooLow:
      return Verdict::Blocked;
  }
  return Verdict::Invalid;
}

struct EnvelopeOutcome {
  SweepFailure failure{SweepFailure::None};
  bool has_cell{false};
  CellIndex cell{};
  CellIndex center_cell{};
  TerrainQuery center_query{};
};

EnvelopeOutcome eval_collision_envelope(const TerrainMap& map, const Vehicle& vehicle,
                                        const Pose& pose, const FootprintConfig& config,
                                        std::vector<CellIndex>& pose_cells) {
  EnvelopeOutcome outcome;
  if (!rasterize_footprint(map, vehicle, pose, config.margin_m, pose_cells, outcome.center_cell)) {
    outcome.failure = SweepFailure::OutOfBounds;
    outcome.has_cell = false;
    return outcome;
  }

  bool saw_center = false;
  for (const CellIndex& cell_idx : pose_cells) {
    const TerrainQuery q = map.at(cell_idx.i, cell_idx.j);
    if (cell_idx == outcome.center_cell) {
      outcome.center_query = q;
      saw_center = true;
    }
    SweepFailure cell_failure = SweepFailure::None;
    if (q.status == TerrainStatus::Invalid) {
      cell_failure = SweepFailure::InvalidInput;
    } else if (q.status == TerrainStatus::HardObstacle || q.cell.hard_obstacle) {
      cell_failure = SweepFailure::HardObstacle;
    } else if (q.status == TerrainStatus::OutOfBounds) {
      cell_failure = SweepFailure::OutOfBounds;
    } else if (q.status == TerrainStatus::Unknown) {
      cell_failure = SweepFailure::UnknownTerrain;
    } else if (q.status != TerrainStatus::Known) {
      cell_failure = SweepFailure::InvalidInput;
    }

    if (failure_priority(cell_failure) > failure_priority(outcome.failure)) {
      outcome.failure = cell_failure;
      outcome.has_cell = true;
      outcome.cell = cell_idx;
    }
  }
  if (!saw_center) outcome.center_query = map.at(outcome.center_cell.i, outcome.center_cell.j);
  return outcome;
}

SweepFailure yaw_risk(const Cell& cell, double yaw, const FootprintConfig& config, double& out) {
  if (!config.interpolate_half_bins)
    return detail::heading_risk(cell, heading_bin(yaw), config, out);
  const auto bin = static_cast<std::size_t>(std::floor(wrap_yaw(yaw) * 8 / kPi + .5 + 1e-14)) % 16;
  const auto status = detail::heading_risk(cell, bin / 2, config, out);
  if (status != SweepFailure::None || bin % 2 == 0) return status;
  double next;
  const auto other = detail::heading_risk(cell, (bin / 2 + 1) % kHeadings, config, next);
  if (other == SweepFailure::None) out = (out + next) / 2;
  return other;
}

SweepFailure eval_heading_score(const TerrainQuery& center_query, double yaw_rad,
                                double threshold, const FootprintConfig& config,
                                SweepFailure low_score_failure, double* risk_out = nullptr) {
  double risk_score;
  const auto status = yaw_risk(center_query.cell, yaw_rad, config, risk_score);
  if (status != SweepFailure::None) return status;
  if (risk_out) *risk_out = risk_score;
  return risk_score >= threshold ? SweepFailure::None : low_score_failure;
}

void set_failure(SweepResult& result, SweepFailure failure, const Pose& pose,
                 bool has_cell, CellIndex cell) {
  result.verdict = verdict_for(failure);
  result.failure = failure;
  result.has_failure_pose = true;
  result.first_failure_pose = {pose.x_m, pose.y_m, wrap_yaw(pose.yaw_rad)};
  result.has_failure_cell = has_cell;
  result.first_failure_cell = cell;
}

bool compute_steps(const Vehicle& vehicle, double ds, double abs_dyaw,
                   const FootprintConfig& config, std::size_t remaining_samples,
                   std::size_t& steps_out) {
  const double corner_radius = 0.5 * std::hypot(vehicle.length_m, vehicle.width_m);
  const double corner_motion = ds + corner_radius * abs_dyaw;
  double needed = 0.0;
  if (ds > 0.0) needed = std::max(needed, ds / config.max_translation_step_m);
  if (abs_dyaw > 0.0) needed = std::max(needed, abs_dyaw / config.max_rotation_step_rad);
  if (corner_motion > 0.0) needed = std::max(needed, corner_motion / config.max_corner_step_m);
  if (!std::isfinite(needed)) return false;
  if (needed == 0.0) {
    steps_out = 0;
    return true;
  }
  const double ceil_steps = std::ceil(needed);
  if (ceil_steps > static_cast<double>(remaining_samples)) return false;
  steps_out = std::max<std::size_t>(1, static_cast<std::size_t>(ceil_steps));
  return steps_out <= remaining_samples;
}

// Run pivot sweep into `result`. If `include_start_sample` is false, caller already counted
// the start sample in `result.samples_checked` for translation/collision, though we still
// verify start-heading pivot score and terrain permission.
bool run_pivot_segment(const TerrainMap& map, const Vehicle& vehicle, double x_m, double y_m,
                       double start_yaw, double delta_yaw, const FootprintConfig& config,
                       bool include_start_sample, SweepResult& result,
                       std::vector<Pose>* trace = nullptr, bool collect_cells = true) {
  const Pose start_pose{x_m, y_m, wrap_yaw(start_yaw)};
  if (!vehicle.supports_pivot) {
    set_failure(result, SweepFailure::PivotUnsupported, start_pose, false, {});
    return false;
  }

  const std::size_t base_needed = include_start_sample ? 1 : 0;
  if (result.samples_checked + base_needed > config.max_samples) {
    set_failure(result, SweepFailure::SampleLimitExceeded, start_pose, false, {});
    return false;
  }
  std::size_t steps = 0;
  const std::size_t remaining = config.max_samples - result.samples_checked - base_needed;
  if (!compute_steps(vehicle, 0.0, std::abs(delta_yaw), config, remaining, steps)) {
    set_failure(result, SweepFailure::SampleLimitExceeded, start_pose, false, {});
    return false;
  }

  std::vector<CellIndex> pose_cells;
  TerrainQuery center_query;
  CellIndex center_cell{};
  bool have_center = false;

  // Phase 1: check collision envelope across the entire rotation arc first ("硬障碍优先").
  std::vector<Pose> sampled_poses;
  sampled_poses.reserve(steps + 1);
  const double base_yaw = result.swept_yaw_rad;
  for (std::size_t s = 0; s <= steps; ++s) {
    const double t = (steps == 0) ? 0.0 : static_cast<double>(s) / static_cast<double>(steps);
    const Pose p{x_m, y_m, wrap_yaw(start_yaw + t * delta_yaw)};
    sampled_poses.push_back(p);
    if (s > 0 || include_start_sample) ++result.samples_checked;
    if (s > 0) result.swept_yaw_rad = base_yaw + t * delta_yaw;

    const EnvelopeOutcome env = eval_collision_envelope(map, vehicle, p, config, pose_cells);
    if (collect_cells) append_cells(result.affected_cells, pose_cells);
    if (!have_center) {
      center_query = env.center_query;
      center_cell = env.center_cell;
      have_center = true;
    }
    if (env.failure != SweepFailure::None) {
      set_failure(result, env.failure, p, env.has_cell, env.cell);
      return false;
    }
  }

  // Phase 2: terrain pivot permission and directional interval score gating.
  // Verify heading precision (Unknown) before terrain pivot flags/thresholds.
  for (const Pose& p : sampled_poses) {
    double score;
    const auto status = yaw_risk(center_query.cell, p.yaw_rad, config, score);
    if (status != SweepFailure::None) {
      set_failure(result, status, p, true, center_cell);
      return false;
    }
  }

  if (!center_query.pivot_allowed) {
    set_failure(result, SweepFailure::PivotDisallowedByTerrain, start_pose, true, center_cell);
    return false;
  }

  for (const Pose& p : sampled_poses) {
    const SweepFailure score_fail = eval_heading_score(
        center_query, p.yaw_rad, config.pivot_threshold, config, SweepFailure::PivotScoreTooLow);
    if (score_fail != SweepFailure::None) {
      set_failure(result, score_fail, p, true, center_cell);
      return false;
    }
  }

  if (trace) trace->swap(sampled_poses);
  return true;
}

bool eval_single_pose_into(const TerrainMap& map, const Vehicle& vehicle, const Pose& pose,
                           const FootprintConfig& config, SweepResult& result,
                           std::vector<CellIndex>& scratch, detail::CenterSample* center = nullptr,
                           bool collect_cells = true) {
  ++result.samples_checked;
  const EnvelopeOutcome env = eval_collision_envelope(map, vehicle, pose, config, scratch);
  if (collect_cells) append_cells(result.affected_cells, scratch);
  if (env.failure != SweepFailure::None) {
    set_failure(result, env.failure, pose, env.has_cell, env.cell);
    return false;
  }
  if (center) {
    center->index = env.center_cell;
    center->forbid_westward = env.center_query.forbid_westward;
  }
  const SweepFailure score_fail = eval_heading_score(
      env.center_query, pose.yaw_rad, config.pass_threshold, config,
      SweepFailure::TraversabilityTooLow, center ? &center->risk_score : nullptr);
  if (score_fail != SweepFailure::None) {
    set_failure(result, score_fail, pose, true, env.center_cell);
    return false;
  }
  return true;
}

}  // namespace

bool detail::world_to_cell(const TerrainMap& map, double x, double y, CellIndex& out) {
  return valid_map(map) &&
         world_to_cell_axis(x, map.origin_x_m(), map.resolution_m(), map.cells_per_meter(), out.i) &&
         world_to_cell_axis(y, map.origin_y_m(), map.resolution_m(), map.cells_per_meter(), out.j);
}

bool detail::MotionSweep::valid() const {
  return valid_map(map) && valid_vehicle(vehicle) && valid_config(config);
}

bool detail::MotionSweep::travel_steps(const Pose& start, double length, double delta,
                                       std::size_t& steps) {
  const std::size_t remaining = config.max_samples - result.samples_checked;
  // Never alias complete turns, even if a caller relaxes the T2 step limits.
  auto bounds = config;
  bounds.max_rotation_step_rad = std::min(bounds.max_rotation_step_rad, kPi / 4);
  if (remaining < 2 || !compute_steps(vehicle, length, std::abs(delta), bounds,
                                       remaining - 1, steps)) {
    set_failure(result, SweepFailure::SampleLimitExceeded, start, false, {});
    return false;
  }
  steps = std::max<std::size_t>(1, steps);
  return true;
}

bool detail::MotionSweep::sample(const Pose& pose, CenterSample& center) {
  return eval_single_pose_into(map, vehicle, pose, config, result, scratch, &center, collect_cells);
}

bool detail::MotionSweep::pivot(const Pose& start, double delta, std::vector<Pose>& samples) {
  return run_pivot_segment(map, vehicle, start.x_m, start.y_m, start.yaw_rad, delta, config,
                           true, result, &samples, collect_cells);
}

void detail::MotionSweep::finish() { compact_cells(result.affected_cells); }

const char* verdict_name(Verdict verdict) {
  switch (verdict) {
    case Verdict::Feasible: return "feasible";
    case Verdict::Blocked: return "blocked";
    case Verdict::Unknown: return "unknown";
    case Verdict::Timeout: return "timeout";
    case Verdict::Invalid: return "invalid";
  }
  return "invalid";
}

const char* sweep_failure_name(SweepFailure failure) {
  switch (failure) {
    case SweepFailure::None: return "none";
    case SweepFailure::InvalidInput: return "invalid_input";
    case SweepFailure::SampleLimitExceeded: return "sample_limit_exceeded";
    case SweepFailure::HardObstacle: return "hard_obstacle";
    case SweepFailure::OutOfBounds: return "out_of_bounds";
    case SweepFailure::UnknownTerrain: return "unknown_terrain";
    case SweepFailure::TraversabilityTooLow: return "traversability_too_low";
    case SweepFailure::PivotUnsupported: return "pivot_unsupported";
    case SweepFailure::PivotDisallowedByTerrain: return "pivot_disallowed_by_terrain";
    case SweepFailure::PivotScoreTooLow: return "pivot_score_too_low";
  }
  return "invalid_input";
}

double shortest_yaw_delta(double from_rad, double to_rad) {
  const double a = wrap_yaw(from_rad);
  const double b = wrap_yaw(to_rad);
  double diff = b - a;
  if (diff <= -kPi) {
    diff += 2.0 * kPi;
  } else if (diff > kPi) {
    diff -= 2.0 * kPi;
  }
  return diff;
}

std::vector<CellIndex> footprint_cells(const TerrainMap& map, const Vehicle& vehicle,
                                       const Pose& pose, double margin_m) {
  if (!valid_map(map) || !valid_vehicle(vehicle) || !valid_pose(pose) ||
      !std::isfinite(margin_m) || margin_m < 0.0) {
    throw std::invalid_argument("invalid footprint_cells argument");
  }
  std::vector<CellIndex> cells;
  CellIndex center{};
  if (!rasterize_footprint(map, vehicle, pose, margin_m, cells, center)) {
    throw std::out_of_range("pose exceeds representable cell index range");
  }
  return cells;
}

std::vector<CellIndex> footprint_cells(const Scene& scene, const Vehicle& vehicle,
                                       const Pose& pose, double margin_m) {
  return footprint_cells(SceneMap(scene), vehicle, pose, margin_m);
}

SweepResult check_pose(const TerrainMap& map, const Vehicle& vehicle, const Pose& pose,
                       const FootprintConfig& config) {
  if (!valid_map(map) || !valid_vehicle(vehicle) || !valid_pose(pose) || !valid_config(config)) {
    return make_invalid();
  }
  SweepResult result;
  std::vector<CellIndex> scratch;
  eval_single_pose_into(map, vehicle, pose, config, result, scratch);
  compact_cells(result.affected_cells);
  return result;
}

SweepResult check_pose(const Scene& scene, const Vehicle& vehicle, const Pose& pose,
                       const FootprintConfig& config) {
  return check_pose(SceneMap(scene), vehicle, pose, config);
}

SweepResult check_translation(const TerrainMap& map, const Vehicle& vehicle,
                              double start_x_m, double start_y_m, double end_x_m,
                              double end_y_m, double yaw_rad, const FootprintConfig& config) {
  if (!valid_map(map) || !valid_vehicle(vehicle) || !valid_config(config) ||
      !std::isfinite(start_x_m) || !std::isfinite(start_y_m) ||
      !std::isfinite(end_x_m) || !std::isfinite(end_y_m) || !std::isfinite(yaw_rad)) {
    return make_invalid();
  }
  const double yaw = wrap_yaw(yaw_rad);
  const double dx = end_x_m - start_x_m;
  const double dy = end_y_m - start_y_m;
  const double ds = std::hypot(dx, dy);

  SweepResult result;
  std::size_t steps = 0;
  if (!compute_steps(vehicle, ds, 0.0, config, config.max_samples - 1, steps)) {
    set_failure(result, SweepFailure::SampleLimitExceeded, {start_x_m, start_y_m, yaw}, false, {});
    return result;
  }

  std::vector<CellIndex> scratch;
  for (std::size_t s = 0; s <= steps; ++s) {
    const double t = (steps == 0) ? 0.0 : static_cast<double>(s) / static_cast<double>(steps);
    const Pose p = (s == steps && steps > 0)
                       ? Pose{end_x_m, end_y_m, yaw}
                       : Pose{start_x_m + t * dx, start_y_m + t * dy, yaw};
    if (s > 0) result.swept_distance_m = t * ds;
    if (!eval_single_pose_into(map, vehicle, p, config, result, scratch)) break;
  }
  compact_cells(result.affected_cells);
  return result;
}

SweepResult check_translation(const Scene& scene, const Vehicle& vehicle,
                              double start_x_m, double start_y_m, double end_x_m,
                              double end_y_m, double yaw_rad, const FootprintConfig& config) {
  return check_translation(SceneMap(scene), vehicle, start_x_m, start_y_m, end_x_m, end_y_m,
                           yaw_rad, config);
}

SweepResult check_pivot_delta(const TerrainMap& map, const Vehicle& vehicle,
                              double x_m, double y_m, double start_yaw_rad,
                              double delta_yaw_rad, const FootprintConfig& config) {
  if (!valid_map(map) || !valid_vehicle(vehicle) || !valid_config(config) ||
      !std::isfinite(x_m) || !std::isfinite(y_m) ||
      !std::isfinite(start_yaw_rad) || !std::isfinite(delta_yaw_rad)) {
    return make_invalid();
  }
  SweepResult result;
  run_pivot_segment(map, vehicle, x_m, y_m, wrap_yaw(start_yaw_rad), delta_yaw_rad,
                    config, true, result);
  compact_cells(result.affected_cells);
  return result;
}

SweepResult check_pivot_delta(const Scene& scene, const Vehicle& vehicle,
                              double x_m, double y_m, double start_yaw_rad,
                              double delta_yaw_rad, const FootprintConfig& config) {
  return check_pivot_delta(SceneMap(scene), vehicle, x_m, y_m, start_yaw_rad, delta_yaw_rad,
                           config);
}

SweepResult check_pivot(const TerrainMap& map, const Vehicle& vehicle,
                        double x_m, double y_m, double start_yaw_rad, double end_yaw_rad,
                        RotationDirection direction, const FootprintConfig& config) {
  if (!valid_map(map) || !valid_vehicle(vehicle) || !valid_config(config) ||
      !std::isfinite(x_m) || !std::isfinite(y_m) ||
      !std::isfinite(start_yaw_rad) || !std::isfinite(end_yaw_rad)) {
    return make_invalid();
  }
  const double a = wrap_yaw(start_yaw_rad);
  const double b = wrap_yaw(end_yaw_rad);
  double delta = 0.0;
  switch (direction) {
    case RotationDirection::Shortest:
      delta = shortest_yaw_delta(a, b);
      break;
    case RotationDirection::CounterClockwise:
      delta = wrap_yaw(b - a);
      break;
    case RotationDirection::Clockwise: {
      const double cw = wrap_yaw(a - b);
      delta = (cw == 0.0) ? 0.0 : -cw;
      break;
    }
    default:
      return make_invalid();
  }
  return check_pivot_delta(map, vehicle, x_m, y_m, a, delta, config);
}

SweepResult check_pivot(const Scene& scene, const Vehicle& vehicle,
                        double x_m, double y_m, double start_yaw_rad, double end_yaw_rad,
                        RotationDirection direction, const FootprintConfig& config) {
  return check_pivot(SceneMap(scene), vehicle, x_m, y_m, start_yaw_rad, end_yaw_rad,
                     direction, config);
}

SweepResult check_adjacent_rotation(const TerrainMap& map, const Vehicle& vehicle,
                                    double x_m, double y_m, std::size_t from_bin,
                                    std::size_t to_bin, const FootprintConfig& config) {
  if (from_bin >= kHeadings || to_bin >= kHeadings) return make_invalid();
  double delta = 0.0;
  if ((from_bin + 1) % kHeadings == to_bin) {
    delta = kPi / 4.0;
  } else if ((from_bin + kHeadings - 1) % kHeadings == to_bin) {
    delta = -kPi / 4.0;
  } else {
    return make_invalid();
  }
  return check_pivot_delta(map, vehicle, x_m, y_m, static_cast<double>(from_bin) * kPi / 4.0,
                           delta, config);
}

SweepResult check_adjacent_rotation(const Scene& scene, const Vehicle& vehicle,
                                    double x_m, double y_m, std::size_t from_bin,
                                    std::size_t to_bin, const FootprintConfig& config) {
  return check_adjacent_rotation(SceneMap(scene), vehicle, x_m, y_m, from_bin, to_bin, config);
}

SweepResult check_trajectory(const TerrainMap& map, const Vehicle& vehicle,
                             const std::vector<Pose>& samples,
                             const FootprintConfig& config) {
  if (!valid_map(map) || !valid_vehicle(vehicle) || !valid_config(config) || samples.empty()) {
    return make_invalid();
  }
  for (const Pose& p : samples) {
    if (!valid_pose(p)) return make_invalid();
  }

  SweepResult result;
  std::vector<CellIndex> scratch;
  if (samples.size() == 1) {
    eval_single_pose_into(map, vehicle, samples.front(), config, result, scratch);
    compact_cells(result.affected_cells);
    return result;
  }

  bool start_checked = false;
  for (std::size_t seg = 0; seg + 1 < samples.size(); ++seg) {
    const Pose& a = samples[seg];
    const Pose& b = samples[seg + 1];
    const double dx = b.x_m - a.x_m;
    const double dy = b.y_m - a.y_m;
    const double ds = std::hypot(dx, dy);
    const double dyaw = shortest_yaw_delta(a.yaw_rad, b.yaw_rad);

    if (ds <= kZeroMotionEps && std::abs(dyaw) > kZeroMotionEps) {
      if (!run_pivot_segment(map, vehicle, a.x_m, a.y_m, wrap_yaw(a.yaw_rad), dyaw,
                             config, !start_checked, result)) {
        break;
      }
      start_checked = true;
      continue;
    }

    if (!start_checked) {
      if (result.samples_checked >= config.max_samples) {
        set_failure(result, SweepFailure::SampleLimitExceeded, a, false, {});
        break;
      }
      if (!eval_single_pose_into(map, vehicle, a, config, result, scratch)) break;
      start_checked = true;
    }

    std::size_t steps = 0;
    const std::size_t remaining = config.max_samples - result.samples_checked;
    if (!compute_steps(vehicle, ds, std::abs(dyaw), config, remaining, steps)) {
      set_failure(result, SweepFailure::SampleLimitExceeded, a, false, {});
      break;
    }

    bool ok = true;
    const double base_dist = result.swept_distance_m;
    const double base_yaw = result.swept_yaw_rad;
    for (std::size_t s = 1; s <= steps; ++s) {
      const double t = static_cast<double>(s) / static_cast<double>(steps);
      const Pose p = (s == steps)
                         ? Pose{b.x_m, b.y_m, wrap_yaw(b.yaw_rad)}
                         : Pose{a.x_m + t * dx, a.y_m + t * dy, wrap_yaw(a.yaw_rad + t * dyaw)};
      result.swept_distance_m = base_dist + t * ds;
      result.swept_yaw_rad = base_yaw + t * dyaw;
      if (!eval_single_pose_into(map, vehicle, p, config, result, scratch)) {
        ok = false;
        break;
      }
    }
    if (!ok) break;
  }

  compact_cells(result.affected_cells);
  return result;
}

SweepResult check_trajectory(const Scene& scene, const Vehicle& vehicle,
                             const std::vector<Pose>& samples,
                             const FootprintConfig& config) {
  return check_trajectory(SceneMap(scene), vehicle, samples, config);
}

}  // namespace nav_goal
