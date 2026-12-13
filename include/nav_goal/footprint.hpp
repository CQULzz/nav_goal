#pragma once

#include "nav_goal/model.hpp"
#include "nav_goal/scenes.hpp"

#include <cstddef>
#include <vector>

namespace nav_goal {

struct CellIndex {
  int i{};
  int j{};

  bool operator==(const CellIndex& other) const { return i == other.i && j == other.j; }
  bool operator!=(const CellIndex& other) const { return !(*this == other); }
  bool operator<(const CellIndex& other) const {
    return i < other.i || (i == other.i && j < other.j);
  }
};

// Read-only grid view shared by static synthetic scenes and future chunked maps.
class TerrainMap {
 public:
  virtual ~TerrainMap() = default;
  virtual double resolution_m() const = 0;
  virtual double origin_x_m() const { return 0.0; }
  virtual double origin_y_m() const { return 0.0; }
  // Positive integer when resolution_m() == 1.0 / cells_per_meter() for exact grid lines.
  virtual int cells_per_meter() const { return 0; }
  virtual TerrainQuery at(int i, int j) const = 0;
};

class SceneMap final : public TerrainMap {
 public:
  explicit SceneMap(const Scene& scene) : scene_(scene) {}

  double resolution_m() const override { return Scene::kResolutionM; }
  int cells_per_meter() const override { return Scene::kCellsPerMeter; }
  TerrainQuery at(int i, int j) const override { return scene_.at(i, j); }

 private:
  const Scene& scene_;
};

enum class SweepFailure {
  None,
  InvalidInput,
  SampleLimitExceeded,
  HardObstacle,
  OutOfBounds,
  UnknownTerrain,
  TraversabilityTooLow,
  PivotUnsupported,
  PivotDisallowedByTerrain,
  PivotScoreTooLow,
};

enum class RotationDirection {
  Shortest,
  CounterClockwise,
  Clockwise,
};

// Sampling upper bounds and conservative footprint inflation.
// Discrete pose checking with margin_m >= 0.5 * max_corner_step_m conservatively covers
// linear (x, y, yaw) interpolation against cell obstacles, but does not claim continuous
// completeness for arbitrary curved segments or zero-margin configurations.
struct FootprintConfig {
  double margin_m{0.02};
  double max_translation_step_m{0.04};
  double max_rotation_step_rad{0.03};
  double max_corner_step_m{0.04};
  std::size_t max_samples{65536};

  double pass_threshold{0.35};
  double pivot_threshold{0.65};
  double min_precision{0.0};
  double risk_kappa{0.0};
  // T18 local planner only. Query the nearest of 16 headings, linearly
  // interpolating adjacent risk scores for odd bins of the eight-channel map.
  bool interpolate_half_bins{false};
};

struct SweepResult {
  Verdict verdict{Verdict::Feasible};
  SweepFailure failure{SweepFailure::None};
  bool has_failure_pose{false};
  Pose first_failure_pose{};
  bool has_failure_cell{false};
  CellIndex first_failure_cell{};
  std::size_t samples_checked{0};
  // Sorted, deduplicated cells touched by the inflated footprint up to completion or failure.
  std::vector<CellIndex> affected_cells{};
  double swept_distance_m{0.0};
  double swept_yaw_rad{0.0};

  bool ok() const { return verdict == Verdict::Feasible; }
};

const char* verdict_name(Verdict verdict);
const char* sweep_failure_name(SweepFailure failure);

// Signed shortest angular displacement from from_rad to to_rad in (-kPi, kPi].
// Exact +/-pi ties resolve to +kPi (counterclockwise). Rejects non-finite inputs.
double shortest_yaw_delta(double from_rad, double to_rad);

// Sorted, deduplicated grid cells overlapped by the vehicle rectangle (inflated by margin_m).
// Rejects non-finite or invalid geometry/resolution with std::invalid_argument.
std::vector<CellIndex> footprint_cells(const TerrainMap& map, const Vehicle& vehicle,
                                       const Pose& pose, double margin_m = 0.0);
std::vector<CellIndex> footprint_cells(const Scene& scene, const Vehicle& vehicle,
                                       const Pose& pose, double margin_m = 0.0);

// Independent single-pose check: inflated collision envelope + center-cell heading score.
SweepResult check_pose(const TerrainMap& map, const Vehicle& vehicle, const Pose& pose,
                       const FootprintConfig& config = {});
SweepResult check_pose(const Scene& scene, const Vehicle& vehicle, const Pose& pose,
                       const FootprintConfig& config = {});

// Pure linear translation at fixed yaw, subdividing intermediate poses within step bounds.
SweepResult check_translation(const TerrainMap& map, const Vehicle& vehicle,
                              double start_x_m, double start_y_m, double end_x_m,
                              double end_y_m, double yaw_rad,
                              const FootprintConfig& config = {});
SweepResult check_translation(const Scene& scene, const Vehicle& vehicle,
                              double start_x_m, double start_y_m, double end_x_m,
                              double end_y_m, double yaw_rad,
                              const FootprintConfig& config = {});

// In-place rotation by an explicit signed angle delta_yaw_rad at (x_m, y_m).
SweepResult check_pivot_delta(const TerrainMap& map, const Vehicle& vehicle,
                              double x_m, double y_m, double start_yaw_rad,
                              double delta_yaw_rad, const FootprintConfig& config = {});
SweepResult check_pivot_delta(const Scene& scene, const Vehicle& vehicle,
                              double x_m, double y_m, double start_yaw_rad,
                              double delta_yaw_rad, const FootprintConfig& config = {});

// In-place rotation from start_yaw_rad to end_yaw_rad along the specified arc direction.
SweepResult check_pivot(const TerrainMap& map, const Vehicle& vehicle,
                        double x_m, double y_m, double start_yaw_rad, double end_yaw_rad,
                        RotationDirection direction = RotationDirection::Shortest,
                        const FootprintConfig& config = {});
SweepResult check_pivot(const Scene& scene, const Vehicle& vehicle,
                        double x_m, double y_m, double start_yaw_rad, double end_yaw_rad,
                        RotationDirection direction = RotationDirection::Shortest,
                        const FootprintConfig& config = {});

// Adjacent 8-heading in-place rotation (|from_bin - to_bin| == 1 mod 8, +/-45 deg short arc).
SweepResult check_adjacent_rotation(const TerrainMap& map, const Vehicle& vehicle,
                                    double x_m, double y_m, std::size_t from_bin,
                                    std::size_t to_bin, const FootprintConfig& config = {});
SweepResult check_adjacent_rotation(const Scene& scene, const Vehicle& vehicle,
                                    double x_m, double y_m, std::size_t from_bin,
                                    std::size_t to_bin, const FootprintConfig& config = {});

// Trajectory sweep across sampled poses. Subdivides each consecutive segment linearly in
// position and along the shortest yaw arc. Zero-translation rotation segments apply pivot gating.
SweepResult check_trajectory(const TerrainMap& map, const Vehicle& vehicle,
                             const std::vector<Pose>& samples,
                             const FootprintConfig& config = {});
SweepResult check_trajectory(const Scene& scene, const Vehicle& vehicle,
                             const std::vector<Pose>& samples,
                             const FootprintConfig& config = {});

}  // namespace nav_goal
