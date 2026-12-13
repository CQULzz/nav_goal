#pragma once

#include "nav_goal/fusion.hpp"
#include "nav_goal/lattice.hpp"
#include "nav_goal/navigator.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace nav_goal_ros {

// ROS-independent values for the v1 wire contract, shared by the node and CTest.
struct CellInput {
  double x_m{}, y_m{};
  std::array<double, nav_goal::kHeadings> scores{};
  std::uint8_t known_mask{};
  bool hard_obstacle{}, pivot_allowed{}, forbid_westward{};
};

struct Input {
  std::uint8_t schema_version{1};
  std::string frame_id;
  std::int32_t sec{};
  std::uint32_t nanosec{};
  std::uint64_t frame_seq{};
  nav_goal::Pose pose, goal;
  std::uint8_t gear{};
  bool body_coordinates{}, body_headings{};
  std::vector<CellInput> cells;
};

struct Config {
  std::int64_t max_age_ms{500};
  bool supports_pivot{}, rear_observation{};
};

struct Result {
  bool accepted{};
  nav_goal::Decision decision;
};

// Single-threaded. Start a new instance for a new goal or clock epoch.
class Adapter {
 public:
  explicit Adapter(Config config = {});
  Result step(const Input& input, std::int64_t now_ns);
  nav_goal::MapSnapshot snapshot() const { return fusion_.snapshot(); }

 private:
  Config config_;
  nav_goal::FusionMap fusion_{{1, 0, 1, 1}};
  std::optional<nav_goal::ObservedLattice> lattice_;
  std::optional<nav_goal::Navigator> navigator_;
  nav_goal::Pose goal_;
  std::int64_t stamp_ns_{};
  std::uint64_t seq_{};
  nav_goal::Gear pending_gear_{};
  std::vector<nav_goal::Pose> pending_;
};

}  // namespace nav_goal_ros
