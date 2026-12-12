#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace nav_goal {

constexpr std::size_t kHeadings = 8;
constexpr double kPi = 3.14159265358979323846;

struct Pose {
  double x_m{}, y_m{}, yaw_rad{};
};

enum class Action { Forward, Reverse, Pivot };
enum class Visit { Unknown, Scanned, Visited };
enum class Verdict { Feasible, Blocked, Unknown, Timeout, Invalid };

// A zero precision value means no evidence for this heading, even if score == 0.
struct Cell {
  std::array<double, kHeadings> score{};
  std::array<double, kHeadings> precision{};
  bool hard_obstacle{false};
  Visit visit{Visit::Unknown};
};

struct Vehicle {
  double length_m{2.0};
  double width_m{1.2};
  double min_turn_radius_m{2.5};
  bool supports_pivot{false};  // Also needs a terrain and footprint check.
};

// East is 0. Positive rotation goes counterclockwise. Reject non-finite inputs.
double wrap_yaw(double radians);
std::size_t heading_bin(double radians);  // nearest bin, ties toward increasing yaw
double motion_yaw(double body_yaw, Action action);  // undefined for a pivot

}  // namespace nav_goal
