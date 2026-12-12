#include "nav_goal/model.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace nav_goal {

double wrap_yaw(double radians) {
  if (!std::isfinite(radians)) throw std::invalid_argument("non-finite yaw");
  double r = std::fmod(radians, 2 * kPi);
  if (r < 0) r += 2 * kPi;
  return r >= 2 * kPi ? 0 : r;
}

std::size_t heading_bin(double radians) {
  // Wrapping a negative midpoint can round it just below the half-bin boundary.
  const double bin = wrap_yaw(radians) * 4 / kPi;
  constexpr double tie_slack = 16 * std::numeric_limits<double>::epsilon();
  return static_cast<std::size_t>(std::floor(bin + 0.5 + tie_slack)) % kHeadings;
}

double motion_yaw(double body_yaw, Action action) {
  switch (action) {
    case Action::Forward: return wrap_yaw(body_yaw);
    case Action::Reverse: return wrap_yaw(wrap_yaw(body_yaw) + kPi);
    case Action::Pivot: break;
  }
  throw std::invalid_argument("no displacement direction for this action");
}

}  // namespace nav_goal
