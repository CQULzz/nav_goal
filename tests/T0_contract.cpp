#include "nav_goal/model.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#define CHECK(expr) do { if (!(expr)) { std::cerr << #expr << " failed\n"; return 1; } } while (false)

int main() {
  using namespace nav_goal;
  const Cell cell;
  CHECK(cell.visit == Visit::Unknown && !cell.hard_obstacle);
  CHECK(!Vehicle{}.supports_pivot);
  for (std::size_t k = 0; k < kHeadings; ++k) {
    const double yaw = k * kPi / 4;
    CHECK(cell.precision[k] == 0);
    const double midpoint = yaw + kPi / 8;
    CHECK(heading_bin(midpoint) == (k + 1) % 8);
    CHECK(heading_bin(midpoint - 2 * kPi) == (k + 1) % 8);
    CHECK(heading_bin(midpoint - 1e-8) == k);
    CHECK(heading_bin(midpoint + 1e-8) == (k + 1) % 8);
    CHECK(heading_bin(yaw - 4 * kPi) == k);
    CHECK(heading_bin(motion_yaw(yaw, Action::Forward)) == k);
    CHECK(heading_bin(motion_yaw(yaw, Action::Reverse)) == (k + 4) % 8);
  }
  CHECK(heading_bin(kPi / 8) == 1);
  CHECK(heading_bin(-kPi / 8) == 0);
  CHECK(std::abs(wrap_yaw(-kPi / 2) - 1.5 * kPi) < 1e-12);
  try { motion_yaw(0, Action::Pivot); return 1; } catch (const std::invalid_argument&) {}
  try { heading_bin(std::numeric_limits<double>::quiet_NaN()); return 1; }
  catch (const std::invalid_argument&) {}
  std::cout << "8 heading bins, reverse, pivot, unknown and invalid inputs passed\n";
}
