#pragma once

#include "nav_goal/lattice.hpp"
#include "nav_goal/navigator.hpp"

namespace nav_goal {

enum class Baseline { Dense, Mean2D, Max2D, XYTheta };

// Fixed mission endpoints do not compete with the interior site filter.
ObservedLattice::SiteFilter site_filter(Baseline method, CellIndex start, CellIndex goal);
NavigationConfig baseline_config(Baseline method, std::size_t expansions);

}  // namespace nav_goal
