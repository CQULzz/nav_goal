#pragma once

#include "nav_goal/repair.hpp"

#include <array>
#include <functional>
#include <optional>

namespace nav_goal {

// One mission, 0.2 m grid. Only observations can introduce candidate sites.
// Supply all cells observed since the previous update. Visit-only changes
// do not change T3 sweeps or T4 rotations and require no notification.
class ObservedLattice {
 public:
  ObservedLattice(CellIndex origin, Vehicle car, MotionConfig cfg = {});
  using SiteFilter = std::function<bool(CellIndex, const TerrainQuery&)>;
  RepairView update(const MapSnapshot& map, const std::vector<CellIndex>& observed,
                    const SiteFilter& keep = {});
  RepairStats rechecks() const { return stats_; }  // Last update, including first checks.

 private:
  struct Road {
    std::optional<MotionResult> motion;
    std::uint64_t version{};
  };
  struct Site {
    CellIndex cell;
    bool enabled{};
    std::optional<LocalRotations> turns;
    std::uint64_t version{};
    std::array<HubId, kHeadings> hub{};  // By feasible heading in the current view.
    std::array<Road, 8> roads{};         // Four displacement directions × two gears.
  };

  void refresh(const MapSnapshot& map, const std::vector<CellIndex>& observed);

  CellIndex origin_;
  Vehicle car_;
  MotionConfig cfg_;
  std::optional<MapSnapshot> previous_;
  std::map<CellIndex, std::size_t> ids_;
  std::vector<Site> sites_;
  DependencyIndex index_;
  RepairStats stats_;
};

}  // namespace nav_goal
