#pragma once

#include "nav_goal/frontier.hpp"
#include "nav_goal/local.hpp"

#include <map>
#include <string>

namespace nav_goal {

struct NavigationConfig {
  FrontierConfig frontier{};
  LocalLimits local{};
  double improvement{.1};  // Switch only for strictly greater relative savings.
  double position_m{.05}, yaw_rad{.02};
  std::size_t failure_limit{2}, cooldown{3};  // Per cell, counted in decisions.
};

enum class NavigationStatus { Move, Reached, Stop };
struct Decision {
  NavigationStatus status{NavigationStatus::Stop};
  std::string reason;
  MotionResult local;  // Exactly one checked action on Move. Empty otherwise.
  std::optional<Pose> frontier, turnaround;
  bool risky{};
  double cost{};  // Full remaining real prefix, including this step.
  std::uint64_t version{};
};

bool should_switch(double old_cost, double new_cost, double improvement = .1);

// One navigator per mission. No actuator access or implicit motion. A step
// is consumed only when the next actual pose and gear match its endpoint.
class Navigator {
 public:
  Navigator(Vehicle car, Pose goal, NavigationConfig config = {});
  Decision update(const MapSnapshot& map, const RepairView& view, Pose actual, Gear gear);
  // Explicit recovery request. Replan to a reachable turnaround and turn
  // through 180 degrees there before resuming the original mission.
  void request_turnaround();
  // Caller observed a failed exploration attempt (e.g. stalled motion).
  void report_failure(CellIndex frontier);

 private:
  struct Path {
    Pose start{}, end{};
    Gear gear{};
    std::vector<MotionPrimitive> commands;
    std::optional<Pose> frontier, turnaround;
    std::optional<CellIndex> exploration;
    bool risky{};
  };
  struct Failure {
    std::size_t count{}, until{};
  };

  Vehicle car_;
  Pose goal_;
  NavigationConfig cfg_;
  std::size_t clock_{};
  bool recovering_{};
  std::map<CellIndex, Failure> failures_;
  std::optional<Path> path_;
  LocalStep issued_;
};

}  // namespace nav_goal
