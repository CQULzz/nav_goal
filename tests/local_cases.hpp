#pragma once

#include "nav_goal/local.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace local_cases {

inline void exercise() {
  using namespace nav_goal;
  const auto check = [](bool passed, const char* message) {
    if (!passed) throw std::runtime_error(message);
  };
  const auto near = [](double a, double b) { return std::abs(a - b) < 1e-9; };
  const auto rejected = [&](const LocalStep& s, Verdict verdict) {
    check(s.motion.verdict == verdict && s.motion.segments.empty() && s.remaining.empty() &&
          s.motion.gear_out == s.motion.gear_in && s.motion.cost.total() == 0,
          "rejected local step returned commands or charges");
  };
  const Scene grass(SceneId::A);
  const SceneMap map(grass);
  const Vehicle car{2, 1.2, 2.5, true};
  const Pose origin{15.1, 15.1, 0};
  const MotionPrimitive forward{Action::Forward, .5, 0}, reverse{Action::Reverse, 1, 0};
  const std::vector<MotionPrimitive> path{forward, forward, reverse, {Action::Pivot, 0, -kPi/2}, forward};
  Pose p = origin;
  Gear gear = Gear::None;
  auto rest = path;
  // Even with travel budget left, never merge adjacent primitives or cross
  // a gear change. A clockwise pivot requires two separate local steps.
  const auto step = [&](Action expected, Gear out, std::size_t left, std::size_t shifts) {
    auto s = local_step(map, car, p, gear, rest);
    const auto& m = s.motion;
    check(m.ok() && m.segments.size() == 1 && m.segments[0].primitive.action == expected &&
          m.gear_in == gear && m.gear_out == out && m.cost.switches == shifts &&
          s.remaining.size() == left && !m.affected_cells.empty(), "wrong action boundary");
    p = m.end;
    gear = m.gear_out;
    rest = s.remaining;
  };
  step(Action::Forward, Gear::Forward, 4, 0);
  check(near(p.x_m, 15.6), "merged consecutive straight commands");
  step(Action::Forward, Gear::Forward, 3, 0);
  step(Action::Reverse, Gear::Reverse, 2, 1);
  check(near(p.x_m, origin.x_m) && near(p.yaw_rad, 0), "reverse changed body yaw");
  step(Action::Pivot, Gear::Reverse, 2, 0);
  check(near(p.yaw_rad, 7*kPi/4) && near(rest[0].delta_yaw_rad, -kPi/4), "wrong signed pivot");
  step(Action::Pivot, Gear::Reverse, 1, 0);
  step(Action::Forward, Gear::Forward, 0, 1);
  check(near(p.x_m, 15.1) && near(p.y_m, 14.6), "wrong local endpoint");

  // Exercise both independent caps on a minimum-radius reverse arc.
  const MotionPrimitive arc{Action::Reverse, 2.5*kPi/2, -kPi/2};
  const auto whole = evaluate_motion(map, car, origin, {arc}, Gear::Forward);
  const auto a = local_step(map, car, origin, Gear::Forward, {arc, forward}, {1.25, .8});
  check(whole.ok() && a.motion.ok() && a.remaining.size() == 2 && a.motion.cost.switches == 1 &&
        near(a.motion.segments.at(0).primitive.length_m, 1.25) &&
        near(a.motion.segments.at(0).primitive.delta_yaw_rad, -.5), "arc length cap");
  const auto b = local_step(map, car, a.motion.end, a.motion.gear_out, a.remaining, {2, .25});
  check(b.motion.ok() && b.remaining.size() == 2 && b.motion.cost.switches == 0 &&
        near(b.motion.segments.at(0).primitive.length_m, .625) &&
        near(b.motion.segments.at(0).primitive.delta_yaw_rad, -.25), "arc yaw cap");
  const auto c = local_step(map, car, b.motion.end, b.motion.gear_out, b.remaining, {5, 2});
  check(c.motion.ok() && c.remaining.size() == 1 && c.remaining[0].action == Action::Forward &&
        near(c.motion.end.x_m, whole.end.x_m) && near(c.motion.end.y_m, whole.end.y_m) &&
        near(c.motion.end.yaw_rad, whole.end.yaw_rad) &&
        near(a.motion.cost.total() + b.motion.cost.total() + c.motion.cost.total(), whole.cost.total()),
        "split arc did not recover the full motion");

  rejected(local_step(map, car, origin, gear, {}), Verdict::Invalid);
  rejected(local_step(map, car, origin, gear, path, {0, 1}), Verdict::Invalid);
  rejected(local_step(map, car, origin, gear, path, {1, -1}), Verdict::Invalid);
  rejected(local_step(map, car, origin, gear, path,
                      {1, std::numeric_limits<double>::infinity()}), Verdict::Invalid);
  rejected(local_step(map, car, origin, gear, {{Action::Forward, 2, 1}}), Verdict::Blocked);
  const Scene valley(SceneId::C);
  const SceneMap narrow(valley);
  const auto back = local_step(narrow, car, {14.9, 18.1, kPi/2}, Gear::Forward,
                               {reverse, {Action::Pivot, 0, kPi}, forward});
  check(back.motion.ok() && near(back.motion.end.y_m, 17.1) && back.remaining.size() == 2,
        "must stop after the checked reverse");
  rejected(local_step(narrow, car, back.motion.end, back.motion.gear_out, back.remaining),
           Verdict::Blocked);
}

}  // namespace local_cases
