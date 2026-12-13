// Persistent nav_goal client. stdin carries only the mission and measurements.
// No simulator map, scene name, obstacle geometry, or scripted waypoints.
#include "nav_goal/baselines.hpp"
#include "nav_goal/fusion.hpp"
#include "nav_goal/lattice.hpp"
#include "nav_goal/navigator.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace nav_goal;

int main() {
  const Vehicle car{2, 1.2, 2.5, true};
  Pose initial, goal;
  if (!(std::cin >> initial.x_m >> initial.y_m >> initial.yaw_rad
                 >> goal.x_m >> goal.y_m >> goal.yaw_rad)) return 1;
  FusionMap fusion({1,0,1,1});
  ObservedLattice lattice(fusion.snapshot().index(initial.x_m, initial.y_m), car);
  // Both builds use the same full-circle scanner and the XYTheta baseline.
  auto cfg=baseline_config(Baseline::XYTheta,5000);
  Navigator navigator(car, goal, cfg);
  std::cout << std::setprecision(14);
  std::uint64_t step=0;
  Gear gear = Gear::None;
  double t;
  Pose measured;
  int count;
  while (std::cin >> t >> measured.x_m >> measured.y_m >> measured.yaw_rad >> count) {
    // Measurements must actually reach a lattice site, including body heading.
    const auto coord = [](double x) { return .1 + std::round((x-.1)/.2)*.2; };
    Pose site{coord(measured.x_m), coord(measured.y_m), heading_bin(measured.yaw_rad)*kPi/4};
    if (std::hypot(site.x_m-measured.x_m,site.y_m-measured.y_m) > .025 ||
        std::abs(shortest_yaw_delta(measured.yaw_rad,site.yaw_rad)) > .004)
      throw std::runtime_error("tracking tolerance exceeded");
    ObservationFrame f{++step,t,measured,FrameAxes::World,FrameAxes::World,{}};
    std::vector<CellIndex> observed;
    for (int n=0; n<count; ++n) {
      int i,j,wall;
      if (!(std::cin >> i >> j >> wall)) return 2;
      TerrainQuery q;
      q.cell.hard_obstacle=wall;
      q.cell.visit=Visit::Scanned;
      q.status=wall?TerrainStatus::HardObstacle:TerrainStatus::Known;
      q.source=TerrainSource::Synthetic;
      q.pivot_allowed=!wall;
      q.cell.score.fill(wall ? 0 : .9);
      q.cell.precision.fill(1);
      observed.push_back({i,j});
      f.samples.push_back({(i+.5)/5.,(j+.5)/5.,q});
    }
    if (!fusion.integrate(f).accepted) throw std::runtime_error("bad observation");
    const auto map=fusion.consume().snapshot;
    auto view=lattice.update(map,observed);
    auto d=navigator.update(map,view,site,gear);
    Pose target=site;
    std::string action="stop";
    if (d.status==NavigationStatus::Move) {
      const auto cmd=d.local.segments.at(0).primitive;
      auto m=evaluate_motion(map,car,measured,{cmd},gear);
      if (!m.ok()) throw std::runtime_error("measured pose sweep failed");
      gear=d.local.gear_out;
      action=cmd.action==Action::Pivot?"pivot":cmd.action==Action::Reverse?"reverse":"forward";
      target=d.local.end;
    }
    std::cout << action << ' ' << d.reason << ' ';
    if (d.frontier) std::cout << d.frontier->x_m << ' ' << d.frontier->y_m;
    else std::cout << "na na";
    std::cout << ' ' << target.x_m << ' ' << target.y_m << ' ' << target.yaw_rad
              << ' ' << map.version() << ' ' << view.graph.hubs().size()
              << ' ' << view.graph.edges().size() << std::endl;
  }
}
