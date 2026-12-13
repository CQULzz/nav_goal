#pragma once

#include "nav_goal/fusion.hpp"
#include "nav_goal/observation.hpp"

#include <cmath>
#include <iostream>
#include <set>
#include <stdexcept>

namespace occlusion_cases {
using namespace nav_goal;

inline void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

inline bool behind(int i, int j) {
  return (i == 34 || i == 35) && (j == 16 || j == 17);
}

enum class Layout { Wall, Corner, Open };

class Truth final : public TerrainMap {
 public:
  explicit Truth(Layout layout, double hidden = .8) : layout_(layout), hidden_(hidden) {}
  double resolution_m() const override { return .2; }
  int cells_per_meter() const override { return 5; }
  TerrainQuery at(int i, int j) const override {
    TerrainQuery q;
    if (i < 0 || i >= 64 || j < 0 || j >= 32) {
      q.status = TerrainStatus::OutOfBounds;
      return q;
    }
    const bool wall = (layout_ == Layout::Wall && i == 30) ||
                      (layout_ == Layout::Corner && ((i == 24 && j == 16) || (i == 23 && j == 17)));
    q.status = wall ? TerrainStatus::HardObstacle : TerrainStatus::Known;
    q.source = TerrainSource::Synthetic;
    q.cell.hard_obstacle = wall;
    q.cell.score.fill(behind(i, j) ? hidden_ : .9);
    q.cell.precision.fill(100);
    q.pivot_allowed = !wall;
    return q;
  }

 private:
  Layout layout_;
  double hidden_;
};

inline bool equal(const TerrainQuery& a, const TerrainQuery& b) {
  return a.status == b.status && a.source == b.source && a.pivot_allowed == b.pivot_allowed &&
         a.forbid_westward == b.forbid_westward && a.cell.hard_obstacle == b.cell.hard_obstacle &&
         a.cell.visit == b.cell.visit && a.cell.score == b.cell.score && a.cell.precision == b.cell.precision;
}

// Both possible tiles are covered by this comparison, including unobserved cells.
inline std::size_t compare(const MapSnapshot& a, const MapSnapshot& b, bool revealed) {
  const unsigned version = revealed ? 2 : 1;
  require(a.version() == version && b.version() == version &&
          a.tile_count() == version && b.tile_count() == version, "unexpected snapshot change");
  for (const auto* m : {&a, &b})
    require(m->tile_version({0, 0}) == 1 && m->tile_version({1, 0}) == (revealed ? 2u : 0u),
            "unexpected tile version");
  std::size_t differences = 0;
  for (int i = 0; i < 64; ++i) {
    for (int j = 0; j < 32; ++j) {
      const auto x = a.at(i, j), y = b.at(i, j);
      const bool different = !equal(x, y);
      require(different == (revealed && behind(i, j)), "difference outside the visible patch");
      differences += different;
      if (!behind(i, j)) continue;
      if (!revealed) {
        require(equal(x, TerrainQuery{}), "occluded cell received evidence");
      } else {
        require(x.status == TerrainStatus::Known && y.status == TerrainStatus::Known &&
                x.cell.precision == y.cell.precision, "unmatched reveal");
        for (std::size_t k = 0; k < kHeadings; ++k)
          require(x.cell.precision[k] > 0 && std::abs(x.cell.score[k] - .2) < 1e-12 &&
                  std::abs(y.cell.score[k] - .8) < 1e-12, "incorrect revealed channel");
      }
    }
  }
  return differences;
}

inline void corner() {
  // Two side cells touch at the exact crossing of the ray to (25,18).
  const auto observe_corner = [](Layout layout) {
    const auto frame = observe(Truth(layout), {4.7, 3.3, kPi / 4}, 1, 0, {1., 2 * kPi / 3});
    std::set<CellIndex> seen;
    for (const auto& s : register_frame(frame, MapSnapshot{})) seen.insert(s.cell);
    return seen;
  };
  const auto blocked = observe_corner(Layout::Corner);
  const auto open = observe_corner(Layout::Open);
  require(blocked.count({24, 16}) && blocked.count({23, 17}), "missing corner walls");
  require(!blocked.count({25, 18}) && open.count({25, 18}), "diagonal ray leaked through corner");
  std::cout << "corner,na,na,na,na,na,na,occluded," << blocked.size() << ",na\n";
  std::cout << "corner_open,na,na,na,na,na,na,visible," << open.size() << ",na\n";
}

inline void sequence() {
  const Truth low(Layout::Wall, .2), high(Layout::Wall, .8);
  const SensorConfig sensor{2.7, kPi / 2};
  FusionMap a, b;
  const auto pair = [&](Pose pose, std::uint64_t id) {
    const double time = id * .01;
    const auto x = observe(low, pose, id, time, sensor);
    const auto y = observe(high, pose, id, time, sensor);
    require(x.id == id && y.id == id && x.stamp_s == time && y.stamp_s == time &&
            x.samples.size() == y.samples.size(), "inconsistent observation pair");
    const auto u = a.integrate(x), v = b.integrate(y);
    require(u.accepted && v.accepted && u.changed && v.changed &&
            u.version == id && v.version == id, "unexpected fusion update");
    return x.samples.size();
  };

  const auto first = pair({4.7, 3.3, 0}, 1);
  const auto before_a = a.snapshot(), before_b = b.snapshot();
  const auto hidden = compare(before_a, before_b, false);
  require(before_a.at(30, 16).cell.hard_obstacle && before_a.at(29, 16).status == TerrainStatus::Known,
          "first wall and free approach should be visible");
  require(before_a.at(31, 16).status == TerrainStatus::Unknown, "ray continued past wall");
  require(before_a.at(24, 20).status == TerrainStatus::Unknown &&
          before_a.at(22, 16).status == TerrainStatus::Unknown, "sensor ignored field of view");
  // Every allocated tile is dirty on the first update of an empty map.
  std::cout << "before_reveal," << before_a.version() << ',' << before_a.tile_count()
            << ",na,na,na,na,occluded," << first << ',' << hidden << '\n';

  // Do not consume between frames. The second cone points west across the yaw seam.
  const auto second = pair({9.3, 3.3, kPi}, 2);
  const auto x = a.consume(), y = b.consume();
  const auto differences = compare(x.snapshot, y.snapshot, true);
  require(x.snapshot.at(33, 16).status == TerrainStatus::Known &&
          x.snapshot.at(32, 16).status == TerrainStatus::Unknown, "incorrect range cutoff");
  const std::set<TileKey> dirty{{0, 0}, {1, 0}}, hard{{0, 0}};
  require(x.dirty == dirty && y.dirty == dirty && x.hard_hits == hard && y.hard_hits == hard,
          "lost or spurious dirty tile");
  require(a.consume().dirty.empty() && b.consume().dirty.empty(), "dirty tiles not consumed");
  compare(before_a, before_b, false);
  std::cout << "after_reveal," << x.snapshot.version() << ',' << x.dirty.size()
            << ",na,na,na,na,visible," << second << ',' << differences << '\n';
}

}  // namespace occlusion_cases

inline void check_occlusion() {
  occlusion_cases::corner();
  occlusion_cases::sequence();
}
