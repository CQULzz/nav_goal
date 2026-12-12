#include "nav_goal/scenes.hpp"

#include <cmath>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;
using Scores = std::array<double, kHeadings>;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

constexpr Scores grass{.9, .9, .9, .9, .9, .9, .9, .9};
constexpr Scores slope{.75, .10, .05, .10, .10, .10, .05, .10};
constexpr Scores valley{0, 0, .8, 0, 0, 0, .8, 0};

bool same(const TerrainQuery& a, const TerrainQuery& b) {
  return a.status == b.status && a.source == b.source &&
         a.cell.score == b.cell.score && a.cell.precision == b.cell.precision &&
         a.cell.visit == b.cell.visit && a.cell.hard_obstacle == b.cell.hard_obstacle &&
         a.pivot_allowed == b.pivot_allowed && a.forbid_westward == b.forbid_westward;
}

unsigned pass_mask(const TerrainQuery& q) {
  unsigned mask = 0;
  if (q.status == TerrainStatus::Known && !q.cell.hard_obstacle) {
    for (std::size_t k = 0; k < kHeadings; ++k)
      if (q.cell.precision[k] > 0 && q.cell.score[k] >= .35) mask |= 1u << k;
  }
  return mask;
}

struct Counts {
  int walls{}, unknown{}, pivot{}, west_ban{};
};

Counts scan(const Scene& map, const Scene& repeat) {
  CHECK(map.width() == repeat.width() && map.height() == repeat.height());
  CHECK(map.seed() == 42 && repeat.seed() == 42);
  Counts n;
  for (int j = 0; j < map.height(); ++j) {
    for (int i = 0; i < map.width(); ++i) {
      const auto q = map.at(i, j);
      CHECK(same(q, repeat.at(i, j)));
      CHECK(same(q, map.query((i + .5) * .2, (j + .5) * .2)));
      // Exact southwest corner and the last representable point inside the northeast corner.
      CHECK(same(q, map.query(i / 5., j / 5.)));
      CHECK(same(q, map.query(std::nextafter((i + 1) / 5., 0.),
                              std::nextafter((j + 1) / 5., 0.))));
      const bool unknown = q.status == TerrainStatus::Unknown;
      CHECK(unknown || q.status == TerrainStatus::Known || q.status == TerrainStatus::HardObstacle);
      CHECK(q.cell.hard_obstacle == (q.status == TerrainStatus::HardObstacle));
      CHECK(q.source == (unknown ? TerrainSource::None : TerrainSource::Synthetic));
      CHECK(q.cell.visit == (unknown ? Visit::Unknown : Visit::Scanned));
      for (std::size_t k = 0; k < kHeadings; ++k) {
        CHECK(q.cell.precision[k] == (unknown ? 0 : 100));
        CHECK(q.cell.score[k] >= 0 && q.cell.score[k] <= 1);
      }
      if (unknown || q.cell.hard_obstacle) {
        CHECK(q.cell.score == Scores{} && !q.pivot_allowed && !q.forbid_westward);
      }
      n.walls += q.cell.hard_obstacle;
      n.unknown += unknown;
      n.pivot += q.pivot_allowed;
      n.west_ban += q.forbid_westward;
    }
  }
  return n;
}

const char* status_name(TerrainStatus status) {
  switch (status) {
    case TerrainStatus::Known: return "known";
    case TerrainStatus::HardObstacle: return "wall";
    case TerrainStatus::Unknown: return "unknown";
    case TerrainStatus::OutOfBounds: return "out_of_bounds";
    case TerrainStatus::Invalid: return "invalid";
  }
  throw std::runtime_error("unrecognized terrain status");
}

struct Probe {
  const char* label;
  double x, y;
  TerrainStatus status;
  unsigned mask;
};

void report(const char* name, SceneId id, const Scene& map, int size, Counts expected,
            std::initializer_list<Probe> probes) {
  CHECK(map.width() == size && map.height() == size && map.kResolutionM == .2);
  const auto counts = scan(map, Scene(id, 42));
  CHECK(counts.walls == expected.walls && counts.unknown == expected.unknown);
  CHECK(counts.pivot == expected.pivot && counts.west_ban == expected.west_ban);
  for (const auto& p : probes) {
    const auto q = map.query(p.x, p.y);
    CHECK(q.status == p.status && pass_mask(q) == p.mask);
    std::cout << name << ',' << map.seed() << ',' << map.width() << ',' << map.height()
              << ',' << map.kResolutionM << ',' << p.label << ',' << p.x << ',' << p.y
              << ',' << status_name(q.status) << ','
              << (q.source == TerrainSource::Synthetic ? "synthetic" : "none");
    for (double s : q.cell.score) std::cout << ',' << s;
    std::cout << ',' << q.cell.precision[0] << ',' << q.cell.hard_obstacle << ','
              << q.pivot_allowed << ',' << q.forbid_westward << ',' << pass_mask(q) << ','
              << counts.walls << ',' << counts.unknown << ',' << counts.pivot << ','
              << counts.west_ban << '\n';
  }
}

// Check whole rectangles by index, independently of metric lookup.
void check_rect(const Scene& map, int left, int bottom, int right, int top,
                const Scores& scores, bool pivot, bool ban = false) {
  for (int j = bottom; j < top; ++j) {
    for (int i = left; i < right; ++i) {
      const auto q = map.at(i, j);
      CHECK(q.status == TerrainStatus::Known && q.cell.score == scores);
      CHECK(q.pivot_allowed == pivot && q.forbid_westward == ban);
    }
  }
}

void check_grass_and_slope() {
  using S = TerrainStatus;
  const Scene a(SceneId::A);
  check_rect(a, 0, 0, 150, 150, grass, true);
  report("A", SceneId::A, a, 150, {0, 0, 22500, 0}, {
      {"center", 15.1, 15.1, S::Known, 0xff}, {"origin", 0, 0, S::Known, 0xff},
      {"east_edge", 30, 0, S::OutOfBounds, 0}});

  const Scene noisy(SceneId::ANoisy), other(SceneId::ANoisy, 43);
  bool changed = false;
  for (int j = 0; j < 150; ++j) {
    for (int i = 0; i < 150; ++i) {
      const auto q = noisy.at(i, j);
      for (double s : q.cell.score) CHECK(s == q.cell.score[0] && s >= .85 && s <= .95);
      changed |= q.cell.score != other.at(i, j).cell.score;
    }
  }
  CHECK(changed && other.seed() == 43);
  report("A_noisy", SceneId::ANoisy, noisy, 150, {0, 0, 22500, 0},
         {{"center", 15.1, 15.1, S::Known, 0xff}});

  for (bool ban : {true, false}) {
    const auto id = ban ? SceneId::B : SceneId::BNoWestLimit;
    const Scene b(id);
    check_rect(b, 0, 0, 50, 150, grass, true);
    check_rect(b, 50, 0, 100, 150, slope, false, ban);
    check_rect(b, 100, 0, 150, 150, grass, true);
    report(ban ? "B" : "B_no_west_limit", id, b, 150, {0, 0, 15000, ban ? 7500 : 0}, {
        {"center", 15.1, 15.1, S::Known, 0x01}, {"lower", 10, 0, S::Known, 0x01},
        {"upper", 20, 29.9, S::Known, 0xff}});
  }
}

void check_valley() {
  using S = TerrainStatus;
  const Scene c(SceneId::C);
  check_rect(c, 50, 10, 100, 50, grass, true);
  check_rect(c, 71, 50, 79, 130, valley, false);
  CHECK(c.query(std::nextafter(14.2, 0.), 10).status == S::HardObstacle);
  CHECK(c.query(std::nextafter(15.8, 0.), 10).cell.score == valley);
  report("C", SceneId::C, c, 150, {19860, 0, 2000, 0}, {
      {"center", 14.9, 18.1, S::Known, 0x44}, {"bay", 14.9, 4.1, S::Known, 0xff},
      {"lower", 14.2, 10, S::Known, 0x44}, {"wall", 15.8, 10, S::HardObstacle, 0},
      {"end", 14.9, 26, S::HardObstacle, 0}});
}

void check_fork() {
  using S = TerrainStatus;
  for (bool sealed : {false, true}) {
    const auto id = sealed ? SceneId::DSealed : SceneId::D;
    const Scene d(id);
    check_rect(d, 50, 10, 100, 50, grass, true);
    check_rect(d, 71, 50, 79, 170, valley, false);
    // Entire 4 m bands overlap in the widened corner. No path search.
    check_rect(d, 75, 20, 170, 40, grass, true);
    check_rect(d, 140, 10, 180, 50, grass, true);
    check_rect(d, 150, 20, 170, sealed ? 150 : 180, grass, true);
    check_rect(d, 140, 160, 180, 190, grass, true);
    for (int j = 50; j < 200; ++j) CHECK(d.at(100, j).cell.hard_obstacle);
    if (sealed) {
      // All four sides of the still-valid goal room must be enclosed.
      for (int i = 139; i <= 180; ++i)
        CHECK(d.at(i, 159).cell.hard_obstacle && d.at(i, 190).cell.hard_obstacle);
      for (int j = 160; j < 190; ++j)
        CHECK(d.at(139, j).cell.hard_obstacle && d.at(180, j).cell.hard_obstacle);
    }
    report(sealed ? "D_sealed" : "D", id, d, 200,
           {sealed ? 31440 : 31240, 0, sealed ? 7600 : 7800, 0}, {
        {"start", 14.9, 6.1, S::Known, 0xff}, {"branch", 20.1, 6.1, S::Known, 0xff},
        {"blind", 14.9, 33.9, S::Known, 0x44}, {"end", 14.9, 34, S::HardObstacle, 0},
        {"divider", 20.1, 18.1, S::HardObstacle, 0}, {"bend", 32.1, 6.1, S::Known, 0xff},
        {"gate", 32.1, 31.1, sealed ? S::HardObstacle : S::Known, sealed ? 0u : 0xffu},
        {"goal", 32.1, 35.1, S::Known, 0xff}});
  }
}

void check_queries() {
  using S = TerrainStatus;
  const Scene p(SceneId::Probes);
  CHECK(p.at(0, 0).cell.score == Scores{} && p.at(1, 0).cell.score == Scores{});
  CHECK(p.at(0, 1).cell.score[0] == .35);
  CHECK(p.at(-1, 1).status == S::OutOfBounds && p.at(2, 0).status == S::OutOfBounds);
  CHECK(p.at(0, -1).status == S::OutOfBounds && p.at(0, 2).status == S::OutOfBounds);
  CHECK(p.query(.1, -.01).status == S::OutOfBounds);
  CHECK(p.query(std::numeric_limits<double>::max(), .1).status == S::OutOfBounds);
  CHECK(p.query(.1, std::numeric_limits<double>::infinity()).status == S::Invalid);
  CHECK(p.query(std::numeric_limits<double>::quiet_NaN(), .1).status == S::Invalid);
  report("probes", SceneId::Probes, p, 2, {1, 1, 0, 0}, {
      {"zero", .1, .1, S::Known, 0}, {"unseen", .3, .1, S::Unknown, 0},
      {"threshold", .1, .3, S::Known, 0xff}, {"wall", .3, .3, S::HardObstacle, 0},
      {"negative", -.01, .1, S::OutOfBounds, 0}, {"north_edge", .1, .4, S::OutOfBounds, 0}});
}
}  // namespace

int main() {
  try {
    std::cout << "scene,seed,width_cells,height_cells,resolution_m,probe,x_m,y_m,status,source,"
                 "E,NE,N,NW,W,SW,S,SE,precision_all,hard,pivot_allowed,forbid_westward,"
                 "pass_mask,wall_cells,unknown_cells,pivot_cells,west_ban_cells\n";
    check_grass_and_slope();
    check_valley();
    check_fork();
    check_queries();
    return std::cout ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
