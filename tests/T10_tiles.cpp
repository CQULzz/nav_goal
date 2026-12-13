#include "nav_goal/map.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

bool near(double a, double b) { return std::abs(a - b) < 1e-12; }

TerrainQuery sample() {
  TerrainQuery q;
  q.status = TerrainStatus::Known;
  q.source = TerrainSource::Synthetic;
  q.cell.visit = Visit::Scanned;
  q.pivot_allowed = true;
  for (std::size_t i = 0; i < kHeadings; ++i) {
    q.cell.score[i] = (i + 1) / 10.;
    q.cell.precision[i] = 10 * (i + 1);
  }
  return q;
}

void registration() {
  const MapSnapshot map;
  ObservationFrame f{1, 3.5, {1.1, -2.1, kPi/2}, FrameAxes::Body, FrameAxes::Body,
                     {{2, 1, sample()}}};
  const auto inspect = [&](const char* name, CellIndex cell, int k, double score, double precision) {
    const auto items = register_frame(f, map);
    CHECK(items.size() == 1 && items[0].cell == cell);
    const auto& item = items.front();
    const auto& q = item.terrain;
    CHECK(near(q.cell.score[k], score) && near(q.cell.precision[k], precision));
    CHECK(q.source == TerrainSource::Synthetic && q.cell.visit == Visit::Scanned && q.pivot_allowed);
    CHECK(near(item.range_m, std::sqrt(5.)));
    std::cout << name << ',' << cell.i << ',' << cell.j << ',' << k << ',' << q.cell.score[k]
              << ',' << q.cell.precision[k] << ',' << item.range_m << ",na,na,na,na,na,na,na\n";
  };
  inspect("quarter", {0, -1}, 2, .1, 10);
  f.headings = FrameAxes::World;
  inspect("headings_world", {0, -1}, 2, .3, 30);
  f.coordinates = FrameAxes::World;
  f.samples[0] = {3.1, -1.1, sample()};
  inspect("world", {15, -6}, 0, .1, 10);
  f.headings = FrameAxes::Body;
  f.pose.yaw_rad = kPi / 8;
  inspect("half", {15, -6}, 1, .15, 15);
  inspect("wrap", {15, -6}, 0, .45, 45);
  f.pose.yaw_rad = -kPi / 16;
  inspect("negative", {15, -6}, 7, .625, 62.5);
  f.samples[0].terrain.cell.precision[0] = 0;
  inspect("missing_right", {15, -6}, 7, 0, 0);
  inspect("missing_left", {15, -6}, 0, 0, 0);
  f.pose.yaw_rad = kPi / 2;
  inspect("zero_weight", {15, -6}, 1, .8, 80);
  f.pose = {0, 0, kPi/2};
  f.coordinates = FrameAxes::Body;
  f.samples[0] = {1, 2, sample()};
  inspect("rotated_grid_line", {-10, 5}, 2, .1, 10);
  // Grid-aligned yaw must not create a tiny weight on a missing neighbor.
  for (int step = -16; step <= 16; ++step) {
    f.pose.yaw_rad = step * kPi / 4;
    for (int channel = 0; channel < 8; ++channel) {
      auto& c = f.samples[0].terrain.cell;
      c.precision.fill(0);
      c.precision[channel] = 1;
      const auto got = register_frame(f, map).at(0).terrain.cell;
      for (int k = 0; k < 8; ++k) {
        const bool observed = (channel + step + 16) % 8 == k;
        CHECK(got.precision[k] == (observed ? 1 : 0));
        if (observed) CHECK(near(got.score[k], c.score[channel]));
      }
    }
  }
  CHECK(!map.version() && !map.tile_count());
  TileMap writer;
  f.pose = {-6.5, 6.3, kPi/6};
  f.samples = {{1.2, -.4, sample()}, {-1.2, .4, sample()}};
  const auto apply = [&] {
    std::vector<CellUpdate> batch;
    for (const auto& s : register_frame(f, writer.snapshot())) batch.push_back({s.cell, s.terrain});
    return writer.apply(batch);
  };
  CHECK(apply());
  const auto published = writer.consume();
  CHECK(published.dirty.size() == 2);
  CHECK(near(published.snapshot.at(-27, 32).cell.score[1], 2./15));
  CHECK(near(published.snapshot.at(-39, 30).cell.score[1], 2./15));
  CHECK(!apply() && writer.consume().dirty.empty() && writer.snapshot().version() == 1);
  std::cout << "frame_replay,-27,32,1," << published.snapshot.at(-27, 32).cell.score[1]
            << ",na,na,na,na,na,na," << writer.snapshot().version() << ','
            << writer.snapshot().tile_count() << ",0\n";
  f.samples[1].x_m = std::numeric_limits<double>::infinity();
  bool invalid = false;
  try { apply(); } catch (const std::invalid_argument&) { invalid = true; }
  CHECK(invalid && writer.snapshot().version() == 1);
}

void addressing() {
  const MapSnapshot map;
  const MapSnapshot shifted(.125, -1.5, .25);
  CHECK((shifted.index(-1.625, .5) == CellIndex{-1, 2}));
  for (int i = -100; i <= 100; ++i) {
    const auto boundary = i / 5.;
    CHECK((map.index(boundary, std::nextafter(boundary, -INFINITY)) == CellIndex{i, i-1}));
  }
  for (int i : {-33, -32, -1, 0, 31, 32}) {
    for (int j : {-33, -32, -1, 0, 31, 32}) {
      const auto a = tile_address({i, j});
      CHECK(a.key.x == std::floor(i / 32.) && a.key.y == std::floor(j / 32.));
      CHECK(a.x == i - 32*a.key.x && a.y == j - 32*a.key.y && a.offset() == a.y*32 + a.x);
      CHECK(map.at(i,j).status == TerrainStatus::Unknown && !map.tile_version(a.key));
      std::cout << "address," << i << ',' << j << ",na,na,na,na," << a.key.x << ',' << a.key.y
                << ',' << a.x << ',' << a.y << ',' << map.version() << ',' << map.tile_count() << ",0\n";
    }
  }
  CHECK(map.tile_count() == 0);
}

void changes() {
  TileMap store;
  const auto record = [&](const char* name, const MapChanges& c, int v, int size, int dirty) {
    CHECK(c.snapshot.version() == unsigned(v) && c.snapshot.tile_count() == unsigned(size));
    CHECK(c.dirty.size() == unsigned(dirty));
    std::cout << name << ",na,na,na,na,na,na,na,na,na,na," << c.snapshot.version()
              << ',' << c.snapshot.tile_count() << ',' << c.dirty.size() << '\n';
  };
  auto grass = sample();
  grass.cell.score.fill(.9);
  auto wall = grass;
  wall.cell.hard_obstacle = true;
  wall.status = TerrainStatus::HardObstacle;
  const auto empty = store.snapshot();
  CHECK(!store.apply({{{555, -30}, {}}}));
  record("empty", store.consume(), 0, 0, 0);
  std::vector<CellUpdate> patch;
  for (int j = -4; j <= 4; ++j)
    for (int i = -6; i <= 6; ++i) patch.push_back({{i, j}, grass});
  CHECK(store.apply(patch));
  const auto first = store.consume();
  record("insert", first, 1, 4, 4);
  CHECK(check_pose(first.snapshot, Vehicle{}, {0, 0, 0}).ok());
  CHECK(empty.at(-1, 0).status == TerrainStatus::Unknown);
  CHECK(!store.apply(patch));
  CHECK(!store.apply({{{0, 0}, wall}, {{0, 0}, grass}}));
  record("repeat", store.consume(), 1, 4, 0);
  CHECK(store.apply({{{-1, 0}, wall}}));
  auto changed = grass;
  changed.cell.precision[7] = 99;
  CHECK(store.apply({{{1, -1}, changed}}));
  const auto later = store.consume();
  record("union", later, 3, 4, 2);
  CHECK((later.dirty == std::set<TileKey>{{-1, 0}, {0, -1}}));
  CHECK((later.hard_hits == std::set<TileKey>{{-1, 0}}));
  CHECK(later.snapshot.tile_version({-1,0}) == 2 && later.snapshot.tile_version({0,-1}) == 3);
  CHECK(later.snapshot.tile_version({0,0}) == 1 && first.snapshot.tile_version({0,-1}) == 1);
  CHECK(check_pose(later.snapshot, Vehicle{}, {0, 0, 0}).failure == SweepFailure::HardObstacle);
  CHECK(check_pose(first.snapshot, Vehicle{}, {0, 0, 0}).ok());
  auto bad = grass;
  bad.cell.score[3] = std::numeric_limits<double>::quiet_NaN();
  bool rejected = false;
  try { store.apply({{{-1, 0}, grass}, {{999, 999}, bad}}); }
  catch (const std::invalid_argument&) { rejected = true; }
  CHECK(rejected && store.snapshot().at(-1, 0).cell.hard_obstacle);
  record("atomic_rejection", store.consume(), 3, 4, 0);
}
}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(9)
              << "case,i,j,channel,score,precision,range_m,tile_x,tile_y,local_x,local_y,version,tiles,dirty\n";
    registration();
    addressing();
    changes();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
