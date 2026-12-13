#pragma once

#include "nav_goal/footprint.hpp"

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <vector>

namespace nav_goal {

constexpr int kTileSide = 32;

struct TileKey {
  int x{}, y{};
  bool operator==(const TileKey& b) const { return x == b.x && y == b.y; }
  bool operator!=(const TileKey& b) const { return !(*this == b); }
  bool operator<(const TileKey& b) const { return x < b.x || (x == b.x && y < b.y); }
};

struct TileAddress {
  TileKey key;
  int x{}, y{};  // Within the tile, in [0, 32).
  int offset() const { return y * kTileSide + x; }
};

TileAddress tile_address(CellIndex cell);

enum class FrameAxes { Body, World };

struct FrameSample {
  double x_m{}, y_m{};  // Body offset or absolute world position, in meters.
  TerrainQuery terrain;
};

struct ObservationFrame {
  std::uint64_t id{};
  double stamp_s{};
  Pose pose{};
  FrameAxes coordinates{FrameAxes::Body};
  FrameAxes headings{FrameAxes::Body};
  std::vector<FrameSample> samples;
};

struct RegisteredSample {
  CellIndex cell;
  double range_m{};
  TerrainQuery terrain;
};

struct CellUpdate {
  CellIndex cell;
  TerrainQuery terrain;
};

class MapSnapshot final : public TerrainMap {
 public:
  explicit MapSnapshot(double resolution_m = .2, double origin_x_m = 0, double origin_y_m = 0);
  double resolution_m() const override { return resolution_; }
  double origin_x_m() const override { return ox_; }
  double origin_y_m() const override { return oy_; }
  int cells_per_meter() const override { return cpm_; }
  TerrainQuery at(int i, int j) const override;
  CellIndex index(double x_m, double y_m) const;
  std::uint64_t version() const { return version_; }
  std::uint64_t tile_version(TileKey key) const;  // Zero for an unallocated tile.
  std::size_t tile_count() const { return tiles_.size(); }

 private:
  friend class TileMap;
  struct Tile {
    std::uint64_t version{};
    std::array<TerrainQuery, kTileSide * kTileSide> cells{};
  };
  double resolution_, ox_, oy_;
  int cpm_{};
  std::uint64_t version_{};
  std::map<TileKey, std::shared_ptr<const Tile>> tiles_;
};

// One result per input, in input order. Does not read the target's cells.
std::vector<RegisteredSample> register_frame(const ObservationFrame& frame, const MapSnapshot& map);

struct MapChanges {
  MapSnapshot snapshot;
  std::set<TileKey> dirty;      // Union of all changed tiles since the last consume().
  std::set<TileKey> hard_hits;  // Includes obstacles cleared before consumption.
  std::uint64_t base_version{};  // Version at the previous consumption.
};

class TileMap {
 public:
  explicit TileMap(double resolution_m = .2, double origin_x_m = 0, double origin_y_m = 0)
      : current_(resolution_m, origin_x_m, origin_y_m) {}

  MapSnapshot snapshot() const { return current_; }
  // Batch replacement. The last value for each cell wins. Returns true iff
  // the content changed. Invalid batches do not publish partial updates.
  bool apply(const std::vector<CellUpdate>& updates);
  MapChanges consume();

 private:
  MapSnapshot current_;
  std::set<TileKey> dirty_, hard_hits_;
  std::uint64_t consumed_version_{};
};

}  // namespace nav_goal
