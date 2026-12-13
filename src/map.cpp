#include "nav_goal/map.hpp"
#include "sweep_detail.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace nav_goal {
namespace {

void split(int cell, int& tile, int& local) {
  tile = cell / kTileSide;
  local = cell % kTileSide;
  if (local < 0) {
    --tile;
    local += kTileSide;
  }
}

bool same(const TerrainQuery& a, const TerrainQuery& b) {
  return a.status == b.status && a.source == b.source &&
         a.pivot_allowed == b.pivot_allowed && a.forbid_westward == b.forbid_westward &&
         a.cell.visit == b.cell.visit && a.cell.hard_obstacle == b.cell.hard_obstacle &&
         a.cell.score == b.cell.score && a.cell.precision == b.cell.precision;
}

// A missing channel has no score. Neither a zero score nor a lack of
// directional measurements makes a hard obstacle disappear.
TerrainQuery normalized(TerrainQuery q) {
  if (q.status != TerrainStatus::Unknown && q.status != TerrainStatus::Known &&
      q.status != TerrainStatus::HardObstacle)
    throw std::invalid_argument("invalid terrain observation");
  bool measured = false;
  for (std::size_t k = 0; k < kHeadings; ++k) {
    auto& s = q.cell.score[k];
    auto& p = q.cell.precision[k];
    if (!std::isfinite(s) || s < 0 || s > 1 || !std::isfinite(p) || p < 0)
      throw std::invalid_argument("invalid channel score or precision");
    if (q.status == TerrainStatus::Unknown || p == 0) s = p = 0;
    else measured = true;
  }
  if (q.status == TerrainStatus::HardObstacle || q.cell.hard_obstacle) {
    q.status = TerrainStatus::HardObstacle;
    q.cell.hard_obstacle = true;
  } else if (!measured) {
    q.status = TerrainStatus::Unknown;
  }
  return q;
}

bool valid_axes(FrameAxes axes) {
  return axes == FrameAxes::Body || axes == FrameAxes::World;
}

// Keep the signed remainder so a tiny negative shift is not rounded to 8.
// Exact integer multiples can lose a bit when reduced modulo 2π first.
double heading_shift(double yaw) {
  constexpr double step = kPi / 4;
  if (std::abs(yaw) <= 65536 * step) {
    const double whole = std::round(yaw / step);
    if (yaw == whole * step) return std::fmod(whole, kHeadings);
  }
  return std::fmod(yaw, 2 * kPi) / step;
}

TerrainQuery rotate(TerrainQuery q, double bins) {
  constexpr int count = static_cast<int>(kHeadings);
  const auto whole = static_cast<int>(bins);
  const double w = std::abs(bins - whole);
  const auto& s = q.cell.score;
  const auto& p = q.cell.precision;
  auto result = q;
  for (int k = 0; k < count; ++k) {
    const auto b = (k + count - whole) % count;
    const auto a = (b + count + (bins < 0 ? 1 : -1)) % count;
    if (p[b] == 0 || (w > 0 && p[a] == 0)) {
      result.cell.score[k] = result.cell.precision[k] = 0;
      continue;
    }
    result.cell.score[k] = (1 - w) * s[b] + w * s[a];
    result.cell.precision[k] = (1 - w) * p[b] + w * p[a];
  }
  return normalized(result);
}

}  // namespace

TileAddress tile_address(CellIndex cell) {
  TileAddress address;
  split(cell.i, address.key.x, address.x);
  split(cell.j, address.key.y, address.y);
  return address;
}

MapSnapshot::MapSnapshot(double resolution_m, double origin_x_m, double origin_y_m)
    : resolution_(resolution_m), ox_(origin_x_m), oy_(origin_y_m) {
  if (!(resolution_ > 0) || !std::isfinite(resolution_) ||
      !std::isfinite(ox_) || !std::isfinite(oy_))
    throw std::invalid_argument("invalid grid geometry");
  const double reciprocal = std::round(1. / resolution_);
  if (reciprocal >= 1 && reciprocal <= std::numeric_limits<int>::max() &&
      1. / reciprocal == resolution_)
    cpm_ = static_cast<int>(reciprocal);
}

TerrainQuery MapSnapshot::at(int i, int j) const {
  const auto address = tile_address({i, j});
  const auto pos = tiles_.find(address.key);
  if (pos == tiles_.end()) return {};
  return pos->second->cells[address.offset()];
}

CellIndex MapSnapshot::index(double x_m, double y_m) const {
  CellIndex result;
  if (!detail::world_to_cell(*this, x_m, y_m, result))
    throw std::invalid_argument("invalid or out-of-range grid position");
  return result;
}

std::uint64_t MapSnapshot::tile_version(TileKey key) const {
  const auto pos = tiles_.find(key);
  return pos == tiles_.end() ? 0 : pos->second->version;
}

std::vector<RegisteredSample> register_frame(const ObservationFrame& frame, const MapSnapshot& map) {
  const auto& pose = frame.pose;
  if (!std::isfinite(frame.stamp_s) || !std::isfinite(pose.x_m) || !std::isfinite(pose.y_m) ||
      !std::isfinite(pose.yaw_rad) || !valid_axes(frame.coordinates) || !valid_axes(frame.headings))
    throw std::invalid_argument("invalid frame metadata");

  const double bins = heading_shift(pose.yaw_rad);
  double c = std::cos(pose.yaw_rad), s = std::sin(pose.yaw_rad);
  // A tiny trig residual at a cardinal orientation can move a grid-line
  // observation to the wrong side, especially near zero or a negative tile.
  if (std::fmod(bins, 2.) == 0) {
    const int k = (static_cast<int>(bins) + 8) % 8;
    c = (k == 0) - (k == 4);
    s = (k == 2) - (k == 6);
  }
  std::vector<RegisteredSample> result;
  result.reserve(frame.samples.size());
  for (const auto& sample : frame.samples) {
    double x = sample.x_m, y = sample.y_m;
    double range;
    if (frame.coordinates == FrameAxes::Body) {
      range = std::hypot(x, y);
      x = pose.x_m + (c * sample.x_m - s * sample.y_m);
      y = pose.y_m + (s * sample.x_m + c * sample.y_m);
    } else {
      range = std::hypot(x - pose.x_m, y - pose.y_m);
    }
    if (!std::isfinite(range)) throw std::invalid_argument("invalid sample range");
    auto terrain = normalized(sample.terrain);
    if (frame.headings == FrameAxes::Body) terrain = rotate(terrain, bins);
    result.push_back({map.index(x, y), range, terrain});
  }
  return result;
}

bool TileMap::apply(const std::vector<CellUpdate>& updates) {
  std::map<CellIndex, TerrainQuery> final;
  for (const auto& u : updates) final[u.cell] = normalized(u.terrain);

  // Detach each changed tile once. Published snapshots hold only const
  // tiles, and no state is published until the entire batch is ready.
  std::map<TileKey, std::shared_ptr<MapSnapshot::Tile>> changed;
  std::set<TileKey> hits;
  for (const auto& [cell, value] : final) {
    if (same(current_.at(cell.i, cell.j), value)) continue;
    const auto address = tile_address(cell);
    auto& tile = changed[address.key];
    if (!tile) {
      const auto old = current_.tiles_.find(address.key);
      tile = old == current_.tiles_.end() ? std::make_shared<MapSnapshot::Tile>() :
                                          std::make_shared<MapSnapshot::Tile>(*old->second);
    }
    tile->cells[address.offset()] = value;
    if (value.cell.hard_obstacle) hits.insert(address.key);
  }
  if (changed.empty()) return false;
  if (current_.version_ == std::numeric_limits<std::uint64_t>::max())
    throw std::overflow_error("map version exhausted");

  auto next = current_;
  auto dirty = dirty_;
  hits.insert(hard_hits_.begin(), hard_hits_.end());
  ++next.version_;
  for (auto& [key, tile] : changed) {
    dirty.insert(key);
    tile->version = next.version_;
    next.tiles_[key] = std::move(tile);
  }
  current_ = std::move(next);
  dirty_ = std::move(dirty);
  hard_hits_ = std::move(hits);
  return true;
}

MapChanges TileMap::consume() {
  MapChanges result{current_, {}, {}, consumed_version_};
  consumed_version_ = current_.version();
  result.dirty.swap(dirty_);
  result.hard_hits.swap(hard_hits_);
  return result;
}

}  // namespace nav_goal
