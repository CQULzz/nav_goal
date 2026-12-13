#include "nav_goal/index.hpp"

namespace nav_goal {

void DependencyIndex::unlink(TileKey tile, ObjectId object) {
  const auto it = by_tile_.find(tile);
  if (it == by_tile_.end()) return;
  it->second.erase(object);
  if (it->second.empty()) by_tile_.erase(it);
}

void DependencyIndex::replace(ObjectId object, const std::set<TileKey>& keys) {
  if (keys.empty()) {
    erase(object);
    return;
  }
  if (dependencies(object) == keys) return;

  // Keep the previous read set intact until all new links are allocated.
  auto next = keys;
  const auto [it, inserted] = by_object_.try_emplace(object);
  auto& previous = it->second;
  try {
    for (const auto& key : next)
      if (!previous.count(key)) by_tile_[key].insert(object);
  } catch (...) {
    for (const auto& key : next)
      if (!previous.count(key)) unlink(key, object);
    if (inserted) by_object_.erase(it);
    throw;
  }
  for (const auto& key : previous)
    if (!next.count(key)) unlink(key, object);
  previous.swap(next);
}

bool DependencyIndex::erase(ObjectId object) {
  const auto it = by_object_.find(object);
  if (it == by_object_.end()) return false;
  for (const auto& key : it->second) unlink(key, object);
  by_object_.erase(it);
  return true;
}

const std::set<TileKey>& DependencyIndex::dependencies(ObjectId object) const {
  static const std::set<TileKey> empty;
  const auto it = by_object_.find(object);
  return it == by_object_.end() ? empty : it->second;
}

const std::set<ObjectId>& DependencyIndex::affected(TileKey tile) const {
  static const std::set<ObjectId> empty;
  const auto it = by_tile_.find(tile);
  return it == by_tile_.end() ? empty : it->second;
}

bool DependencyIndex::consistent() const {
  const auto mirrored = [](const auto& forward, const auto& reverse) {
    for (const auto& [key, values] : forward) {
      if (values.empty()) return false;
      for (const auto& value : values) {
        const auto it = reverse.find(value);
        if (it == reverse.end() || !it->second.count(key)) return false;
      }
    }
    return true;
  };
  return mirrored(by_object_, by_tile_) && mirrored(by_tile_, by_object_);
}

}  // namespace nav_goal
