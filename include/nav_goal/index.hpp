#pragma once

#include "nav_goal/map.hpp"

#include <cstddef>
#include <map>
#include <set>

namespace nav_goal {

enum class ObjectKind { Site, Edge };

// Stable IDs belong to the repair layer. A site and an edge may share a number.
struct ObjectId {
  ObjectKind kind{};
  std::size_t id{};
  bool operator<(const ObjectId& b) const {
    return kind < b.kind || (kind == b.kind && id < b.id);
  }
  bool operator==(const ObjectId& b) const { return kind == b.kind && id == b.id; }
};

class DependencyIndex {
 public:
  // Replace the complete read set. An empty set removes the object.
  void replace(ObjectId object, const std::set<TileKey>& keys);
  bool erase(ObjectId object);

  // Missing entries return empty sets. Copy a view before mutating the index.
  const std::set<TileKey>& dependencies(ObjectId object) const;
  const std::set<ObjectId>& affected(TileKey tile) const;
  bool consistent() const;

 private:
  void unlink(TileKey tile, ObjectId object);
  std::map<ObjectId, std::set<TileKey>> by_object_;
  std::map<TileKey, std::set<ObjectId>> by_tile_;
};

}  // namespace nav_goal
