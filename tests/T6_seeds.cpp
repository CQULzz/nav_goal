#include "nav_goal/seeds.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace {
using namespace nav_goal;
using Role = SeedRole;
using Reason = SeedReason;
using Seeds = std::vector<Seed>;

#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

constexpr CellIndex center{75, 75};
constexpr CellIndex mouth{74, 50};

bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

template <typename T>
std::string names(const std::set<T>& tags, const char* const* text) {
  std::string result;
  for (const auto t : tags) {
    if (!result.empty()) result += '|';
    result += text[static_cast<int>(t)];
  }
  return result;
}

std::string rows(const std::string& name, const Seeds& seeds) {
  const char* roles[] = {"bottleneck", "directional", "portal", "turnaround"};
  const char* reasons[] = {"side_walls", "narrow_headings", "turn_locked", "opposite_gap",
                           "one_exit", "opening", "reachable_turn"};
  std::ostringstream out;
  out << std::setprecision(12);
  if (seeds.empty()) out << name << ",0,0,na,na,na,na,na,na,none,none,0,0,0,0,none\n";
  std::size_t rank = 0;
  for (const auto& s : seeds) {
    out << name << ',' << seeds.size() << ',' << ++rank << ',' << s.cell.i << ',' << s.cell.j
        << ',' << s.pose.x_m << ',' << s.pose.y_m << ',' << heading_bin(s.pose.yaw_rad)
        << ",0x" << std::hex << std::setw(2) << std::setfill('0') << unsigned(s.component) << std::dec
        << ',' << names(s.roles, roles) << ',' << names(s.reasons, reasons) << ',' << s.protected_anchor()
        << ',' << s.priority() << ',' << s.opposite_gap << ',' << s.links.size() << ',';
    if (s.links.empty()) out << "none";
    for (std::size_t i = 0; i < s.links.size(); ++i) {
      const auto& link = s.links[i];
      if (i) out << '|';
      out << link.entrance.x_m << '/' << link.entrance.y_m << '/' << heading_bin(link.entrance.yaw_rad)
          << "/0x" << std::hex << unsigned(link.component) << std::dec << '/';
      for (const auto& cmd : link.commands) {
        if (cmd.action == Action::Pivot) out << (cmd.delta_yaw_rad > 0 ? '+' : '-');
        else out << (cmd.action == Action::Forward ? 'F' : 'R') << cmd.length_m;
      }
    }
    out << '\n';
  }
  return out.str();
}

const Seed& find(const Seeds& seeds, CellIndex cell, HeadingMask mask) {
  for (const auto& s : seeds)
    if (s.cell == cell && s.component == mask) return s;
  throw std::runtime_error("missing cell/component " + std::to_string(cell.i) + "/" +
                           std::to_string(cell.j) + "/" + std::to_string(mask));
}

std::size_t count(const Seeds& seeds, Role role) {
  return std::count_if(seeds.begin(), seeds.end(), [role](const Seed& s) { return s.roles.count(role); });
}

// Independently rebuild T4 at every returned site. Each claimed link has to
// start at a real retained portal and replay all the way to the opposite yaw.
void verify(const std::string& name, const Seeds& seeds, const TerrainMap& map, const Vehicle& car,
            const SeedConfig& cfg = {}) {
  std::set<std::pair<CellIndex, HeadingMask>> seen;
  int priority = 100;
  bool unprotected = false;
  for (const auto& s : seeds) {
    CHECK(!s.reasons.empty() && !s.roles.empty() && seen.emplace(s.cell, s.component).second);
    CHECK(s.priority() <= priority);
    priority = s.priority();
    CHECK(s.protected_anchor() == bool(s.roles.count(Role::Portal) || s.roles.count(Role::Turnaround)));
    CHECK(!unprotected || !s.protected_anchor());
    unprotected = !s.protected_anchor();
    CHECK(s.roles.count(Role::Turnaround) == !s.links.empty());
    CHECK(near(s.pose.x_m, map.origin_x_m() + (s.cell.i + .5) * map.resolution_m()));
    CHECK(near(s.pose.y_m, map.origin_y_m() + (s.cell.j + .5) * map.resolution_m()));
    const auto site = build_rotations(map, car, s.pose.x_m, s.pose.y_m, cfg.motion);
    CHECK(s.component & (1u << heading_bin(s.pose.yaw_rad)));
    const auto& cs = site.graph.components();
    CHECK(std::any_of(cs.begin(), cs.end(), [&](const RotationComponent& c) { return c.mask == s.component; }));
    for (const auto& link : s.links) {
      const auto k = heading_bin(link.entrance.yaw_rad);
      CHECK(std::any_of(seeds.begin(), seeds.end(), [&](const Seed& p) {
        return p.roles.count(Role::Portal) && p.component == link.component &&
               (p.component & (1u << k)) && near(p.pose.x_m, link.entrance.x_m) &&
               near(p.pose.y_m, link.entrance.y_m);
      }));
      CHECK((s.component & (1u << k)) && (s.component & (1u << ((k + 4) % 8))));
      CHECK(link.commands.size() == 5 && link.commands.front().action != Action::Pivot);
      const Pose goal{s.pose.x_m, s.pose.y_m, link.entrance.yaw_rad + kPi};
      const auto edge = evaluate_motion(map, car, link.entrance, link.commands, Gear::Forward,
                                        cfg.motion, goal);
      CHECK(edge.ok() && !edge.affected_cells.empty());
      for (const auto& seg : edge.segments)
        CHECK(check_trajectory(map, car, seg.samples, cfg.motion.footprint).ok());
    }
  }
  std::cout << rows(name, seeds);
}

struct Patch final : TerrainMap {
  const Scene& base;
  explicit Patch(const Scene& scene) : base(scene) {}
  std::map<CellIndex, TerrainQuery> overrides;
  double resolution_m() const override { return Scene::kResolutionM; }
  int cells_per_meter() const override { return Scene::kCellsPerMeter; }
  TerrainQuery at(int i, int j) const override {
    auto it = overrides.find({i, j});
    return it == overrides.end() ? base.at(i, j) : it->second;
  }
};

void check_signals(const Scene& a, Vehicle car) {
  Patch map(a);
  const auto grass = a.at(center.i, center.j);
  auto& q = map.overrides[center];
  SeedConfig cfg;
  cfg.turn_search_m = 0;
  const auto sample = [&](const std::string& name) {
    auto seeds = find_seeds(map, car, {center}, cfg);
    verify(name, seeds, map, car, cfg);
    return seeds;
  };
  q = grass;
  q.cell.score = {.9, .9, .1, .1, .9, .9, .1, .1};
  const auto split = sample("angle_only");
  CHECK(split.size() == 2);
  for (auto mask : {0x03, 0x30}) {
    const auto& s = find(split, center, mask);
    CHECK(s.reasons.count(Reason::NarrowHeadings) && !s.reasons.count(Reason::TurnLocked));
  }

  q = grass;
  q.pivot_allowed = false;
  const auto locked = sample("turn_only");
  CHECK(locked.size() == 8);
  for (const auto& s : locked)
    CHECK(s.reasons.count(Reason::TurnLocked) && !s.reasons.count(Reason::NarrowHeadings));
  cfg.motion.footprint.max_samples = 10;
  CHECK(sample("pivot_timeout").empty());
  cfg.motion.footprint.max_samples = 65536;

  q = grass;
  q.cell.score[0] = .99;
  q.cell.score[4] = .67;
  const auto directional = sample("gap_only");
  CHECK(directional.size() == 1 && directional[0].component == 0xff);
  CHECK(near(directional[0].opposite_gap, .32) && near(directional[0].pose.yaw_rad, 0));
  CHECK(directional[0].roles == std::set<Role>{Role::Directional});
  CHECK(!directional[0].protected_anchor() && directional[0].reasons.size() == 1);
  cfg.use_opposite_gap = false;
  CHECK(sample("gap_only_off").empty());
  cfg.use_opposite_gap = true;
  q.cell.precision[4] = 0;
  CHECK(sample("unknown_opposite").empty());
  q.cell.precision[4] = 10000;
  q.cell.precision[0] = 4;
  cfg.motion.footprint.risk_kappa = .2;
  CHECK(sample("gap_risk").empty());
  cfg.motion.footprint.risk_kappa = 0;

  // The square body can still rotate between these two point obstacles.
  car.length_m = car.width_m;
  q = grass;
  const TerrainQuery wall{TerrainStatus::HardObstacle};
  map.overrides[{75, 80}] = wall;
  map.overrides[{75, 70}] = wall;
  const auto pinch = sample("two_walls");
  CHECK(pinch.size() == 1 && pinch[0].component == 0xff);
  CHECK(pinch[0].reasons.count(Reason::SideWalls) && !pinch[0].reasons.count(Reason::NarrowHeadings));
  map.overrides[{75, 70}] = TerrainQuery{};
  CHECK(sample("unknown_side").empty());
  map.overrides[{75, 70}] = {TerrainStatus::OutOfBounds};
  CHECK(sample("outside_side").empty());
  map.overrides[{75, 70}] = wall;
  cfg.side_widths = 1.25;
  CHECK(sample("farther_probes").empty());
}

void check_slope(const Vehicle& car) {
  const Scene b(SceneId::B), control(SceneId::BNoWestLimit);
  const auto on = find_seeds(b, car);
  verify("B", on, SceneMap(b), car);
  CHECK(count(on, Role::Portal) > 0 && count(on, Role::Turnaround) > 0);
  SeedConfig cfg;
  cfg.use_opposite_gap = false;
  const auto off = find_seeds(b, car, cfg);
  verify("B_gap_off", off, SceneMap(b), car, cfg);
  CHECK(!count(off, Role::Directional));
  std::size_t gap_only = 0;
  for (auto s : on) {
    if (s.roles == std::set<Role>{Role::Directional}) {
      // An oblique footprint may fall off the map before T2 can score
      // its heading. Such a rejection is not known terrain narrowing.
      CHECK(s.component == 1 && near(s.opposite_gap, .65));
      CHECK(s.reasons == std::set<Reason>({Reason::OppositeGap, Reason::OneExit}));
      for (auto k : {1, 7})
        CHECK(check_pose(b, car, {s.pose.x_m, s.pose.y_m, k * kPi / 4}).failure ==
              SweepFailure::OutOfBounds);
      CHECK(std::none_of(off.begin(), off.end(), [&](const Seed& t) { return t.cell == s.cell; }));
      ++gap_only;
      continue;
    }
    const auto& other = find(off, s.cell, s.component);
    if (s.roles.count(Role::Turnaround)) {
      CHECK(near(s.pose.x_m, 20.1) && s.links.size() == 1);
      CHECK(near(s.links.front().entrance.x_m, 19.9));
      CHECK(s.links.front().commands.front().action == Action::Forward);
      CHECK(s.priority() == other.priority());
      CHECK(rows("same", {s}) == rows("same", {other}));
    } else {
      CHECK(s.component == 0x01 && s.roles.count(Role::Bottleneck));
      CHECK(near(s.opposite_gap, .65) && near(other.opposite_gap, 0));
      CHECK(s.reasons.count(Reason::OneExit) && s.priority() > other.priority());
      CHECK(s.roles.erase(Role::Directional) && s.reasons.erase(Reason::OppositeGap));
      CHECK(s.roles == other.roles && s.reasons == other.reasons);
    }
  }
  CHECK(gap_only > 0 && off.size() + gap_only == on.size());

  // The same inbound portal can only reverse to the west bank in the control.
  const CellIndex entry{50, 75};
  const auto restricted = find_seeds(SceneMap(b), car, {entry});
  verify("B_entry", restricted, SceneMap(b), car);
  CHECK(restricted.size() == 1 && restricted[0].roles.count(Role::Portal));
  const auto allowed = find_seeds(SceneMap(control), car, {entry});
  verify("B_no_ban", allowed, SceneMap(control), car);
  CHECK(allowed.size() == 2 && !find(allowed, entry, 1).reasons.count(Reason::OneExit));
  const auto& bay = find(allowed, {49, 75}, 0xff);
  CHECK(bay.links.size() == 1 && bay.links[0].commands[0].action == Action::Reverse);
}

void check_valley(const Scene& c, Vehicle car) {
  const SceneMap map(c);
  const auto seeds = find_seeds(c, car);
  verify("C", seeds, map, car);
  CHECK(count(seeds, Role::Portal) == 2 && count(seeds, Role::Turnaround) == 1);
  for (auto mask : {0x04, 0x40}) {
    const auto& s = find(seeds, mouth, mask);
    CHECK(s.roles.count(Role::Portal) && s.protected_anchor());
    CHECK(s.reasons.count(Reason::SideWalls) && s.reasons.count(Reason::NarrowHeadings));
    CHECK(s.reasons.count(Reason::TurnLocked) && !s.reasons.count(Reason::OneExit));
  }
  const auto& bay = find(seeds, {74, 44}, 0xff);
  CHECK(bay.links.size() == 2 && bay.protected_anchor());
  std::set<HeadingMask> approaches;
  for (const auto& link : bay.links) {
    approaches.insert(link.component);
    CHECK(near(link.commands[0].length_m, 1.2));
    CHECK(link.commands[0].action == (link.component == 4 ? Action::Reverse : Action::Forward));
  }
  CHECK(approaches == std::set<HeadingMask>({4, 64}));
  for (int j = 45; j < 50; ++j) {
    const auto closer = build_rotations(map, car, 14.9, (j + .5) / 5.);
    if (j == 45) CHECK(closer.graph.feasible_mask() == 0xff);
    CHECK(!closer.graph.path(2, 6) && !closer.graph.path(6, 2));
  }

  SeedConfig cfg;
  cfg.spacing_m = 0;
  const auto both = find_seeds(map, car, {mouth, {75, 50}, mouth, {75, 50}}, cfg);
  verify("C_unthinned", both, map, car, cfg);
  CHECK(count(both, Role::Portal) == 4 && count(both, Role::Turnaround) == 2);
  for (const auto& s : both)
    if (s.roles.count(Role::Turnaround)) CHECK(s.links.size() == 2);
  cfg.turn_search_m = 1;
  const auto short_ray = find_seeds(map, car, {mouth}, cfg);
  verify("C_short_ray", short_ray, map, car, cfg);
  CHECK(short_ray.size() == 2 && !count(short_ray, Role::Turnaround));
  cfg = {};
  cfg.motion.footprint.max_samples = 50;  // Sufficient per pivot, insufficient for the full link.
  const auto limited = find_seeds(map, car, {mouth}, cfg);
  verify("C_limit", limited, map, car, cfg);
  CHECK(limited.size() == 2 && !count(limited, Role::Turnaround));

  Patch geometry(c);
  geometry.overrides[mouth] = c.at(74, 30);  // Isotropic terrain, same two walls.
  const auto physical = find_seeds(geometry, car, {mouth});
  verify("C_geometry", physical, geometry, car);
  for (auto mask : {4, 64}) {
    const auto& s = find(physical, mouth, mask);
    CHECK(s.reasons.count(Reason::SideWalls) && s.reasons.count(Reason::TurnLocked));
    CHECK(s.reasons.count(Reason::NarrowHeadings) && s.roles.count(Role::Portal));
  }

  // The bay and the entrance still fit. Remove evidence only for the
  // north-facing approach in an intermediate cell.
  Patch cut(c);
  auto& q = cut.overrides[{74, 47}];
  q = c.at(74, 47);
  q.cell.precision[2] = 0;
  const auto partial = find_seeds(cut, car, {mouth});
  verify("C_missing_midpoint", partial, cut, car);
  const auto& links = find(partial, {74, 44}, 0xff).links;
  CHECK(links.size() == 1 && links[0].component == 0x40);
  car.supports_pivot = false;
  const auto fixed = find_seeds(map, car, {mouth});
  verify("C_fixed", fixed, map, car);
  CHECK(fixed.size() == 2 && !count(fixed, Role::Turnaround));
}

// Shift the full C fixture, optionally rotating its geometry and all eight
// terrain channels by a quarter turn. Include negative grid coordinates.
struct MovedValley final : TerrainMap {
  const Scene& c;
  bool rotate;
  MovedValley(const Scene& scene, bool turn) : c(scene), rotate(turn) {}
  double resolution_m() const override { return .2; }
  int cells_per_meter() const override { return 5; }
  double origin_x_m() const override { return -1.4; }
  double origin_y_m() const override { return 2; }
  CellIndex moved(int i, int j) const {
    return rotate ? CellIndex{16 - j, i - 67} : CellIndex{i + 17, j - 67};
  }
  TerrainQuery at(int i, int j) const override {
    if (!rotate) return c.at(i - 17, j + 67);
    auto q = c.at(j + 67, 16 - i);
    auto& score = q.cell.score;
    auto& precision = q.cell.precision;
    std::rotate(score.begin(), score.end() - 2, score.end());
    std::rotate(precision.begin(), precision.end() - 2, precision.end());
    return q;
  }
};

void check_moved(const Scene& c, const Vehicle& car) {
  for (const bool turn : {false, true}) {
    const MovedValley map(c, turn);
    std::vector<CellIndex> cells;
    for (int i = 0; i < c.width(); ++i)
      for (int j = 0; j < c.height(); ++j) cells.push_back(map.moved(i, j));
    const auto seeds = find_seeds(map, car, cells);
    verify(turn ? "C_rotated" : "C_shifted", seeds, map, car);
    CHECK(count(seeds, Role::Portal) == 2 && count(seeds, Role::Turnaround) == 1);
    const auto entry = map.moved(mouth.i, mouth.j);
    CHECK(find(seeds, entry, turn ? 0x10 : 0x04).roles.count(Role::Portal));
    CHECK(find(seeds, entry, turn ? 0x01 : 0x40).roles.count(Role::Portal));
    const auto& bay = find(seeds, map.moved(74, 44), 0xff);
    CHECK(bay.links.size() == 2);

    std::mt19937 rng(42);
    const auto copy = cells;
    cells.insert(cells.end(), copy.begin(), copy.end());
    std::shuffle(cells.begin(), cells.end(), rng);
    const auto repeat = find_seeds(map, car, std::move(cells));
    CHECK(rows("repeat", seeds) == rows("repeat", repeat));
  }
}

void check_ranking(const Scene& a, const Vehicle& car) {
  Patch map(a);
  const std::vector<CellIndex> cells{{50, 60}, {52, 60}, {80, 60}};
  for (auto p : cells) {
    auto q = a.at(p.i, p.j);
    q.cell.score[0] = p.i == 52 ? .99 : .96;
    q.cell.score[4] = .65;
    map.overrides[p] = q;
  }
  const auto ranked = find_seeds(map, car, cells);
  verify("gap_rank", ranked, map, car);
  CHECK(ranked.size() == 2 && ranked[0].cell == cells[1] && ranked[1].cell == cells[2]);
  CHECK(ranked[0].opposite_gap > ranked[1].opposite_gap);
  SeedConfig cfg;
  cfg.spacing_m = 0;
  const auto all = find_seeds(map, car, cells, cfg);
  CHECK(all.size() == 3 && all[1].cell == cells[0] && all[2].cell == cells[2]);
  cfg.spacing_m = -1;
  try { find_seeds(map, car, cells, cfg); CHECK(false); }
  catch (const std::invalid_argument&) {}
  cfg = {};
  cfg.side_widths = std::numeric_limits<double>::infinity();
  try { find_seeds(map, car, cells, cfg); CHECK(false); }
  catch (const std::invalid_argument&) {}
  cfg = {};
  cfg.motion.reverse_factor = 0;
  try { find_seeds(map, car, {}, cfg); CHECK(false); }
  catch (const std::invalid_argument&) {}
}

}  // namespace

int main() {
  try {
    std::cout << "case,count,rank,i,j,x_m,y_m,heading,component,roles,reasons,protected,priority,"
                 "opposite_gap,links,entrance_x_y_heading_component_actions\n";
    Vehicle car;
    car.supports_pivot = true;
    const Scene a(SceneId::A), c(SceneId::C);
    const auto open = find_seeds(a, car);
    verify("A", open, SceneMap(a), car);
    CHECK(open.empty() && find_seeds(a, Vehicle{}).empty());
    CHECK(find_seeds(Scene(SceneId::ANoisy, 42), car).empty());
    check_signals(a, car);
    check_ranking(a, car);
    check_valley(c, car);
    check_moved(c, car);
    check_slope(car);
    return std::cout ? 0 : 1;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
