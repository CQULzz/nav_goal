#include "nav_goal/prune.hpp"
#include "prune_oracle.hpp"
#include "prune_recovery.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
using namespace nav_goal;
using Reason = PruneReason;
#define CHECK(expr) do { if (!(expr)) throw std::runtime_error( \
    "line " + std::to_string(__LINE__) + ": " #expr); } while (false)

constexpr Vehicle car{2, 1.2, 2.5, true};
constexpr ObjectId edge{ObjectKind::Edge, 0}, middle{ObjectKind::Site, 1};
bool near(double x, double y) { return x == y || std::abs(x-y) < 1e-8; }
MotionPrimitive f(double meters) { return {Action::Forward, meters, 0}; }
MotionPrimitive r(double meters) { return {Action::Reverse, meters, 0}; }
MotionPrimitive pivot(double rad) { return {Action::Pivot, 0, rad}; }

struct Fixture {
  Scene world{SceneId::A};
  MotionConfig cfg;
  RepairView ref{Roadmap{}, {}, {}, {}, 8};
  PrunePolicy policy;
  Fixture() { cfg.terrain_weight = 0; }

  void node(int i, int j, std::set<SeedRole> roles = {}) {
    Seed seed;
    seed.cell = {i,j};
    seed.pose = {(i+.5)/5, (j+.5)/5, 0};
    seed.component = 0xff;
    seed.roles = std::move(roles);
    const auto id = ref.graph.add_hub({seed, build_rotations(world, car, seed.pose.x_m,
                                                             seed.pose.y_m, cfg), 1});
    policy.history.insert(id);
    ref.sites.push_back(id);
  }

  void road(HubId a, HubId b, std::vector<MotionPrimitive> cmds, int start = 0, int end = 0) {
    const auto p = ref.graph.hubs()[a].pose(start), q = ref.graph.hubs()[b].pose(end);
    auto m = evaluate_motion(world, car, p, cmds, Gear::None, cfg, q);
    CHECK(m.ok());
    ref.edges.push_back(ref.edges.size());
    ref.graph.add_edge({a,b,std::size_t(start),std::size_t(end),std::move(m),1});
  }

  void elbow(std::set<SeedRole> roles = {}) {
    node(25,50);
    node(50,50,roles);
    node(50,75);
    road(0,2,{f(5),pivot(kPi/2),f(5)},0,2);
    road(0,1,{f(5)});
    road(1,2,{f(5)},2,2);
  }
};

// Independent construction of each trial, even when the planner rejects it.
RepairView drop(const RepairView& before, ObjectId candidate) {
  RepairView out{Roadmap(before.graph.switch_cost()), {}, {}, {}, before.version};
  std::vector<std::optional<HubId>> ids(before.sites.size());
  for (HubId h = 0; h < before.sites.size(); ++h) {
    if (candidate.kind == ObjectKind::Site && before.sites[h] == candidate.id) continue;
    ids[h] = out.graph.add_hub(before.graph.hubs()[h]);
    out.sites.push_back(before.sites[h]);
    if (before.frontiers.count(h)) out.frontiers.insert(*ids[h]);
  }
  for (std::size_t i = 0; i < before.edges.size(); ++i) {
    auto e = before.graph.edges()[i];
    if (!ids[e.from] || !ids[e.to] ||
        (candidate.kind == ObjectKind::Edge && before.edges[i] == candidate.id)) continue;
    e.from = *ids[e.from];
    e.to = *ids[e.to];
    out.graph.add_edge(std::move(e));
    out.edges.push_back(before.edges[i]);
  }
  return out;
}

bool same(PassageState a, PassageState b) {
  return a.site == b.site && a.heading == b.heading && a.gear == b.gear;
}

// Replay every certificate, including the exact gear at each pivot and road.
void witness(const Fixture& t, const RepairView& trial, const Alternative& path) {
  if (!std::isfinite(path.after)) {
    CHECK(path.steps.empty());
    return;
  }
  auto at = path.from;
  double sum = 0;
  for (const auto& step : path.steps) {
    CHECK(same(at, step.from));
    std::vector<MotionPrimitive> cmds;
    if (step.edge) {
      const auto& ids = trial.edges;
      const auto id = std::find(ids.begin(), ids.end(), *step.edge);
      CHECK(id != ids.end());
      const auto& e = trial.graph.edges().at(id - ids.begin());
      CHECK(trial.sites[e.from] == at.site && trial.sites[e.to] == step.to.site);
      CHECK(e.departure == at.heading && e.arrival == step.to.heading);
      for (const auto& seg : e.motion.segments) cmds.push_back(seg.primitive);
    } else {
      CHECK(step.to.site == at.site && step.to.gear == at.gear);
      const auto diff = (8 + step.to.heading - at.heading) % 8;
      CHECK(diff == 1 || diff == 7);
      cmds.push_back(pivot(diff == 1 ? kPi/4 : -kPi/4));
    }
    const auto from = t.ref.graph.hubs().at(at.site).pose(at.heading);
    const auto to = t.ref.graph.hubs().at(step.to.site).pose(step.to.heading);
    const auto checked = evaluate_motion(t.world, car, from, cmds, at.gear, t.cfg, to);
    CHECK(checked.ok() && checked.gear_out == step.to.gear && near(checked.cost.total(),step.cost));
    if (t.policy.no_shift_sites.count(at.site)) CHECK(checked.cost.switches == 0);
    sum += checked.cost.total();
    at = step.to;
  }
  CHECK(same(at,path.to) && near(sum,path.after));
}

void record(const char* name, const Fixture& t, const PruneResult& result,
            const PruneDecision& d) {
  const auto& v = result.view;
  const auto final = prune_oracle::compare(t.ref, v, t.policy.no_shift_sites);
  CHECK(!final.lost && final.max_ratio <= t.policy.stretch + 1e-10);
  CHECK(v.version == t.ref.version);
  CHECK(near(result.hub_compression, 1.-double(v.sites.size())/t.ref.sites.size()));
  CHECK(near(result.edge_compression, 1.-double(v.edges.size())/t.ref.edges.size()));
  if (result.accepted) {
    CHECK(result.accepted->pairs == final.pairs && result.accepted->lost == final.lost);
    CHECK(near(result.accepted->cumulative_ratio, final.max_ratio));
  }
  std::cout << name << ',' << prune_reason(d.reason) << ',' << d.expanded << ','
            << d.alternatives.size() << ',';
  if (d.trial) std::cout << d.trial->pairs << ',' << d.trial->lost << ',' << d.trial->local_ratio
                         << ',' << d.trial->cumulative_ratio;
  else std::cout << "na,na,na,na";
  std::cout << ',' << t.ref.sites.size() << ',' << v.sites.size() << ',' << result.hub_compression
            << ',' << t.ref.edges.size() << ',' << v.edges.size() << ',' << result.edge_compression
            << ',' << final.pairs << ',' << final.lost << ',' << final.max_ratio << ',';
  // Example certificate for the first legal boundary state of the trial.
  if (d.alternatives.empty()) std::cout << "na";
  else if (!std::isfinite(d.alternatives[0].after)) std::cout << "unreachable";
  else {
    for (const auto& step : d.alternatives[0].steps) {
      if (step.edge) std::cout << 'E' << *step.edge;
      else std::cout << 'T' << step.from.heading << '-' << step.to.heading;
    }
  }
  std::cout << '\n';
}

PruneResult exercise(const char* name, const Fixture& t, std::vector<ObjectId> proposals,
                     std::vector<Reason> reasons) {
  auto result = prune_history(t.ref, t.policy, proposals);
  auto current = t.ref;
  CHECK(result.decisions.size() == reasons.size());
  for (std::size_t i = 0; i < reasons.size(); ++i) {
    const auto& d = result.decisions[i];
    CHECK(d.reason == reasons[i] && d.candidate == proposals[i]);
    if (!d.trial) {
      CHECK(d.alternatives.empty() && d.reason != Reason::Removed);
      continue;
    }
    auto trial = drop(current, proposals[i]);
    const auto cumulative = prune_oracle::compare(t.ref, trial, t.policy.no_shift_sites);
    const auto local = prune_oracle::compare(current, trial, t.policy.no_shift_sites);
    CHECK(cumulative.pairs == d.trial->pairs && cumulative.lost == d.trial->lost);
    CHECK(near(cumulative.max_ratio, d.trial->cumulative_ratio));
    CHECK(near(local.max_ratio, d.trial->local_ratio));
    CHECK(!d.alternatives.empty());
    for (const auto& path : d.alternatives) witness(t, trial, path);
    if (d.reason == Reason::Removed) current = std::move(trial);
  }
  CHECK(current.edges == result.view.edges && current.sites == result.view.sites);
  record(name, t, result, result.decisions.back());
  return result;
}

void controls() {
  Fixture t;
  t.elbow();
  const auto bypass = exercise("equal_elbow", t, {edge}, {Reason::Removed});
  for (const auto& path : bypass.decisions.at(0).alternatives) {
    CHECK(path.steps.size() == 4 && path.steps.front().edge == 1 && path.steps.back().edge == 2);
    CHECK(!path.steps[1].edge && !path.steps[2].edge && near(path.before, path.after));
  }
  const auto node = exercise("equal_site", t, {middle}, {Reason::Removed});
  CHECK(node.view.sites == std::vector<std::size_t>({0,2}) && node.view.edges.at(0) == 0);
  CHECK(node.view.graph.outgoing(0).at(0) == 0 && node.view.graph.edges()[0].to == 1);
  exercise("stub", t, {{ObjectKind::Site,0}}, {Reason::NoPassage});
  t.policy.max_expansions = 13;
  const auto budget = exercise("timeout", t, {edge}, {Reason::Timeout});
  CHECK(!budget.decisions[0].trial && budget.decisions[0].expanded == 13);
  t.policy.max_expansions = 500000;
  t.policy.history.erase(2);
  exercise("outside", t, {edge}, {Reason::OutsideHistory});
  t.policy.history.insert(2);
  t.policy.retreat_edges.insert(1);
  exercise("retreat_edge", t, {{ObjectKind::Edge,1}}, {Reason::Retreat});
  exercise("retreat_site", t, {middle}, {Reason::Retreat});
  t.policy.retreat_edges.clear();
  t.ref.frontiers.insert(1);
  exercise("frontier", t, {middle}, {Reason::Frontier});
  Fixture portal, bay;
  portal.elbow({SeedRole::Portal});
  bay.elbow({SeedRole::Turnaround});
  exercise("portal", portal, {middle}, {Reason::Portal});
  exercise("turnaround", bay, {middle}, {Reason::Turnaround});

  Fixture one_way;
  one_way.node(25,50);
  one_way.node(75,50);
  one_way.road(0,1,{f(10)});
  one_way.road(1,0,{r(10)});
  const auto lost = exercise("reverse_only", one_way, {edge}, {Reason::LostPair});
  CHECK(lost.decisions.at(0).trial->lost > 0);

  // The detour starts by backing up .2 m and then requires a forward
  // transition. Both turns and gear costs count even when the price is low.
  Fixture shift;
  shift.node(25,50);
  shift.node(24,50);
  shift.node(75,50);
  shift.road(0,2,{f(10)});
  shift.road(0,1,{r(.2)});
  shift.road(1,2,{f(10.2)});
  shift.policy.no_shift_sites.insert(1);
  exercise("forbidden_shift", shift, {edge}, {Reason::LostPair});
  shift.policy.no_shift_sites.clear();
  const auto ok = exercise("allowed_shift", shift, {edge}, {Reason::Removed});
  CHECK(near(ok.accepted->cumulative_ratio,1.26));

  // Same end pose alone is insufficient: arriving in reverse loses
  // a reachable exact forward state even with an arbitrarily large bound.
  Fixture gear;
  gear.node(25,50);
  gear.node(75,50);
  gear.road(0,1,{f(10)});
  gear.road(0,1,{pivot(kPi),r(10),pivot(-kPi)});
  gear.policy.stretch = 100;
  exercise("exit_gear", gear, {edge}, {Reason::LostPair});
}

void cumulative() {
  Fixture t;
  t.node(25,50);
  t.node(75,50);
  // Three independently swept parallel roads costing 10, 12 and 14.
  t.road(0,1,{f(10)});
  t.road(0,1,{pivot(1),pivot(-1),f(10)});
  t.road(0,1,{pivot(2),pivot(-2),f(10)});
  const ObjectId second{ObjectKind::Edge,1};
  const auto once = exercise("first", t, {edge}, {Reason::Removed});
  CHECK(near(once.accepted->cumulative_ratio,1.2));
  const auto twice = exercise("second", t, {edge,second}, {Reason::Removed,Reason::CumulativeStretch});
  const auto& trial = *twice.decisions[1].trial;
  CHECK(near(trial.local_ratio,14./12) && near(trial.cumulative_ratio,1.4));
  CHECK(twice.view.edges == once.view.edges && twice.view.edges.size() == 2);
  const auto automatic = prune_history(t.ref,t.policy);
  CHECK(automatic.view.edges == std::vector<std::size_t>{0});
  CHECK(automatic.decisions.size() == 5 && automatic.decisions.front().candidate.id == 2);
  CHECK(automatic.decisions[1].reason == Reason::Removed);
  record("automatic_second_removal", t, automatic, automatic.decisions[1]);

  Fixture limit;
  limit.node(25,50);
  limit.node(75,50);
  limit.road(0,1,{f(10)});
  limit.road(0,1,{pivot(1.5),pivot(-1.5),f(10)});
  const auto equal = exercise("boundary", limit, {edge}, {Reason::Removed});
  CHECK(near(equal.accepted->cumulative_ratio,1.3));
  limit.policy.stretch = 1.29;
  exercise("too_long", limit, {edge}, {Reason::LocalStretch});
}
}  // namespace

int main() {
  try {
    std::cout << std::fixed << std::setprecision(9)
              << "case,reason,expanded,alternatives,trial_pairs,trial_lost,local_ratio,cumulative_ratio,"
                 "hubs_before,hubs_after,hub_compression,edges_before,edges_after,edge_compression,"
                 "retained_pairs,lost,max_ratio,example_path\n";
    controls();
    cumulative();
    check_prune_recovery();
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
