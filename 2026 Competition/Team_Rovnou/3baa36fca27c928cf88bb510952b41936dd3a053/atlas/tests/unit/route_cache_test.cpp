// R2 unit test -- persistent oriented route cache (defect D2; recovery §4.6
// "Bounded route supply"). Framework-FREE: compiles with -I<atlas> only. No
// ../inc, no boost, no ../src -- Atlas-owned fixtures throughout.
//
// It pins the D2 cache CONTRACT (not the A* internals):
//   * a MISS then a HIT for the same key returns the SAME cost and bumps the hit
//     counter; the compute callback runs exactly once per miss (== per recompute);
//   * distinct keys (differing in cell, orientation, OR goal) miss independently;
//   * explicit invalidation (by key, by goal, all) drops the entry and forces a
//     recompute (a fresh miss) on the next query;
//   * the hit / miss / invalidation counters are EXACT and monotone;
//   * inspection (peek / contains / size) has NO counter side effects;
//   * an identical query sequence is DETERMINISTIC: identical hit/miss/invalidation
//     counts and identical returned costs across two fresh caches;
//   * integration sanity: memoizing a real OrientedAStar query returns a cost
//     byte-identical to a direct search, and the second query is a hit.
#include <cstdio>
#include <optional>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "geom/box_motion.h"
#include "map/map_view.h"
#include "map/oriented_topology.h"
#include "route/oriented_astar.h"
#include "route/route.h"
#include "route/route_cache.h"

namespace {

using atlas::Act;
using atlas::OrientedAStar;
using atlas::OrientedTopology;
using atlas::RobotState;
using atlas::Route;
using atlas::RouteCache;
using atlas::RouteKey;
using atlas::RouteRequest;
using atlas::RouteResult;
using atlas::RouteStatus;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "route_cache: FAIL: %s\n", what);
    }
}

// A synthetic route with an explicit cost -- lets us pin the cache contract
// without depending on the search. committed is nullopt and the suffix is empty;
// the cache is agnostic to the route's internals, it stores it verbatim.
Route make_route(int start_cell, int ori, int goal, long long cost) {
    return Route(start_cell, ori, goal, cost, std::nullopt,
                 std::vector<atlas::RouteAction>{});
}

// ---- primitive find / insert: miss, then hit with the SAME cost --------------

void primitive_miss_then_hit() {
    RouteCache cache;
    const RouteKey k{0, atlas::kEast, 4};

    check(cache.find(k) == nullptr, "primitive: cold key is a miss (nullptr)");
    check(cache.miss_count() == 1, "primitive: one miss counted");
    check(cache.hit_count() == 0, "primitive: no hit yet");

    cache.insert(k, make_route(0, atlas::kEast, 4, 42));
    check(cache.size() == 1, "primitive: one entry after insert");

    const Route* hit = cache.find(k);
    check(hit != nullptr, "primitive: warm key is a hit");
    check(hit != nullptr && hit->action_tick_cost() == 42,
          "primitive: hit returns the SAME cost that was inserted");
    check(cache.hit_count() == 1, "primitive: one hit counted");
    check(cache.miss_count() == 1, "primitive: miss count unchanged by the hit");
    check(cache.invalidation_count() == 0, "primitive: no invalidations");
}

// ---- get_or_compute: compute runs exactly once per miss ----------------------

void compute_through_miss_then_hit() {
    RouteCache cache;
    const RouteKey k{2, atlas::kNorth, 7};
    int compute_calls = 0;

    const Route& r1 = cache.get_or_compute(k, [&] {
        ++compute_calls;
        return make_route(2, atlas::kNorth, 7, 99);
    });
    check(compute_calls == 1, "compute: first query computes once (miss)");
    check(r1.action_tick_cost() == 99, "compute: miss returns the computed cost");
    check(cache.miss_count() == 1 && cache.hit_count() == 0,
          "compute: one miss, no hit after the first query");

    const Route& r2 = cache.get_or_compute(k, [&] {
        ++compute_calls;
        return make_route(2, atlas::kNorth, 7, 12345);  // must NOT be used
    });
    check(compute_calls == 1, "compute: second query does NOT recompute (hit)");
    check(r2.action_tick_cost() == 99,
          "compute: hit returns the ORIGINAL cost, not a fresh compute");
    check(cache.hit_count() == 1 && cache.miss_count() == 1,
          "compute: exactly one hit and one miss");
}

// ---- distinct keys miss independently ----------------------------------------

void distinct_keys_miss_independently() {
    RouteCache cache;
    int compute_calls = 0;
    auto compute = [&](int c, int o, int g) {
        return [&, c, o, g] {
            ++compute_calls;
            return make_route(c, o, g, static_cast<long long>(c) * 100 + o * 10 + g);
        };
    };

    // Three keys that each differ from the base in exactly ONE field.
    const RouteKey base{1, atlas::kEast, 5};
    const RouteKey by_cell{2, atlas::kEast, 5};   // differs in cell
    const RouteKey by_ori{1, atlas::kWest, 5};    // differs in orientation
    const RouteKey by_goal{1, atlas::kEast, 6};   // differs in goal

    check(!(base == by_cell), "distinct: keys differing in cell are unequal");
    check(!(base == by_ori), "distinct: keys differing in orientation are unequal");
    check(!(base == by_goal), "distinct: keys differing in goal are unequal");

    cache.get_or_compute(base, compute(1, atlas::kEast, 5));
    cache.get_or_compute(by_cell, compute(2, atlas::kEast, 5));
    cache.get_or_compute(by_ori, compute(1, atlas::kWest, 5));
    cache.get_or_compute(by_goal, compute(1, atlas::kEast, 6));

    check(compute_calls == 4, "distinct: four independent misses each computed");
    check(cache.miss_count() == 4, "distinct: four misses counted");
    check(cache.hit_count() == 0, "distinct: no hits across distinct keys");
    check(cache.size() == 4, "distinct: four entries cached");

    // Re-querying each is now a hit (no further compute).
    cache.get_or_compute(base, compute(1, atlas::kEast, 5));
    cache.get_or_compute(by_cell, compute(2, atlas::kEast, 5));
    cache.get_or_compute(by_ori, compute(1, atlas::kWest, 5));
    cache.get_or_compute(by_goal, compute(1, atlas::kEast, 6));
    check(compute_calls == 4, "distinct: re-query recomputes nothing");
    check(cache.hit_count() == 4, "distinct: four hits on re-query");
}

// ---- invalidation forces a recompute (miss) on the next query ----------------

void invalidation_forces_recompute() {
    RouteCache cache;
    const RouteKey k{3, atlas::kSouth, 8};
    int compute_calls = 0;
    auto compute = [&] {
        ++compute_calls;
        return make_route(3, atlas::kSouth, 8, 55);
    };

    cache.get_or_compute(k, compute);  // miss #1
    cache.get_or_compute(k, compute);  // hit #1
    check(compute_calls == 1 && cache.hit_count() == 1 && cache.miss_count() == 1,
          "invalidate: warmed with one miss + one hit");

    check(cache.invalidate(k), "invalidate: present key invalidation returns true");
    check(cache.invalidation_count() == 1, "invalidate: one invalidation counted");
    check(cache.size() == 0, "invalidate: entry removed");

    cache.get_or_compute(k, compute);  // miss #2 -- forced recompute
    check(compute_calls == 2, "invalidate: next query recomputes after invalidation");
    check(cache.miss_count() == 2, "invalidate: a second miss is counted");

    // Invalidating an absent key is a no-op: false, no counter change.
    const RouteKey absent{9, atlas::kEast, 0};
    check(!cache.invalidate(absent), "invalidate: absent key returns false");
    check(cache.invalidation_count() == 1,
          "invalidate: absent-key invalidation does not bump the counter");
}

// ---- invalidate by goal, and invalidate all ----------------------------------

void invalidate_goal_and_all() {
    RouteCache cache;
    // Two entries share goal 5; one entry targets goal 6.
    cache.insert(RouteKey{0, atlas::kEast, 5}, make_route(0, atlas::kEast, 5, 10));
    cache.insert(RouteKey{1, atlas::kWest, 5}, make_route(1, atlas::kWest, 5, 20));
    cache.insert(RouteKey{2, atlas::kNorth, 6}, make_route(2, atlas::kNorth, 6, 30));
    check(cache.size() == 3, "goal: three entries inserted");

    // Invalidate every route whose goal is 5 -> removes exactly two.
    check(cache.invalidate_goal(5) == 2, "goal: two entries removed for goal 5");
    check(cache.invalidation_count() == 2, "goal: two invalidations counted");
    check(cache.size() == 1, "goal: only the goal-6 entry remains");
    check(cache.contains(RouteKey{2, atlas::kNorth, 6}),
          "goal: the goal-6 entry survives goal-5 invalidation");

    // Invalidating a goal with no entries removes nothing and bumps nothing.
    check(cache.invalidate_goal(5) == 0, "goal: re-invalidating goal 5 removes 0");
    check(cache.invalidation_count() == 2, "goal: no extra invalidation counted");

    // invalidate_all clears the remaining entry.
    check(cache.invalidate_all() == 1, "all: one remaining entry cleared");
    check(cache.invalidation_count() == 3, "all: invalidation total is now 3");
    check(cache.size() == 0 && cache.empty(), "all: cache is empty");
    check(cache.invalidate_all() == 0, "all: clearing an empty cache removes 0");
    check(cache.invalidation_count() == 3, "all: empty clear bumps nothing");
}

// ---- inspection has no counter side effects ----------------------------------

void inspection_no_side_effects() {
    RouteCache cache;
    const RouteKey present{4, atlas::kEast, 1};
    const RouteKey absent{5, atlas::kWest, 2};
    cache.insert(present, make_route(4, atlas::kEast, 1, 77));

    for (int i = 0; i < 5; ++i) {
        check(cache.contains(present), "peek: contains(present) is true");
        check(!cache.contains(absent), "peek: contains(absent) is false");
        const Route* p = cache.peek(present);
        check(p != nullptr && p->action_tick_cost() == 77, "peek: peek returns cost");
        check(cache.peek(absent) == nullptr, "peek: peek(absent) is nullptr");
    }
    check(cache.hit_count() == 0, "peek: no hits from inspection");
    check(cache.miss_count() == 0, "peek: no misses from inspection");
    check(cache.invalidation_count() == 0, "peek: no invalidations from inspection");
}

// ---- determinism: identical sequence => identical counts and costs -----------

struct RunResult {
    long long hits;
    long long misses;
    long long invalidations;
    int computes;
    std::vector<long long> costs;  // returned cost in query order
    bool operator==(const RunResult& o) const {
        return hits == o.hits && misses == o.misses &&
               invalidations == o.invalidations && computes == o.computes &&
               costs == o.costs;
    }
};

RunResult run_scripted_sequence() {
    RouteCache cache;
    int computes = 0;
    std::vector<long long> costs;

    const RouteKey a{0, atlas::kEast, 10};
    const RouteKey b{1, atlas::kSouth, 11};
    const RouteKey c{2, atlas::kWest, 10};  // shares goal 10 with a

    auto q = [&](const RouteKey& k, long long cost) {
        const Route& r = cache.get_or_compute(k, [&] {
            ++computes;
            return make_route(k.start_cell, k.start_orientation, k.goal_cell, cost);
        });
        costs.push_back(r.action_tick_cost());
    };

    q(a, 100);            // miss
    q(b, 200);            // miss
    q(a, 999);            // hit (100)
    cache.invalidate(b);  // drop b
    q(b, 201);            // miss (recompute)
    q(c, 300);            // miss
    cache.invalidate_goal(10);  // drops a and c
    q(a, 101);            // miss (recompute)
    q(c, 301);            // miss (recompute)
    q(b, 999);            // hit (201)

    return RunResult{cache.hit_count(), cache.miss_count(),
                     cache.invalidation_count(), computes, costs};
}

void determinism_repeated_sequence() {
    const RunResult r1 = run_scripted_sequence();
    const RunResult r2 = run_scripted_sequence();
    check(r1 == r2, "determinism: identical sequence => identical counts and costs");

    // And the exact expected tally, so an all-equal-but-wrong pass is impossible.
    check(r1.misses == 6, "determinism: exactly six misses in the script");
    check(r1.hits == 2, "determinism: exactly two hits in the script");
    // invalidate(b) drops 1; invalidate_goal(10) drops a and c (goal 10) -> 2. Total 3.
    check(r1.invalidations == 3, "determinism: exactly three entries invalidated");
    check(r1.computes == 6, "determinism: compute ran once per miss (6)");
    const std::vector<long long> expect = {100, 200, 100, 201, 300, 101, 301, 201};
    check(r1.costs == expect, "determinism: returned costs match the script exactly");
}

// ---- integration: cache memoizes a real OrientedAStar query transparently ----

void real_topology_costs() {
    const std::vector<int> map(5, 0);  // 1x5 open corridor, cells 0..4
    const OrientedTopology topo =
        OrientedTopology::build(atlas::MapView::validated(1, 5, map));
    const OrientedAStar planner(topo);
    const int d = 3;

    // Robot at cell 0 facing east; goal cell 4. Four forwards * d = 12.
    const RobotState robot(0, 0, atlas::kEast, Act::NA, 0, d, 0, 0, false, 0);
    const RouteKey key{robot.cell(), robot.orientation(), 4};

    // Ground truth: a direct search.
    const RouteResult direct = planner.find_route(RouteRequest(robot, 4));
    check(direct.status == RouteStatus::Found, "real: direct search finds a route");
    const long long truth = direct.route->action_tick_cost();
    check(truth == 12, "real: direct route cost is 4*FW*d = 12");

    RouteCache cache;
    int searches = 0;
    auto memoize = [&] {
        ++searches;
        const RouteResult res = planner.find_route(RouteRequest(robot, 4));
        return res.route.value();
    };

    const Route& first = cache.get_or_compute(key, memoize);  // miss -> searches
    check(searches == 1, "real: first cache query runs the search once");
    check(first.action_tick_cost() == truth,
          "real: cached cost equals the direct search cost");

    const Route& second = cache.get_or_compute(key, memoize);  // hit -> no search
    check(searches == 1, "real: second cache query does not re-search (hit)");
    check(second.action_tick_cost() == truth, "real: hit returns the same cost");
    check(cache.hit_count() == 1 && cache.miss_count() == 1, "real: one hit, one miss");

    // Invalidate by goal, then the next query re-searches to the identical cost.
    check(cache.invalidate_goal(4) == 1, "real: goal-4 invalidation drops the entry");
    const Route& third = cache.get_or_compute(key, memoize);  // miss -> re-search
    check(searches == 2, "real: post-invalidation query re-searches");
    check(third.action_tick_cost() == truth,
          "real: re-searched cost is byte-identical to the first");
}

}  // namespace

int main() {
    primitive_miss_then_hit();
    compute_through_miss_then_hit();
    distinct_keys_miss_independently();
    invalidation_forces_recompute();
    invalidate_goal_and_all();
    inspection_no_side_effects();
    determinism_repeated_sequence();
    real_topology_costs();

    if (g_fail != 0) {
        std::fprintf(stderr, "route_cache: FAILED (%d of %d checks failed)\n", g_fail,
                     g_checks);
        return 1;
    }
    std::printf("route_cache: OK (%d checks)\n", g_checks);
    return 0;
}
