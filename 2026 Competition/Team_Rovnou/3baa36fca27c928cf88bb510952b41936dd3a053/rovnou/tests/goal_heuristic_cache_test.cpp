// rovnou fast-layer test: GoalHeuristic distance-field cache accounting and the
// LRU byte budget.
//
// WHY: the cache materialises ONE full-map int32 field per distinct goal. On
// orz900d that is 978,096 cells * 4 B = 3.73 MiB per goal, and a measured 5571
// distinct goals after only 800 ticks => ~20 GB peak RSS, which OOM-kills the
// run. Eval simulates 5000 ticks, so the cache must be bounded. Bounding it
// must not change any distance it reports -- eviction may only cost a recompute.
#include <cassert>
#include <cstdint>
#include <vector>

#include "../core/grid.h"
#include "../fast/goal_heuristic.h"

using namespace rovnou;

namespace {

Grid open_grid() {
    Grid g;
    assert(Grid::parse(
        "type octile\nheight 4\nwidth 4\nmap\n....\n....\n....\n....\n", g));
    return g;
}

// One cached field costs cells * sizeof(int32).
std::size_t field_bytes(const Grid& g) {
    return static_cast<std::size_t>(g.cells()) * sizeof(std::int32_t);
}

void unlimited_budget_never_evicts() {
    const Grid g = open_grid();
    GoalHeuristic h(g);
    h.set_cache_budget_bytes(0);  // 0 == unlimited (default)
    for (int c = 0; c < g.cells(); ++c) (void)h.distance(g.at(0, 0), c);
    const GoalHeuristic::CacheStats s = h.cache_stats();
    assert(s.evict == 0);
    assert(s.entries == static_cast<std::size_t>(g.cells()));
    assert(s.bytes == s.entries * field_bytes(g));
}

void hit_and_miss_are_counted() {
    const Grid g = open_grid();
    GoalHeuristic h(g);
    const Cell goal = g.at(3, 3);
    (void)h.distance(g.at(0, 0), goal);  // miss (builds the field)
    (void)h.distance(g.at(1, 1), goal);  // hit
    (void)h.distance(g.at(2, 2), goal);  // hit
    const GoalHeuristic::CacheStats s = h.cache_stats();
    assert(s.miss == 1);
    assert(s.hit == 2);
    assert(s.entries == 1);
}

// A budget that fits only two fields must evict, and must never grow past it.
void budget_bounds_entries_and_evicts_lru() {
    const Grid g = open_grid();
    GoalHeuristic h(g);
    h.set_cache_budget_bytes(2 * field_bytes(g));
    const Cell a = g.at(0, 0), b = g.at(0, 3), c = g.at(3, 0);
    (void)h.distance(a, a);
    (void)h.distance(a, b);
    assert(h.cache_stats().entries == 2);
    assert(h.cache_stats().evict == 0);
    (void)h.distance(a, c);  // third distinct goal -> evicts LRU (goal a)
    const GoalHeuristic::CacheStats s = h.cache_stats();
    assert(s.entries == 2);
    assert(s.evict == 1);
    assert(s.bytes <= 2 * field_bytes(g));
}

// The load-bearing invariant: a bounded cache reports the SAME distances as an
// unbounded one. Eviction may only cost a recompute, never a wrong answer.
void eviction_never_changes_a_distance() {
    const Grid g = open_grid();
    GoalHeuristic unbounded(g);
    GoalHeuristic bounded(g);
    bounded.set_cache_budget_bytes(field_bytes(g));  // room for exactly one
    // Interleave goals so the bounded cache thrashes on every query.
    for (int round = 0; round < 3; ++round) {
        for (int goal = 0; goal < g.cells(); ++goal) {
            for (int cell = 0; cell < g.cells(); ++cell) {
                assert(bounded.distance(cell, goal) ==
                       unbounded.distance(cell, goal));
            }
        }
    }
    assert(bounded.cache_stats().entries == 1);
    assert(bounded.cache_stats().evict > 0);
}

// An unreachable/invalid goal must not burn a full field (it used to allocate
// grid.cells() int32 before validating the goal).
void invalid_goal_costs_no_field() {
    Grid g;
    assert(Grid::parse(
        "type octile\nheight 3\nwidth 3\nmap\n...\n.@.\n...\n", g));
    GoalHeuristic h(g);
    const Cell wall = g.at(1, 1);
    assert(h.distance(g.at(0, 0), wall) == GoalHeuristic::kUnreach);
    assert(h.distance(g.at(0, 0), -1) == GoalHeuristic::kUnreach);
    // The wall goal is remembered (so it is not rebuilt) but holds no field.
    assert(h.cache_stats().bytes == 0);
}

// A walkable goal in a disconnected component is reachable-from-nowhere, but a
// field IS needed to say so; it must still be bounded and correct.
void disconnected_goal_reports_unreach() {
    Grid g;
    assert(Grid::parse(
        "type octile\nheight 3\nwidth 3\nmap\n..@\n.@.\n@..\n", g));
    GoalHeuristic h(g);
    // (2,2) is fenced off from (0,0) by the diagonal of walls (4-connected).
    assert(h.distance(g.at(0, 0), g.at(2, 2)) == GoalHeuristic::kUnreach);
    assert(h.distance(g.at(2, 2), g.at(2, 2)) == 0);
}

}  // namespace

int main() {
    unlimited_budget_never_evicts();
    hit_and_miss_are_counted();
    budget_bounds_entries_and_evicts_lru();
    eviction_never_changes_a_distance();
    invalid_goal_costs_no_field();
    disconnected_goal_reports_unreach();
    return 0;
}
