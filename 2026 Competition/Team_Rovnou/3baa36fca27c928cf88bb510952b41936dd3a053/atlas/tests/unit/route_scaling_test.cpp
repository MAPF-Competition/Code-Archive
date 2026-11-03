// P2 RED -- the ROUTE-SUPPLY SCALING contract (big-map 0-tasks root cause).
// Framework-FREE: stdlib + atlas headers only.
//
// MEASURED DEFECT (real remote runs + a micro-benchmark on the real map sizes):
// OrientedAStar::find_route allocates and value-initialises THREE full-map arrays
// per call (dist LLONG_MAX, parent -1, parent_action NA), sized state_count =
// 4 x free_cells:
//
//   orz  656x1491 : state_count 3.73M -> 48.4 MB per call ; a 6-cell route took
//                   1,735 us with 44 expansions
//   iron 1912x1800: state_count 13.1M -> 170.5 MB per call ; a 6-cell route took
//                   5,812 us with SIX expansions
//
// Six expansions costing 5.8 ms is the whole story: the SEARCH is free, the
// ALLOCATION is fatal. A 1000 ms window fits ~172 such calls while the fleet has
// 2000 robots, so the scheduler exact-routed ~8 candidates per window and the
// planner supplied ~1 route per window (measured: candidates=383 and
// horizon_robots=44 cumulative over 48 cycles). That is why atlas completes ZERO
// tasks on every big map: not a policy problem, a per-call allocation problem.
//
// THE CONTRACT this test pins:
//   1. ONE find_route call on a big map must allocate a BOUNDED amount of memory,
//      independent of the map size (scratch is owned and reused, cleared in
//      O(touched) via a generation stamp -- never O(state_count) per call).
//   2. The SECOND and later calls must allocate essentially nothing (the scratch
//      and the open-list storage are reused).
//   3. Routes must stay BYTE-IDENTICAL to today's: a digest over 1000 exhaustive
//      queries pins every action of every route, so the scaling rewrite cannot
//      silently change a single decision (the determinism contract).
//
// The allocation is observed by REPLACING global operator new/delete in this test
// TU -- production code is not instrumented at all, and the observation is exact
// and deterministic (no timing, no flakiness).
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <new>
#include <vector>

#include "core/action.h"
#include "core/robot_state.h"
#include "map/map_view.h"
#include "map/oriented_topology.h"
#include "route/oriented_astar.h"
#include "route/route.h"
#include "route/route_request.h"

// ---- exact allocation observation (test-only; production is untouched) --------
namespace {
std::size_t g_alloc_bytes = 0;
std::size_t g_alloc_calls = 0;
bool g_counting = false;
}  // namespace

void* operator new(std::size_t n) {
    if (g_counting) {
        g_alloc_bytes += n;
        ++g_alloc_calls;
    }
    void* p = std::malloc(n ? n : 1);
    if (p == nullptr) throw std::bad_alloc();
    return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace {

using atlas::Act;
using atlas::OrientedAStar;
using atlas::OrientedTopology;
using atlas::RobotState;
using atlas::Route;
using atlas::RouteAction;
using atlas::RouteRequest;
using atlas::RouteResult;
using atlas::RouteStatus;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "route_scaling: FAIL: %s\n", what);
    }
}

// A big, game-like map: sparse pillars, one connected component. 400x400 keeps the
// test fast to build while making state_count (~630k) large enough that a per-call
// full-map allocation is unmistakable (>5 MB) against the 256 KB bound below.
OrientedTopology big_topology(int rows, int cols, std::vector<int>& map) {
    map.assign(static_cast<std::size_t>(rows) * cols, 0);
    for (int r = 1; r < rows; r += 3) {
        for (int c = 1; c < cols; c += 7) map[r * cols + c] = 1;
    }
    return OrientedTopology::build(atlas::MapView::validated(rows, cols, map));
}

RobotState robot(int cell, int ori, int d) {
    return RobotState(0, cell, ori, Act::NA, 0, d, 0, 0, false, 0);
}

// FNV-1a over every action of every route: one bit of one route changing changes it.
std::uint64_t mix(std::uint64_t h, std::uint64_t v) {
    for (int b = 0; b < 8; ++b) {
        h ^= (v & 0xffu);
        h *= 1099511628211ull;
        v >>= 8;
    }
    return h;
}

// ---- (1)+(2) a search must not allocate the map, and must reuse its scratch ----
void search_allocation_is_bounded_and_reused() {
    const int rows = 400, cols = 400, d = 3;
    std::vector<int> map;
    const OrientedTopology topo = big_topology(rows, cols, map);
    const OrientedAStar planner(topo);
    std::fprintf(stderr,
                 "route_scaling: map %dx%d free=%d state_count=%d "
                 "(a full-map dist+parent+action alloc would be ~%.1f MB)\n",
                 rows, cols, topo.free_cell_count(), topo.state_count(),
                 topo.state_count() * 13.0 / 1e6);

    // A SHORT route: 6 cells east on an open row. Expansions are a handful, so any
    // large allocation is map-sized scratch, not search work.
    const int start_cell = (rows / 2) * cols + 10;
    const int goal_cell = start_cell + 6;
    check(map[start_cell] == 0 && map[goal_cell] == 0, "fixture cells are free");
    const RouteRequest req(robot(start_cell, atlas::kEast, d), goal_cell);

    // FIRST call: the scratch may be allocated ONCE here, but the bound is on what a
    // caller pays PER CALL in steady state, so measure the first call separately and
    // only require that it not be a per-call map-sized allocation pattern.
    g_alloc_bytes = 0;
    g_alloc_calls = 0;
    g_counting = true;
    const RouteResult first = planner.find_route(req, /*max_expansions=*/0, nullptr);
    g_counting = false;
    const std::size_t first_bytes = g_alloc_bytes;
    check(first.status == RouteStatus::Found, "short route is Found");

    // STEADY STATE: the next 20 calls must each allocate a BOUNDED amount that does
    // NOT scale with the map (the scratch is owned and reused; only the returned
    // Route's small action vector and the open-list growth may allocate).
    std::size_t worst = 0;
    for (int i = 0; i < 20; ++i) {
        const int s = start_cell + i;
        const int g = s + 6;
        if (map[s] || map[g]) continue;
        const RouteRequest r2(robot(s, atlas::kEast, d), g);
        g_alloc_bytes = 0;
        g_alloc_calls = 0;
        g_counting = true;
        const RouteResult res = planner.find_route(r2, /*max_expansions=*/0, nullptr);
        g_counting = false;
        if (g_alloc_bytes > worst) worst = g_alloc_bytes;
        check(res.status == RouteStatus::Found, "steady-state route is Found");
    }
    const double map_mb = topo.state_count() * 13.0 / 1e6;
    std::fprintf(stderr,
                 "route_scaling: first call allocated %.2f MB; worst steady-state "
                 "call allocated %.1f KB (map-sized would be ~%.1f MB)\n",
                 first_bytes / 1e6, worst / 1e3, map_mb);

    // THE CONTRACT: a steady-state search allocates < 256 KB regardless of map size.
    // Today each call allocates ~8 MB here (three full-map arrays) and 170 MB on
    // iron-mini -- 6 expansions for 5.8 ms.
    check(worst < static_cast<std::size_t>(256) * 1024,
          "SCALING: a steady-state search allocates < 256 KB (scratch is reused, "
          "never a per-call full-map allocation)");
    // The FIRST call may size the owned scratch once; it must still be proportional
    // to the map (one scratch), not a multiple of it.
    check(first_bytes < static_cast<std::size_t>(map_mb * 4e6),
          "the first call sizes at most one scratch (no repeated map-sized allocs)");
}

// ---- (3) determinism: every route byte-identical to today's ------------------
// The digest covers 1000 queries over a fixed 60x60 pillar map: for each query the
// status, the cost, and EVERY action of the route are mixed in. The golden below was
// taken from the pre-rewrite implementation; the scaling rewrite must reproduce it
// exactly, or it changed a decision.
void routes_are_byte_identical_to_the_golden() {
    const int rows = 60, cols = 60, d = 3;
    std::vector<int> map;
    const OrientedTopology topo = big_topology(rows, cols, map);
    const OrientedAStar planner(topo);

    std::uint64_t h = 1469598103934665603ull;
    int found = 0, unreachable = 0, at_goal = 0;
    int queries = 0;
    for (int sc = 0; sc < rows * cols && queries < 1000; sc += 7) {
        if (map[sc] != 0) continue;
        for (int ori = 0; ori < 4 && queries < 1000; ++ori) {
            const int gc = (sc * 37 + 511) % (rows * cols);
            if (map[gc] != 0) continue;
            ++queries;
            const RouteRequest req(robot(sc, ori, d), gc);
            const RouteResult r = planner.find_route(req, /*max_expansions=*/0, nullptr);
            h = mix(h, static_cast<std::uint64_t>(static_cast<int>(r.status)) + 1u);
            if (r.status == RouteStatus::Found) ++found;
            if (r.status == RouteStatus::Unreachable) ++unreachable;
            if (r.status == RouteStatus::AlreadyAtGoal) ++at_goal;
            if (r.route.has_value()) {
                h = mix(h, static_cast<std::uint64_t>(r.route->action_tick_cost()));
                h = mix(h, r.route->actions().size());
                for (const RouteAction& a : r.route->actions()) {
                    h = mix(h, static_cast<std::uint64_t>(atlas::to_int(a.action())) + 1u);
                }
            }
        }
    }
    std::fprintf(stderr,
                 "route_scaling: determinism digest over %d queries "
                 "(found=%d unreachable=%d at_goal=%d) = 0x%016llx\n",
                 queries, found, unreachable, at_goal,
                 static_cast<unsigned long long>(h));
    // GOLDEN (pinned from the PRE-REWRITE implementation, measured 2026-07-12 at
    // HEAD f6e7898: 1000 queries, all Found). The scaling rewrite must reproduce it
    // exactly -- a single differing action changes this digest.
    check(h == 0xde228189171e1f1bull,
          "DETERMINISM: every route byte-identical to the pre-rewrite golden");
    check(queries == 1000, "determinism: the full query set ran");
}

}  // namespace

int main() {
    search_allocation_is_bounded_and_reused();
    routes_are_byte_identical_to_the_golden();

    if (g_fail != 0) {
        std::fprintf(stderr, "route_scaling: FAILED (%d of %d checks)\n", g_fail,
                     g_checks);
        return 1;
    }
    std::printf("route_scaling: OK (%d checks)\n", g_checks);
    return 0;
}
