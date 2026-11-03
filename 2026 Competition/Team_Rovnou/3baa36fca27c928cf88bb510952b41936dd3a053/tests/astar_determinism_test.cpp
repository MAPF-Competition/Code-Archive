// Determinism / data-race guard for the dp_fork guide-path A*
// (DPFork::astar in src/dp_fork/search.cpp).
//
// ROOT CAUSE this test pins: the open-list comparator cmp_less_of
// (default_planner/search_node.h:111-134) falls to `return rand() % 2;`
// whenever two open nodes tie on ALL of (op_flow+all_vertex_flow+f), f, g AND
// tie_breaker. The base tie_breaker is BINARY (0.0 straight / 0.1 turn), so on
// open maps 4-way ties are constant -> rand() decides the heap order. That
// makes the search (a) non-deterministic across runs and (b) a DATA RACE when
// parallel_guide.h drives astar on multiple threads (concurrent calls to the
// process-global rand() are UB).
//
// THE FIX (src/dp_fork/search.cpp): add a tiny deterministic per-destination-
// cell jitter -- splitmix64 hash of the cell id, scaled into [0, 0.05),
// strictly below the 0.1 straight-vs-turn gap -- to tie_breaker. Every distinct
// cell then gets a distinct tie_breaker, so cmp_less_of NEVER reaches rand().
//
// WHY this test asserts at the COMPARATOR level (not just on the emitted path):
// on a fully-open grid the A* parent-pointer reconstruction collapses the many
// equal-cost shortest paths to ONE byte sequence regardless of internal heap
// reordering, so a path-equality check across rand() seeds is NOT sensitive
// enough to observe the bug (verified empirically: 1 distinct path over 200
// rand-stream positions, pre- AND post-fix). The determinism guarantee is
// directly observable where it lives -- in cmp_less_of -- so that is where we
// pin it, exactly as the prompt's fallback design specifies:
//   * BINARY tie_breakers (the pre-fix scheme) -> cmp_less_of returns a
//     rand()-DEPENDENT (mixed) boolean as the rand stream advances == the bug.
//   * DISTINCT JITTERED tie_breakers (the post-fix scheme, produced by
//     det_cell_jitter) -> cmp_less_of is CONSTANT across the whole rand stream
//     == rand() is unreachable == deterministic == the parallel race is gone.
// An integration smoke also runs the real DPFork::astar and confirms it yields
// a valid, reproducible shortest path.
//
// Compiled by `make test-standalone` together with src/dp_fork/search.cpp and
// default_planner/utils.cpp (get_d / manhattanDistance / getNeighborLocs /
// is_large_map). The empty HeuristicTable forces the Manhattan branch on this
// small map, so heuristics.cpp / DistOracle are never touched.

#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <set>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/search.h"
#include "../src/dp_fork/orient_h.h"
#include "search_node.h"  // DefaultPlanner::cmp_less_of, s_node

// heuristics.cpp is not linked here. astar only calls get_heuristic when the
// HeuristicTable is non-empty; we always pass an empty table (small map ->
// Manhattan branch), so this stand-in is never invoked -- it exists only to
// satisfy the linker (same declaration as default_planner/heuristics.h).
namespace DefaultPlanner {
int get_heuristic(HeuristicTable& /*ht*/, SharedEnvironment* /*env*/,
                  int /*source*/, Neighbors* /*ns*/) {
    assert(false && "get_heuristic must not be called on an empty table");
    return 0;
}
}  // namespace DefaultPlanner

using DefaultPlanner::Neighbors;
using DefaultPlanner::HeuristicTable;
using DefaultPlanner::Int4;
using DefaultPlanner::MemoryPool;
using DefaultPlanner::Traj;
using DefaultPlanner::s_node;
using DefaultPlanner::cmp_less_of;

// Independent re-derivation of the file-local search.cpp helper, so this test
// asserts the exact formula's contract (pure fn of cell id, range [0,0.05),
// distinct cells -> distinct jitter) AND drives the comparator with the same
// values search.cpp now produces.
static double det_cell_jitter_ref(int cell) {
    uint64_t z = (uint64_t)(uint32_t)cell + 0x9e3779b97f4a7c15ULL;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    z = z ^ (z >> 31);
    return 0.05 * ((double)(z & 0xffffffffULL) / 4294967296.0);
}

// Replicate the production global_neighbors construction (heuristics.cpp:
// init_neighbor) so getNeighborLocs / get_d see the same adjacency order.
static Neighbors build_neighbors(const SharedEnvironment& env) {
    Neighbors ns;
    ns.resize(env.rows * env.cols);
    for (int row = 0; row < env.rows; ++row) {
        for (int col = 0; col < env.cols; ++col) {
            int loc = row * env.cols + col;
            if (env.map[loc] != 0) continue;
            if (row > 0 && env.map[loc - env.cols] == 0)
                ns[loc].push_back(loc - env.cols);
            if (row < env.rows - 1 && env.map[loc + env.cols] == 0)
                ns[loc].push_back(loc + env.cols);
            if (col > 0 && env.map[loc - 1] == 0)
                ns[loc].push_back(loc - 1);
            if (col < env.cols - 1 && env.map[loc + 1] == 0)
                ns[loc].push_back(loc + 1);
        }
    }
    return ns;
}

static Traj run_astar_once(SharedEnvironment& env, Neighbors& ns, int start,
                           int goal, unsigned int seed,
                           int start_orientation = 0) {
    std::srand(seed);
    std::vector<Int4> flow(env.map.size());  // all zero -> no flow bias
    for (auto& f : flow) { f.d[0] = f.d[1] = f.d[2] = f.d[3] = 0; }
    HeuristicTable ht;  // empty -> Manhattan branch
    MemoryPool mem(static_cast<int>(env.map.size()));
    Traj traj;
    DPFork::astar(&env, flow, ht, traj, mem, start, goal, &ns, nullptr,
                  nullptr, -1, start_orientation);
    return traj;
}

static std::pair<int, int> path_cost(const Traj& path, int orientation,
                                     int cols) {
    int forward = 0;
    int rotations = 0;
    for (std::size_t i = 1; i < path.size(); ++i) {
        const int diff = path[i] - path[i - 1];
        int direction = -1;
        if (diff == 1) direction = 0;
        if (diff == cols) direction = 1;
        if (diff == -1) direction = 2;
        if (diff == -cols) direction = 3;
        assert(direction >= 0);
        const int clockwise = (direction - orientation + 4) & 3;
        rotations += std::min(clockwise, 4 - clockwise);
        orientation = direction;
        ++forward;
    }
    return {forward, rotations};
}

static void test_oriented_astar_minimizes_executable_actions() {
    SharedEnvironment env;
    env.rows = 8;
    env.cols = 8;
    env.map.assign(64, 0);
    const std::vector<const char*> rows = {
        ".#.....#", "....#...", ".#.##...", "..#.#...",
        "#...##..", "##...#..", "...#....", "#.#.#...",
    };
    for (int row = 0; row < env.rows; ++row) {
        for (int col = 0; col < env.cols; ++col) {
            env.map[row * env.cols + col] = rows[row][col] == '#';
        }
    }
    Neighbors ns = build_neighbors(env);
    DPFork::OrientH::init(&env, 64);
    const Traj path = run_astar_once(
        env, ns, /*start=*/0, /*goal=*/63, /*seed=*/1,
        /*start_orientation=*/0);
    const auto cost = path_cost(path, 0, env.cols);

    assert(path.front() == 0 && path.back() == 63);
    assert(cost.first == 16);
    assert(cost.second == 6);
    assert(cost.first + cost.second == 22);
}

// Build an s_node that is tied with every other on op_flow, all_vertex_flow, f
// and g -- so cmp_less_of decides on tie_breaker (and, if those also tie, on
// rand()). cell/tb set the destination cell and tie_breaker under test.
static s_node tied_node(int cell, double tb) {
    s_node n(cell, /*g=*/3, /*h=*/4, /*op_flow=*/0, /*depth=*/3);
    n.set_all_flow(/*op_flow=*/0, /*all_vertex_flow=*/0);
    n.tie_breaker = tb;
    return n;
}

// Count how many of `iters` cmp_less_of(a,b) evaluations come out true as the
// global rand() stream advances. all-true or all-false == deterministic;
// anything in between == cmp_less_of reached rand() == non-deterministic.
static int count_true_over_rand_stream(const s_node& a, const s_node& b,
                                       int iters, unsigned int seed) {
    cmp_less_of cmp;
    std::srand(seed);
    int trues = 0;
    for (int i = 0; i < iters; ++i) {
        if (cmp(a, b)) ++trues;
    }
    return trues;
}

int main() {
    if (DPFork::OrientH::enabled()) {
        test_oriented_astar_minimizes_executable_actions();
        std::cout << "astar_determinism: OK (oriented guide actions)\n";
        return 0;
    }
    // --- (1) det_cell_jitter contract: range + per-cell distinctness ---
    std::set<double> seen;
    for (int c = 0; c < 144; ++c) {
        double j = det_cell_jitter_ref(c);
        assert(j >= 0.0 && j < 0.05 && "jitter must stay below the 0.1 gap");
        assert(seen.insert(j).second && "distinct cells must get distinct jitter");
    }
    assert(det_cell_jitter_ref(42) == det_cell_jitter_ref(42));  // purity

    const int kIters = 10000;

    // --- (2a) PRE-FIX scheme is rand-dependent (documents the bug) ---
    // Two fully-tied nodes with the BINARY tie_breaker (both 0.0): cmp_less_of
    // must fall through to rand()%2, so over the rand stream we see BOTH
    // outcomes. This is exactly the non-determinism + data race the fix removes.
    {
        s_node a = tied_node(/*cell=*/5, /*tb=*/0.0);
        s_node b = tied_node(/*cell=*/7, /*tb=*/0.0);
        int trues = count_true_over_rand_stream(a, b, kIters, 1u);
        assert(trues > 0 && trues < kIters &&
               "BINARY tie_breakers MUST be rand-dependent (proves rand() is reached)");
    }

    // --- (2b) POST-FIX scheme (det_cell_jitter) is deterministic ---
    // The same two cells, now with tie_breaker = 0.0 + det_cell_jitter(cell):
    // distinct -> cmp_less_of decides on tie_breaker and NEVER reaches rand().
    // Over the whole rand stream the result is CONSTANT => deterministic =>
    // the parallel astar race is removed.
    {
        s_node a = tied_node(/*cell=*/5, /*tb=*/0.0 + det_cell_jitter_ref(5));
        s_node b = tied_node(/*cell=*/7, /*tb=*/0.0 + det_cell_jitter_ref(7));
        int trues1 = count_true_over_rand_stream(a, b, kIters, 1u);
        int trues2 = count_true_over_rand_stream(a, b, kIters, 987654u);
        assert((trues1 == 0 || trues1 == kIters) &&
               "JITTERED tie_breakers MUST be deterministic (rand never reached)");
        assert(trues1 == trues2 &&
               "JITTERED comparison MUST be invariant to the rand() seed");
        // Direction sanity: cmp_less_of orders strictly by the (distinct)
        // tie_breaker -- the node with the smaller jitter sorts first.
        const bool a_smaller = det_cell_jitter_ref(5) < det_cell_jitter_ref(7);
        assert(trues1 == (a_smaller ? kIters : 0) &&
               "smaller-tie_breaker node must sort first, every time");
    }

    // Same guarantee with the straight-vs-turn base preserved: a turn node
    // (base 0.1) must still lose to a straight node (base 0.0) -- the jitter
    // (< 0.05) can never cross the 0.1 gap -- and the result stays rand-free.
    {
        s_node straight = tied_node(/*cell=*/5, /*tb=*/0.0 + det_cell_jitter_ref(5));
        s_node turn     = tied_node(/*cell=*/7, /*tb=*/0.1 + det_cell_jitter_ref(7));
        int trues = count_true_over_rand_stream(straight, turn, kIters, 1u);
        assert(trues == kIters &&
               "straight (base 0.0) must always sort before turn (base 0.1)");
    }

    // --- (3) Integration smoke: the real astar runs and is reproducible ---
    SharedEnvironment env;
    env.rows = 12;
    env.cols = 12;
    env.map.assign(12 * 12, 0);  // fully open: many equal-cost shortest paths
    Neighbors ns = build_neighbors(env);

    const int start = 0;            // top-left corner
    const int goal = 12 * 12 - 1;   // bottom-right corner (Manhattan = 22)

    Traj path_a = run_astar_once(env, ns, start, goal, 1u);
    Traj path_b = run_astar_once(env, ns, start, goal, 987654u);
    Traj path_c = run_astar_once(env, ns, start, goal, 424242u);

    assert(!path_a.empty() && path_a.front() == start && path_a.back() == goal);
    assert(path_a.size() == 23 && "expected a manhattan-optimal 12x12 corner path");
    assert(path_a == path_b && path_a == path_c &&
           "real astar path must be invariant across rand() seeds");

    std::cout << "astar_determinism: OK "
                 "(cmp_less_of rand-free with jitter; path reproducible, len="
              << path_a.size() << ")\n";
    return 0;
}
