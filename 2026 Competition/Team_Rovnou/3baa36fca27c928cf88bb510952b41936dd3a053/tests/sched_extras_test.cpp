// Unit test for src/dp_fork/sched_extras.h — scheduler-side knob-gated
// scheduler levers from the 2024 Code-Archive audit (the fourth, EVERY-STEP
// STEALING, is pure selection logic in src/reassignment.h and is covered by
// tests/reassignment_test.cpp + the guard greps). ALL default OFF (R3).
//
// Honesty note: the production wiring (GlobalAssign::assign composition,
// plan() dispatch, budget tier, banner) is framework-coupled and is NOT
// re-tested here; it is covered by guard greps in
// tests/runtime_tuning_guard_test.sh. This test pins the PURE layer:
//   1. COST-SHAPE   — shaped_cost() reweighting + the gate/value resolution.
//   2. SCHED-CONG   — 3x3 pickup pressure + cost penalty gate/value resolution.
//   3. NARROW       — static narrow/edge pickup detection + numeric penalty.
//   4. EARLY-FINISH — final-leg candidate gate/value resolution.
//   5. TASK-AGE     — root/UUUU-style age discount gate/value resolution.
//   6. PER-CELL CAP — the CellCap round-local counter + gate.
//   7. MIN-COST FLOW— the anonymous agent->pickup-cell assign() on a small
//                     hand-checked snapshot (Hungarian + auction/greedy +
//                     burst-fallback arms), determinism, and cost-sanity.
//
// Header strategy (the "duck-typed stub env" pattern, like congestion_test):
// sched_extras.h calls DefaultPlanner::get_h(env, src, dst) on a templated
// Env. We suppress the real default_planner/heuristics.h (which would drag in
// the whole framework) by pre-defining its include guard, then supply our own
// DefaultPlanner::get_h over a StubEnv BEFORE including sched_extras.h, so the
// template resolves the qualified call to our overload at instantiation.
//
// Compiled standalone by `make test-standalone` in four arms (the env gates
// cache their read, so every override state needs its own process):
//   /tmp/se_test                                       (all gates unset)
//   LORR_COST_SHAPE=pickupk LORR_COST_K=5 ... shape     (cost-shape on)
//   LORR_SCHED_CONG=on LORR_SCHED_CONG_W=3 ... schedcong
//                                                         (pickup pressure on)
//   LORR_NARROW_PENALTY=100 ... narrow                  (narrow penalty on)
//   LORR_EARLY_FINISH=on LORR_EARLY_FINISH_D=2 ... early (early-finish on)
//   LORR_TASK_AGE=on LORR_TASK_AGE_W=4 ... age          (task-age on)
//   LORR_PERCELL_CAP=1 ... cap                          (per-cell cap on)
//   LORR_MINCOST_FLOW=on ... flow                       (min-cost flow on)

#include <cassert>
#include <cstring>
#include <unordered_map>
#include <unordered_set>
#include <vector>

// ---- Stub framework surface (must precede the sched_extras.h include) -------
// A 4-connected grid with Manhattan distance standing in for get_h. The map is
// open (no walls) so Manhattan == true BFS distance; that keeps the expected
// costs hand-checkable without a real heuristic table.
namespace StubGrid {
inline int g_cols = 0;
inline int manhattan(int a, int b) {
    const int ra = a / g_cols, ca = a % g_cols;
    const int rb = b / g_cols, cb = b % g_cols;
    return (ra > rb ? ra - rb : rb - ra) + (ca > cb ? ca - cb : cb - ca);
}
}  // namespace StubGrid

struct StubTask {
    std::vector<int> locations;
    int t_revealed = 0;
};
struct StubState {
    int location = 0;
};
struct StubEnv {
    int rows = 0;
    int cols = 0;
    int num_of_agents = 0;
    int curr_timestep = 0;
    std::vector<int> map;
    std::unordered_map<int, StubTask> task_pool;
    std::vector<StubState> curr_states;
};

// Suppress the real heuristics.h, then provide the get_h the template calls.
#define heuristics_hpp
namespace DefaultPlanner {
inline int get_h(StubEnv* env, int source, int target) {
    StubGrid::g_cols = env->cols;
    return StubGrid::manhattan(source, target);
}
}  // namespace DefaultPlanner

#include "../src/dp_fork/sched_extras.h"

namespace SE = DPFork::SchedExtras;

using Clock = std::chrono::steady_clock;
static Clock::time_point far_future() {
    return Clock::now() + std::chrono::hours(1);
}

// ============================================================ 1. COST-SHAPE ==
static void test_cost_shape_gate(bool shape_arm) {
    if (shape_arm) {
        // The "shape" arm runs with LORR_COST_SHAPE=pickupk LORR_COST_K=5.
        assert(SE::cost_shape() == SE::CostShape::kPickupK);
        assert(SE::cost_shape_enabled());
        assert(SE::cost_k() == 5);
    } else {
        // Unset: makespan (the unchanged default), and cost_shape reports off.
        assert(SE::cost_shape() == SE::CostShape::kMakespan);
        assert(!SE::cost_shape_enabled());
        assert(SE::cost_k() == 5);  // default K even when shape is makespan
    }
}

// shaped_cost is pure and gate-independent — exercised in every arm.
static void test_shaped_cost_math() {
    const long long pickup = 7, chain = 100;
    // makespan: pickup + chain (the unchanged model).
    assert(SE::shaped_cost(SE::CostShape::kMakespan, 5, pickup, chain) == 107);
    // pickup: only the agent-discriminating leg, chain dropped.
    assert(SE::shaped_cost(SE::CostShape::kPickup, 5, pickup, chain) == 7);
    // pickupk: K*pickup + chain (the NMS peak at K=5).
    assert(SE::shaped_cost(SE::CostShape::kPickupK, 5, pickup, chain) ==
           5 * 7 + 100);
    // K must scale only the pickup leg.
    assert(SE::shaped_cost(SE::CostShape::kPickupK, 3, pickup, chain) ==
           3 * 7 + 100);
    // Zero-distance pickup: pickupk and makespan agree (no pickup term).
    assert(SE::shaped_cost(SE::CostShape::kPickupK, 5, 0, chain) == 100);
}

// =========================================================== 2. SCHED-CONG ====
static StubEnv make_pressure_env() {
    StubEnv env;
    env.rows = 3;
    env.cols = 3;
    env.num_of_agents = 2;
    env.map.assign(9, 0);
    env.curr_states.resize(2);
    env.curr_states[0].location = 0;  // contributes to cells {0,1,3,4}
    env.curr_states[1].location = 4;  // contributes to every cell in a 3x3 map
    return env;
}

static void test_scheduler_congestion_gate(bool sched_cong_arm) {
    assert(SE::scheduler_congestion_enabled() == sched_cong_arm);
    assert(SE::scheduler_congestion_w() == (sched_cong_arm ? 3 : 0));
}

static void test_pickup_pressure_map() {
    StubEnv env = make_pressure_env();
    SE::PickupPressure pressure = SE::make_pickup_pressure(&env, 1);
    assert(pressure.size() == 9);
    assert(pressure.level(0) == 2);
    assert(pressure.level(4) == 2);
    assert(pressure.level(8) == 1);
    assert(pressure.level(-1) == 0);
    assert(pressure.level(9) == 0);
    assert(SE::pickup_bias_cost(/*pressure_level=*/2, /*pressure_w=*/3,
                                /*is_narrow=*/false,
                                /*narrow_penalty=*/0) == 6);
}

// =============================================================== 3. NARROW ====
static void test_narrow_gate(bool narrow_arm) {
    assert(SE::narrow_penalty() == (narrow_arm ? 100 : 0));
    assert(SE::narrow_penalty_enabled() == narrow_arm);
}

static void test_narrow_cell_detection() {
    std::vector<int> open_map(9, 0);
    assert(SE::is_narrow_cell(3, 3, open_map, 0));  // edge/corner pickup
    assert(!SE::is_narrow_cell(3, 3, open_map, 4)); // open centre

    std::vector<int> corridor_map = {
        1, 1, 1,
        0, 0, 0,
        1, 1, 1,
    };
    assert(SE::is_narrow_cell(3, 3, corridor_map, 4));
    assert(!SE::is_narrow_cell(3, 3, corridor_map, 0)); // wall is never narrow
    assert(SE::pickup_bias_cost(/*pressure_level=*/2, /*pressure_w=*/3,
                                /*is_narrow=*/true,
                                /*narrow_penalty=*/100) == 106);
}

// ========================================================= 4. EARLY-FINISH ===
static void test_early_finish_gate(bool early_arm) {
    assert(SE::early_finish_enabled() == early_arm);
    assert(SE::early_finish_dist() == (early_arm ? 2 : 0));
}

static void test_early_finish_candidate() {
    assert(SE::early_finish_candidate(/*idx_next_loc=*/1,
                                      /*loc_count=*/2,
                                      /*dist_to_finish=*/2,
                                      /*max_dist=*/2));
    assert(!SE::early_finish_candidate(/*idx_next_loc=*/0,
                                       /*loc_count=*/2,
                                       /*dist_to_finish=*/1,
                                       /*max_dist=*/2));
    assert(!SE::early_finish_candidate(/*idx_next_loc=*/2,
                                       /*loc_count=*/2,
                                       /*dist_to_finish=*/0,
                                       /*max_dist=*/2));
    assert(!SE::early_finish_candidate(/*idx_next_loc=*/1,
                                       /*loc_count=*/2,
                                       /*dist_to_finish=*/3,
                                       /*max_dist=*/2));
    assert(!SE::early_finish_candidate(/*idx_next_loc=*/1,
                                       /*loc_count=*/2,
                                       /*dist_to_finish=*/1,
                                       /*max_dist=*/0));
}

// ============================================================= 5. TASK-AGE ===
static void test_task_age_gate(bool age_arm) {
    assert(SE::task_age_enabled() == age_arm);
    assert(SE::task_age_w() == (age_arm ? 4 : 0));
}

static void test_task_age_discount() {
    assert(SE::task_age_discount(/*now=*/10, /*revealed=*/7,
                                 /*weight=*/4) == 12);
    assert(SE::task_age_discount(/*now=*/7, /*revealed=*/10,
                                 /*weight=*/4) == 0);
    assert(SE::task_age_discount(/*now=*/10, /*revealed=*/7,
                                 /*weight=*/0) == 0);
    assert(SE::apply_task_age(/*cost=*/20, /*now=*/10,
                              /*revealed=*/7, /*weight=*/4) == 8);
    assert(SE::apply_task_age(/*cost=*/5, /*now=*/10,
                              /*revealed=*/7, /*weight=*/4) == 0);
}

// =========================================================== 6. PER-CELL CAP ==
static void test_cell_cap() {
    // Cap of 2: a cell admits exactly two takes, then refuses.
    SE::CellCap cap(2);
    assert(cap.count(42) == 0);
    assert(cap.take(42) && cap.count(42) == 1);
    assert(cap.take(42) && cap.count(42) == 2);
    assert(!cap.take(42));            // third take rejected
    assert(cap.count(42) == 2);       // count not incremented on rejection
    assert(cap.take(7) && cap.count(7) == 1);  // a different cell is independent

    // cap <= 0 means unlimited: every take succeeds and is a pure no-op (it
    // never even touches the counter map, so count() stays 0). This lets the
    // global-assign sweep call take() unconditionally when the cap is off
    // without paying any bookkeeping cost.
    SE::CellCap off(0);
    for (int i = 0; i < 100; ++i) assert(off.take(9));
    assert(off.count(9) == 0);
}

static void test_percell_cap_gate(bool cap_arm) {
    if (cap_arm) {
        assert(SE::percell_cap() == 1);
        assert(SE::percell_cap_enabled());
    } else {
        assert(SE::percell_cap() == 0);
        assert(!SE::percell_cap_enabled());
    }
}

// =========================================================== 7. MIN-COST FLOW =
static void test_mincost_flow_gate(bool flow_arm) {
    assert(SE::mincost_flow_enabled() == flow_arm);
}

// Hand-checked anonymous assignment on a 5x5 open grid.
//   cols=5. Two pickup cells: cell A=12 (centre) with tasks {100,101},
//   cell B=0 (corner) with task {102}. Three agents at 12, 0, 24.
// Anonymous matching collapses A's two identical-pickup tasks to one column,
// so the matrix is agents x {cellA=12, cellB=0}. Exact distances:
//   agent@12 -> A=0, B=4 ; agent@0 -> A=4, B=0 ; agent@24 -> A=4, B=8.
// Optimal: agent@12->A, agent@0->B (total 0). agent@24 has no free cell left
// (only two distinct cells), so it stays unassigned. Each bound agent gets the
// cheapest still-unused task in its cell (ids ascending -> deterministic).
static StubEnv make_flow_env() {
    StubEnv env;
    env.cols = 5;
    env.curr_states.resize(3);
    env.curr_states[0].location = 12;
    env.curr_states[1].location = 0;
    env.curr_states[2].location = 24;
    env.task_pool[100].locations = {12};  // cell A
    env.task_pool[101].locations = {12};  // cell A (anonymous twin)
    env.task_pool[102].locations = {0};   // cell B
    return env;
}

static void test_mincost_flow_assign() {
    StubEnv env = make_flow_env();
    std::vector<int> sched(3, -1);
    std::unordered_set<int> free_agents = {0, 1, 2};
    std::unordered_set<int> free_tasks = {100, 101, 102};

    const int bound = SE::assign(&env, sched, free_agents, free_tasks,
                                 far_future());
    // Two distinct pickup cells -> at most two agents bound.
    assert(bound == 2);
    // agent 0 (at cell A=12) takes A's cheapest unused id (100).
    assert(sched[0] == 100);
    // agent 1 (at cell B=0) takes B's only task (102).
    assert(sched[1] == 102);
    // agent 2 has no cell left.
    assert(sched[2] == -1);
    // Free sets mutated in place: bound endpoints erased, the rest remain.
    assert(free_agents.count(0) == 0 && free_agents.count(1) == 0);
    assert(free_agents.count(2) == 1);
    assert(free_tasks.count(100) == 0 && free_tasks.count(102) == 0);
    assert(free_tasks.count(101) == 1);  // A's second twin left free

    // Cost sanity: the realized assignment must be the optimum (total 0 here:
    // both bound agents sit ON their pickup cell).
    long long total = 0;
    for (int a : {0, 1}) {
        const int tid = sched[a];
        total += StubGrid::manhattan(env.curr_states[a].location,
                                     env.task_pool[tid].locations[0]);
    }
    assert(total == 0);
}

// Determinism (R5): identical inputs -> identical schedule, twice.
static void test_mincost_flow_determinism() {
    for (int rep = 0; rep < 2; ++rep) {
        StubEnv env = make_flow_env();
        std::vector<int> sched(3, -1);
        std::unordered_set<int> fa = {0, 1, 2};
        std::unordered_set<int> ft = {100, 101, 102};
        SE::assign(&env, sched, fa, ft, far_future());
        assert(sched[0] == 100 && sched[1] == 102 && sched[2] == -1);
    }
}

// Empty inputs are safe no-ops (defensive).
static void test_mincost_flow_empty() {
    StubEnv env = make_flow_env();
    std::vector<int> sched(3, -1);
    std::unordered_set<int> fa, ft;
    assert(SE::assign(&env, sched, fa, ft, far_future()) == 0);
    fa = {0, 1, 2};  // agents but no tasks
    assert(SE::assign(&env, sched, fa, ft, far_future()) == 0);
}

int main(int argc, char** argv) {
    const bool shape_arm = argc > 1 && std::strcmp(argv[1], "shape") == 0;
    const bool sched_cong_arm =
        argc > 1 && std::strcmp(argv[1], "schedcong") == 0;
    const bool narrow_arm = argc > 1 && std::strcmp(argv[1], "narrow") == 0;
    const bool early_arm = argc > 1 && std::strcmp(argv[1], "early") == 0;
    const bool age_arm = argc > 1 && std::strcmp(argv[1], "age") == 0;
    const bool cap_arm = argc > 1 && std::strcmp(argv[1], "cap") == 0;
    const bool flow_arm = argc > 1 && std::strcmp(argv[1], "flow") == 0;

    // Gate arms (each in its own process so the cached env read is fresh).
    test_cost_shape_gate(shape_arm);
    test_scheduler_congestion_gate(sched_cong_arm);
    test_narrow_gate(narrow_arm);
    test_early_finish_gate(early_arm);
    test_task_age_gate(age_arm);
    test_percell_cap_gate(cap_arm);
    test_mincost_flow_gate(flow_arm);

    // Pure logic — gate-independent, runs in every arm.
    test_shaped_cost_math();
    test_pickup_pressure_map();
    test_narrow_cell_detection();
    test_early_finish_candidate();
    test_task_age_discount();
    test_cell_cap();
    test_mincost_flow_assign();
    test_mincost_flow_determinism();
    test_mincost_flow_empty();
    return 0;
}
