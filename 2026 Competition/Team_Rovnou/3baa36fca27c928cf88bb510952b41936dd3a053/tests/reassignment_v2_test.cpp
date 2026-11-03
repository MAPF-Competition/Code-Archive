// A0 unit tests for src/dp_fork/reassignment_v2.h — dimensionally correct
// reassignment-v2 (plans/PLANVIZ_REVIEW_CORRECTION_PLAN.md §4 A0, §3.2).
//
// The legacy ATPP lag (src/reassignment.h, NOT modified here) has three
// semantic faults that these tests pin the v2 corrections against:
//   1. it clocks lag with env->curr_timestep, which this framework never
//      advances across scheduler calls (the caller must pass a real,
//      advancing system tick instead);
//   2. it adds simulator ticks to grid-cell distances (agentMaxCounter==3
//      here: one cell of motion costs up to 3 ticks with rotations), so v2
//      converts cells -> ticks through an explicit ticks_per_cell factor;
//   3. h0 prices the full errand chain while remaining prices only the
//      current pickup leg (large negative bias on multi-stop tasks), so v2
//      requires the SAME full-chain scope at both endpoints — identical
//      untouched tail legs must cancel exactly.
//
// Pure logic — no framework dependencies; standalone compile+run exactly
// like tests/reassignment_test.cpp / tests/op5_gate_test.cpp:
//   clang++ -std=c++17 -O2 tests/reassignment_v2_test.cpp \
//       -o build/scratch_reassignment_v2 && ./build/scratch_reassignment_v2
//
// The cached env gate reads LORR_REASSIGN_V2 ONCE per process, so the
// tri-state arms are tested through the PURE parse_tristate/resolve pair in
// every process, and the cached enabled()/banner_token() path is selected by
// argv[1] (one arm per process — the op5_gate_test / parallel_guide_gate_test
// idiom):
//   (no arg) -> env unset  -> OFF
//   "on"     -> env "on"   -> ON
//   "off"    -> env "off"  -> OFF
#include <cassert>
#include <climits>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "../src/dp_fork/reassignment_v2.h"

namespace {

int tests_run = 0;
int tests_passed = 0;

#define CHECK(cond)                                                       \
    do {                                                                  \
        ++tests_run;                                                      \
        if (cond) {                                                       \
            ++tests_passed;                                               \
        } else {                                                          \
            std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__,  \
                         #cond);                                          \
        }                                                                 \
    } while (0)

// ---------------------------------------------------------------------------
// Gate: PURE, uncached tri-state parse — every arm in one process.
// ---------------------------------------------------------------------------
void t_gate_parse_tristate() {
    CHECK(ReassignmentV2::parse_tristate(nullptr) == 0);   // unset
    CHECK(ReassignmentV2::parse_tristate("") == 0);        // empty -> unset
    CHECK(ReassignmentV2::parse_tristate("on") == 1);      // explicit on
    CHECK(ReassignmentV2::parse_tristate("1") == 1);       // explicit on
    CHECK(ReassignmentV2::parse_tristate("off") == -1);    // explicit off
    CHECK(ReassignmentV2::parse_tristate("0") == -1);      // explicit off
    CHECK(ReassignmentV2::parse_tristate("banana") == 0);  // garbage -> unset
    CHECK(ReassignmentV2::parse_tristate("2") == 0);       // garbage -> unset
}

// ---------------------------------------------------------------------------
// Gate: PURE resolve — env override wins in BOTH directions; unset falls
// through to the per-map default. Map default ships 0 (OFF everywhere).
// ---------------------------------------------------------------------------
void t_gate_resolve_fourpoint() {
    // unset -> map default decides.
    CHECK(ReassignmentV2::resolve(0, 0) == false);   // unset + OFF default
    CHECK(ReassignmentV2::resolve(0, 1) == true);    // unset + ON default
    CHECK(ReassignmentV2::resolve(0, -1) == false);  // unset + forced-off def
    // env on wins over any default.
    CHECK(ReassignmentV2::resolve(1, 0) == true);
    CHECK(ReassignmentV2::resolve(1, -1) == true);
    // env off wins over any default.
    CHECK(ReassignmentV2::resolve(-1, 0) == false);
    CHECK(ReassignmentV2::resolve(-1, 1) == false);
    // Composition through parse: unset -> OFF, on -> ON, off -> OFF.
    CHECK(ReassignmentV2::resolve(ReassignmentV2::parse_tristate(nullptr),
                                  ReassignmentV2::map_default(nullptr)) ==
          false);
    CHECK(ReassignmentV2::resolve(ReassignmentV2::parse_tristate("on"),
                                  ReassignmentV2::map_default(nullptr)) ==
          true);
    CHECK(ReassignmentV2::resolve(ReassignmentV2::parse_tristate("off"),
                                  ReassignmentV2::map_default(nullptr)) ==
          false);
    // The per-map default ships 0 (OFF for every signature — zero regression).
    CHECK(ReassignmentV2::map_default(nullptr) == 0);
}

// ---------------------------------------------------------------------------
// Gate: the cached enabled()/banner_token() path — one env arm per process.
// ---------------------------------------------------------------------------
void t_gate_cached_arm(const char* arm) {
    if (std::strcmp(arm, "on") == 0) {
        CHECK(ReassignmentV2::env_override() == 1);
        CHECK(ReassignmentV2::enabled(nullptr) == true);
        CHECK(std::strcmp(ReassignmentV2::banner_token(nullptr),
                          "reassign_v2=on") == 0);
    } else if (std::strcmp(arm, "off") == 0) {
        CHECK(ReassignmentV2::env_override() == -1);
        CHECK(ReassignmentV2::enabled(nullptr) == false);
        CHECK(std::strcmp(ReassignmentV2::banner_token(nullptr),
                          "reassign_v2=off") == 0);
    } else {  // unset -> default-OFF
        CHECK(ReassignmentV2::env_override() == 0);
        CHECK(ReassignmentV2::enabled(nullptr) == false);
        CHECK(std::strcmp(ReassignmentV2::banner_token(nullptr),
                          "reassign_v2=off") == 0);
    }
}

// ---------------------------------------------------------------------------
// Units: cells -> ticks through the explicit action-model factor.
// agentMaxCounter==3 in this framework (rotate, rotate, forward): one cell of
// motion costs up to 3 simulator ticks.
// ---------------------------------------------------------------------------
void t_cells_to_ticks() {
    CHECK(ReassignmentV2::cells_to_ticks(0, 3) == 0);
    CHECK(ReassignmentV2::cells_to_ticks(1, 3) == 3);
    CHECK(ReassignmentV2::cells_to_ticks(10, 3) == 30);
    // The factor is explicit, not baked in: a hypothetical 1-tick model.
    CHECK(ReassignmentV2::cells_to_ticks(10, 1) == 10);
}

// ---------------------------------------------------------------------------
// Lag: normal progress => lag == 0. Assigned at t=100 with a 10-cell chain
// (30 ticks at ticks_per_cell=3); after 3 ticks the agent has advanced one
// cell — exactly on the modeled schedule.
// ---------------------------------------------------------------------------
void t_lag_normal_progress() {
    const long long tpc = 3;  // agentMaxCounter==3
    CHECK(ReassignmentV2::lag_ticks(
              100, 100, ReassignmentV2::cells_to_ticks(10, tpc),
              ReassignmentV2::cells_to_ticks(10, tpc)) == 0);
    CHECK(ReassignmentV2::lag_from_cells(103, 100, 10, 9, tpc) == 0);
    CHECK(ReassignmentV2::lag_from_cells(130, 100, 10, 0, tpc) == 0);
}

// ---------------------------------------------------------------------------
// Lag: pure wait => lag grows exactly 1 per tick (remaining frozen).
// ---------------------------------------------------------------------------
void t_lag_pure_wait() {
    const long long tpc = 3;
    const long long eta0 = ReassignmentV2::cells_to_ticks(10, tpc);
    const long long rem = eta0;  // no motion at all
    long long prev = ReassignmentV2::lag_ticks(100, 100, eta0, rem);
    CHECK(prev == 0);
    for (long long now = 101; now <= 105; ++now) {
        const long long lag = ReassignmentV2::lag_ticks(now, 100, eta0, rem);
        CHECK(lag == prev + 1);
        prev = lag;
    }
    CHECK(prev == 5);
}

// ---------------------------------------------------------------------------
// Lag: moving away => positive, and strictly worse than pure wait for the
// same elapsed time (remaining grew by one cell = +ticks_per_cell).
// ---------------------------------------------------------------------------
void t_lag_moving_away() {
    const long long tpc = 3;
    // 3 ticks elapsed; distance grew from 10 to 11 cells.
    const long long away = ReassignmentV2::lag_from_cells(103, 100, 10, 11, tpc);
    const long long wait = ReassignmentV2::lag_from_cells(103, 100, 10, 10, tpc);
    CHECK(away > 0);
    CHECK(wait > 0);
    CHECK(away == wait + tpc);
    CHECK(away == 3 + 3);  // elapsed 3 + one cell regression (3 ticks)
}

// ---------------------------------------------------------------------------
// Multi-stop tail cancellation: eta0 and remaining share the SAME full-chain
// scope, so identical untouched tail legs cancel exactly — the multi-stop lag
// equals the head-leg-only lag. (Legacy fault 3: h0 full-chain vs pickup-only
// remaining biased multi-stop tasks negative by the whole tail.)
// ---------------------------------------------------------------------------
void t_multistop_tail_cancellation() {
    const long long tpc = 3;
    const std::vector<long long> tail = {11, 5};  // two untouched errand legs
    // Assignment endpoint: head leg 7 cells + full tail.
    const long long eta0_cells = ReassignmentV2::chain_cells(7, tail);
    CHECK(eta0_cells == 23);
    // Observation endpoint: 3 head cells covered in 9 ticks, SAME tail.
    const long long rem_cells = ReassignmentV2::chain_cells(4, tail);
    CHECK(rem_cells == 20);
    const long long multi =
        ReassignmentV2::lag_from_cells(109, 100, eta0_cells, rem_cells, tpc);
    const long long head_only =
        ReassignmentV2::lag_from_cells(109, 100, 7, 4, tpc);
    CHECK(multi == head_only);  // the tail cancelled exactly
    CHECK(multi == 0);          // and this agent is on schedule
    // A delayed agent stays delayed by the same amount under any tail.
    const long long multi_late =
        ReassignmentV2::lag_from_cells(115, 100, eta0_cells, rem_cells, tpc);
    const long long head_late =
        ReassignmentV2::lag_from_cells(115, 100, 7, 4, tpc);
    CHECK(multi_late == head_late);
    CHECK(multi_late == 6);
    // Empty tail degenerates to the plain head leg.
    CHECK(ReassignmentV2::chain_cells(7, {}) == 7);
}

// ---------------------------------------------------------------------------
// Opened-task lock: the framework forbids reassigning an opened task
// (TaskManager: locked once idx_next_loc > 0). The caller passes
// task_opened = (idx_next_loc > 0) as a bool.
// ---------------------------------------------------------------------------
void t_opened_task_lock() {
    CHECK(ReassignmentV2::reassignable(/*task_opened=*/false) == true);
    CHECK(ReassignmentV2::reassignable(/*task_opened=*/true) == false);
}

// ---------------------------------------------------------------------------
// Worst-K selection: min-lag floor, then lag descending, ties by agent id
// ascending, truncated to K — fully deterministic.
// ---------------------------------------------------------------------------
void t_select_worst_k() {
    using ReassignmentV2::LagEntry;
    {
        std::vector<LagEntry> in = {{5, 10}, {2, 10}, {9, 40}, {1, -3}, {7, 25}};
        auto out = ReassignmentV2::select_worst_k(in, 3, LLONG_MIN);
        CHECK(out.size() == 3);
        CHECK(out[0].agent == 9 && out[0].lag_ticks == 40);
        CHECK(out[1].agent == 7 && out[1].lag_ticks == 25);
        // Tie at lag 10 breaks by agent id ascending: 2 beats 5 for the slot.
        CHECK(out[2].agent == 2 && out[2].lag_ticks == 10);
    }
    {
        // The min-lag floor excludes entries below it (negative lag = ahead).
        std::vector<LagEntry> in = {{5, 10}, {2, 10}, {9, 40}, {1, -3}, {7, 25}};
        auto out = ReassignmentV2::select_worst_k(in, 10, 8);
        CHECK(out.size() == 4);
        CHECK(out[0].agent == 9);
        CHECK(out[1].agent == 7);
        CHECK(out[2].agent == 2 && out[3].agent == 5);  // deterministic tie
    }
    {
        // Determinism: identical input -> identical output, twice.
        std::vector<LagEntry> in = {{3, 7}, {8, 7}, {0, 7}, {12, 7}};
        auto a = ReassignmentV2::select_worst_k(in, 2, 0);
        auto b = ReassignmentV2::select_worst_k(in, 2, 0);
        CHECK(a.size() == 2 && b.size() == 2);
        CHECK(a[0].agent == b[0].agent && a[1].agent == b[1].agent);
        CHECK(a[0].agent == 0 && a[1].agent == 3);  // id asc within equal lag
    }
    {
        std::vector<LagEntry> in = {{4, 1}};
        CHECK(ReassignmentV2::select_worst_k(in, 10, 8).empty());
        CHECK(ReassignmentV2::select_worst_k({}, 10, LLONG_MIN).empty());
    }
}

// ---------------------------------------------------------------------------
// Engagement counters: six SEPARATE stages (the scheduler increments them
// later — owner wiring) plus a banner-line format().
// ---------------------------------------------------------------------------
void t_engagement_counters() {
    ReassignmentV2::EngagementCounters c;
    CHECK(c.eligible == 0 && c.selected == 0 && c.legal_swap == 0 &&
          c.accepted == 0 && c.executor_survived == 0);
    c.eligible = 5;
    c.selected = 4;
    c.legal_swap = 3;
    c.accepted = 2;
    c.executor_probed = 1;
    c.executor_survived = 1;
    // Fields stay independent (no aggregation between stages).
    CHECK(c.eligible == 5 && c.selected == 4 && c.legal_swap == 3 &&
          c.accepted == 2 && c.executor_probed == 1 &&
          c.executor_survived == 1);
    const std::string line = c.format();
    CHECK(line ==
          "[REASSIGN_V2] eligible=5 selected=4 legal_swap=3 paying=0 "
          "accepted=2 executor_probed=1 executor_survived=1");
}

}  // namespace

int main(int argc, char** argv) {
    const char* arm = argc > 1 ? argv[1] : "unset";

    t_gate_parse_tristate();
    t_gate_resolve_fourpoint();
    t_gate_cached_arm(arm);
    t_cells_to_ticks();
    t_lag_normal_progress();
    t_lag_pure_wait();
    t_lag_moving_away();
    t_multistop_tail_cancellation();
    t_opened_task_lock();
    t_select_worst_k();
    t_engagement_counters();

    std::printf("reassignment_v2_test[%s]: %d/%d passed\n", arm, tests_passed,
                tests_run);
    return tests_passed == tests_run ? 0 : 1;
}
