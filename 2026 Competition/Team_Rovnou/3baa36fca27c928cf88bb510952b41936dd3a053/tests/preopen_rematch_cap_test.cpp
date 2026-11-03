// ============================================================================
// tests/preopen_rematch_cap_test.cpp -- TDD RED lock for NODE R1
// (plans/PLANVIZ_REVIEW_CORRECTION_PLAN.md Sec. 4 R1, Sec. 3.6): cap-safe
// legacy pre-open rematch.
//
// Defect being locked out: legacy PreopenRematch::collect_reoptimizable_agents
// adds EVERY free agent and has no cap exclusion, so on room-150/cap-100 the
// room rematch hands tasks back to capped IDs 100..149 even though the normal
// scheduler prunes them. This suite mirrors the batch path's Phase-0 exclusion
// CONTRACT (preopen_batch.h `excluded_agents`) onto the legacy class:
//   public member `excluded_agents` (std::unordered_set<int>), populated by
//   the CALLER (e.g. from is_capped() at the TaskScheduler call site) and only
//   READ during rematch(). Exclusion boundary:
//   (a) an excluded agent NEVER receives a new/changed assignment -- its
//       sched entry is byte-identical across rematch();
//   (b) an excluded agent holding an UNOPENED task keeps it, and that task is
//       withheld from the candidate pool (never stolen INTO the pool), even
//       when pickup_lock_dist == 0;
//   (c) an excluded agent with an OPENED task (idx_next_loc > 0) was already
//       framework-locked and keeps finishing per the existing cap policy;
//   (d) tasks released by NON-excluded agents remain available to
//       non-excluded agents;
//   (e) deadline abort still leaves sched byte-identical;
//   (f) the task ledger closes: no duplicate assignment, no input-assigned
//       unopened task vanishes;
//   (g) DEFAULT-EMPTY set == byte-identical legacy behavior (the unmodified
//       tests/preopen_rematch_test.cpp suite is the other half of this proof).
//
// Standalone clang++/g++ -std=c++17 (mirrors tests/preopen_rematch_test.cpp
// mock style: hand-build a SharedEnvironment with env.rows/cols/map/
// num_of_agents/curr_states and env.task_pool[id] = Task{...}). Fixtures are
// self-contained -- no coupling to the parallel batch WIP or its .inc files.
// All grids are obstacle-free so exact BFS distance == Manhattan and every
// expected assignment is hand-computable. Deterministic, RNG-free.
// ============================================================================
#include <cassert>
#include <chrono>
#include <list>
#include <unordered_set>
#include <vector>

#include "../src/dp_fork/preopen_rematch.h"  // dp_fork::preopen::PreopenRematch

using dp_fork::preopen::PreopenRematch;
using dp_fork::preopen::within_grid_distance;

// ---- mock builders (idiom of tests/preopen_rematch_test.cpp) ----------------

// Row-major cell index: loc = y*cols + x  (matches neighbors(): row=loc/cols).
static int L(int cols, int x, int y) { return y * cols + x; }

static SharedEnvironment make_open_env(int rows, int cols, int num_agents) {
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.num_of_agents = num_agents;
    env.map.assign(static_cast<std::size_t>(rows) * cols, 0);  // all walkable
    return env;
}

// Puts an agent at `loc` (orientation 0, timestep 0). Push in agent order.
static void put_agent(SharedEnvironment& env, int loc) {
    env.curr_states.push_back(State(loc, 0, 0));
}

// Unopened errand: idx_next_loc==0, t_completed<0, one pickup location.
static void add_unopened(SharedEnvironment& env, int id, int pickup) {
    Task t(id, std::list<int>{pickup}, /*t_revealed=*/0);
    t.idx_next_loc = 0;
    t.t_completed = -1;
    env.task_pool[id] = t;
}

// Opened errand: idx_next_loc>0 (framework-locked). Route runs current->l1.
static void add_opened(SharedEnvironment& env, int id, int l0, int l1) {
    Task t(id, std::list<int>{l0, l1}, /*t_revealed=*/0);
    t.idx_next_loc = 1;
    t.t_completed = -1;
    env.task_pool[id] = t;
}

static TimePoint far_future() {
    return std::chrono::steady_clock::now() + std::chrono::hours(1);
}
static TimePoint already_expired() {
    return std::chrono::steady_clock::now() - std::chrono::hours(1);
}

class BackgroundProfileProbe : public PreopenRematch {
public:
    using PreopenRematch::build_background_profiles;
    using PreopenRematch::prepare_parallel_cost_tables;
};

static void test_background_profiles_use_all_workers() {
    constexpr int kAgents = 12;
    constexpr int kColumns = 40;
    SharedEnvironment env = make_open_env(4, kColumns, kAgents);
    std::vector<int> schedule;
    schedule.reserve(kAgents);
    for (int agent = 0; agent < kAgents; ++agent) {
        const int x = 1 + 3 * agent;
        put_agent(env, L(kColumns, x, 1));
        add_unopened(env, 500 + agent, L(kColumns, x + 1, 1));
        schedule.push_back(500 + agent);
    }

    BackgroundProfileProbe rematch;
    rematch.parallel_threads = kAgents;
    rematch.ensure_init(&env);
    assert(rematch.prepare_parallel_cost_tables(schedule, far_future()));

    const auto build = rematch.build_background_profiles(
        schedule, far_future());
    assert(!build.failed);
    assert(build.workers_used == kAgents);
    assert(build.profiles.size() == schedule.size());
    rematch.parallel_threads = 1;
    const auto serial = rematch.build_background_profiles(
        schedule, far_future());
    assert(!serial.failed && serial.workers_used == 1);
    for (std::size_t index = 0; index < build.profiles.size(); ++index) {
        const auto& parallel_profile = build.profiles[index];
        const auto& serial_profile = serial.profiles[index];
        assert(parallel_profile.distance == 1.0f);
        assert(parallel_profile.distance == serial_profile.distance);
        assert(parallel_profile.destination_region ==
               serial_profile.destination_region);
        assert(parallel_profile.corridor.bottleneck_crossings ==
               serial_profile.corridor.bottleneck_crossings);
        assert(parallel_profile.junctions == serial_profile.junctions);
    }
}

// No task id (except -1) may appear twice: the TaskManager::
// validate_task_assignment "no duplicate" contract enforced every window.
static bool has_no_duplicate(const std::vector<int>& sched) {
    std::unordered_set<int> seen;
    for (int t : sched) {
        if (t < 0) continue;
        if (!seen.insert(t).second) return false;
    }
    return true;
}

// Pickup lock needs only the predicate exact_distance <= limit. A full-map BFS
// per assigned agent is unnecessary; this fixture pins the bounded search to
// the exact grid semantics, including a Manhattan-short pair separated by a
// wall whose real detour exceeds the lock distance.
static void test_pickup_lock_uses_bounded_exact_distance() {
    constexpr int kColumns = 7;
    SharedEnvironment env = make_open_env(5, kColumns, 0);
    const int source = L(kColumns, 1, 2);
    const int direct = L(kColumns, 3, 2);
    const int farther = L(kColumns, 4, 2);

    assert(within_grid_distance(&env, source, direct, 2));
    assert(!within_grid_distance(&env, source, farther, 2));
    assert(within_grid_distance(&env, source, source, 0));

    env.map[L(kColumns, 2, 2)] = 1;
    assert(!within_grid_distance(&env, source, direct, 2) &&
           "Manhattan distance two across a wall is not pickup-locked when "
           "the exact grid detour exceeds two steps");
}

// Room-150-shaped fixture: `num_agents` FREE agents on a lattice (12 per row,
// x = 1+3k so neighbouring private tasks are d2 from the wrong agent), each
// with a private task 1000+i one cell east (d1). The identity matching is the
// UNIQUE Hungarian optimum, so every collected agent deterministically gets
// its own private task and every prediction below is exact.
static SharedEnvironment make_lattice_env(int num_agents) {
    const int cols = 36;
    SharedEnvironment env = make_open_env(28, cols, num_agents);
    for (int i = 0; i < num_agents; ++i) {
        const int x = 1 + 3 * (i % 12);
        const int y = 1 + 2 * (i / 12);
        put_agent(env, L(cols, x, y));
        add_unopened(env, 1000 + i, L(cols, x + 1, y));
    }
    return env;
}

// ============================================================================
// #R1-1  Initial free fleet, room-150/cap-100: IDs 100..149 in the exclusion
// set NEVER receive a task, while the 100 active agents are matched normally.
// The CONTROL (empty exclusion) assigns a capped ID its adjacent task, proving
// the seam (not geometry) is what held the capped fleet out.
// ============================================================================
static void test_capped_free_fleet_never_receives() {
    {  // cap=100: excluded IDs stay -1, active IDs get their private tasks.
        SharedEnvironment env = make_lattice_env(150);
        std::vector<int> sched(150, -1);
        PreopenRematch pr;
        pr.min_bottleneck_cells = 3;
        for (int id = 100; id < 150; ++id) pr.excluded_agents.insert(id);
        pr.ensure_init(&env);
        pr.rematch(&env, sched, far_future());

        for (int id = 100; id < 150; ++id) {
            assert(sched[id] == -1 &&
                   "#R1-1 a free capped agent (ID 100..149) never receives a "
                   "task via the rematch, despite a task one cell away");
        }
        for (int id = 0; id < 100; ++id) {
            assert(sched[id] == 1000 + id &&
                   "#R1-1 every non-excluded agent is still matched normally "
                   "(exclusion does not disturb the active fleet)");
        }
        assert(has_no_duplicate(sched) &&
               "#R1-1 no duplicate task across the fleet");
    }
    {  // CONTROL: empty exclusion -> a capped-range ID DOES take its task.
        SharedEnvironment env = make_lattice_env(150);
        std::vector<int> sched(150, -1);
        PreopenRematch pr;
        pr.min_bottleneck_cells = 3;
        pr.ensure_init(&env);
        pr.rematch(&env, sched, far_future());
        assert(sched[120] == 1120 &&
               "#R1-1 control: with no exclusion ID 120 takes its adjacent "
               "task -- so the seam above, not distance, held the capped fleet");
    }
}

// ============================================================================
// #R1-2  Working-then-capped keeps finishing. (a) An excluded agent holding an
// UNOPENED task keeps it AND the task is withheld from the pool (a nearer free
// agent cannot steal it); (b) identical outcome with pickup_lock_dist == 0
// (withholding must not depend on the pickup-lock knob); (c) an excluded agent
// with an OPENED task is untouched (framework-locked, finishes per cap policy).
// ============================================================================
static void run_capped_holder_case(int pickup_lock_dist, const char* tag) {
    const int cols = 20;
    SharedEnvironment env = make_open_env(20, cols, 2);
    put_agent(env, L(cols, 5, 5));   // a0: excluded, holds Ta (pickup d4 -> NOT pickup-locked)
    put_agent(env, L(cols, 8, 5));   // a1: free, d1 from Ta, d2 from Tb
    add_unopened(env, 200, L(cols, 9, 5));  // Ta: held by the capped a0
    add_unopened(env, 201, L(cols, 8, 7));  // Tb: the task a1 must fall to

    std::vector<int> sched = {200, -1};
    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.pickup_lock_dist = pickup_lock_dist;
    pr.excluded_agents = {0};
    pr.ensure_init(&env);
    pr.rematch(&env, sched, far_future());

    assert(sched[0] == 200 && tag != nullptr &&
           "#R1-2 the working-then-capped agent keeps its unopened task "
           "(exclusion means: not released, not reassigned)");
    assert(sched[1] == 201 &&
           "#R1-2 the capped holder's task is withheld from the pool, so the "
           "nearer free agent falls to the free task instead of stealing it");
    assert(has_no_duplicate(sched) &&
           "#R1-2 the withheld task is not double-assigned");
}

static void test_working_then_capped_keeps_finishing() {
    run_capped_holder_case(/*pickup_lock_dist=*/2, "default-lock");
    run_capped_holder_case(/*pickup_lock_dist=*/0, "lock-off");

    {  // (c) OPENED task holder: already framework-locked; cap lets it finish.
        const int cols = 20;
        SharedEnvironment env = make_open_env(20, cols, 2);
        put_agent(env, L(cols, 5, 5));   // a0: excluded, task 99 already opened
        put_agent(env, L(cols, 2, 2));   // a1: free
        add_opened(env, 99, L(cols, 5, 5), L(cols, 15, 5));
        add_unopened(env, 300, L(cols, 3, 2));  // a1's task (d1)

        std::vector<int> sched = {99, -1};
        PreopenRematch pr;
        pr.min_bottleneck_cells = 3;
        pr.excluded_agents = {0};
        pr.ensure_init(&env);
        pr.rematch(&env, sched, far_future());

        assert(sched[0] == 99 &&
               "#R1-2c an excluded agent's OPENED task is untouched -- it "
               "keeps finishing per the existing cap policy");
        assert(sched[1] == 300 && "#R1-2c the free agent is matched normally");
    }
}

// ============================================================================
// #R1-3  Dynamic mask: the exclusion set changes between calls and each call
// obeys the CURRENT mask. Call 1 (excluded={1}): a1 is skipped, a0 matched.
// Call 2 (excluded={0}: a0 became capped while working): a1 now receives its
// task and a0 keeps the task it already holds (working-then-capped finishes).
// ============================================================================
static void test_dynamic_mask() {
    const int cols = 20;
    SharedEnvironment env = make_open_env(20, cols, 2);
    put_agent(env, L(cols, 2, 2));    // a0
    put_agent(env, L(cols, 2, 10));   // a1
    add_unopened(env, 100, L(cols, 3, 2));   // t0 (a0's nearest, d1)
    add_unopened(env, 101, L(cols, 3, 10));  // t1 (a1's nearest, d1)

    std::vector<int> sched = {-1, -1};
    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.excluded_agents = {1};
    pr.ensure_init(&env);
    pr.rematch(&env, sched, far_future());
    assert(sched[0] == 100 && sched[1] == -1 &&
           "#R1-3 call 1 honors mask {1}: a0 matched, a1 held out");

    pr.excluded_agents.clear();   // the mask CHANGES between calls
    pr.excluded_agents.insert(0);
    pr.rematch(&env, sched, far_future());
    assert(sched[1] == 101 &&
           "#R1-3 call 2 honors the NEW mask {0}: the formerly excluded a1 "
           "now receives its task");
    assert(sched[0] == 100 &&
           "#R1-3 call 2: a0 (capped while working) keeps its unopened task");
    assert(has_no_duplicate(sched) && "#R1-3 no duplicate task");
}

// ============================================================================
// #R1-4  Deadline abort with a populated exclusion set: an already-expired
// endtime leaves sched byte-identical. The valid-deadline control mutates
// (a0 switches T_old -> T_new) so the no-op is non-trivial.
// ============================================================================
static void test_deadline_abort_with_exclusion() {
    const int cols = 21;
    SharedEnvironment env = make_open_env(21, cols, 2);
    put_agent(env, L(cols, 10, 10));  // a0: active, profitable switch available
    put_agent(env, L(cols, 2, 2));    // a1: excluded free agent
    add_unopened(env, 20, L(cols, 10, 0));  // T_old: d10
    add_unopened(env, 21, L(cols, 10, 8));  // T_new: d2 (gain 8 > margin 4)
    add_unopened(env, 22, L(cols, 3, 2));   // t_excl: adjacent to excluded a1
    const std::vector<int> input = {20, -1};

    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.switch_margin = 4.0;
    pr.excluded_agents = {1};
    pr.ensure_init(&env);

    std::vector<int> control = input;
    pr.rematch(&env, control, far_future());
    assert(control[0] == 21 && control[1] == -1 &&
           "#R1-4 control: a valid deadline performs the switch and still "
           "holds the excluded agent out");

    std::vector<int> expired = input;
    pr.rematch(&env, expired, already_expired());
    assert(expired == input &&
           "#R1-4 an already-expired endtime leaves sched byte-identical to "
           "the input (atomic all-or-nothing, exclusion set populated)");
}

// ============================================================================
// #R1-5  Ledger conservation under exclusion. a0 (active) profitably switches
// T_old -> T_new, RELEASING T_old; a1 (active, free) claims the released T_old
// (released tasks stay available to non-excluded agents); a2 (excluded, free)
// stays -1; a3 (excluded) keeps its held unopened T3. The ledger closes: no
// duplicates, both input-assigned unopened tasks remain assigned (nothing
// vanishes), every excluded entry is byte-identical to the input.
// ============================================================================
static void test_ledger_conservation() {
    const int cols = 30;
    SharedEnvironment env = make_open_env(30, cols, 4);
    put_agent(env, L(cols, 5, 5));    // a0: active, holds 200 (d10), 201 at d2
    put_agent(env, L(cols, 5, 16));   // a1: active free, d1 from 200's pickup
    put_agent(env, L(cols, 20, 5));   // a2: excluded free, d1 from 202
    put_agent(env, L(cols, 20, 20));  // a3: excluded, holds unopened 203 (d5)
    add_unopened(env, 200, L(cols, 5, 15));   // T_old (released by a0)
    add_unopened(env, 201, L(cols, 5, 7));    // T_new (a0's switch target)
    add_unopened(env, 202, L(cols, 21, 5));   // adjacent to excluded a2
    add_unopened(env, 203, L(cols, 20, 25));  // held by excluded a3

    const std::vector<int> input = {200, -1, -1, 203};
    std::vector<int> sched = input;
    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.switch_margin = 4.0;
    pr.excluded_agents = {2, 3};
    pr.ensure_init(&env);
    pr.rematch(&env, sched, far_future());

    assert(sched[0] == 201 &&
           "#R1-5 the active holder performs its profitable switch (releasing "
           "its old task into the pool)");
    assert(sched[1] == 200 &&
           "#R1-5 the task RELEASED by a non-excluded agent remains available "
           "and is claimed by another non-excluded agent");
    assert(sched[2] == input[2] && sched[3] == input[3] &&
           "#R1-5 every excluded entry is byte-identical to the input (no "
           "new/changed assignment for capped IDs)");
    assert(has_no_duplicate(sched) && "#R1-5 no duplicate task (ledger)");

    // Conservation: every unopened task assigned in the input is still
    // assigned to someone in the output (kept or legally moved) -- the
    // rematch never leaks an in-flight task out of the fleet.
    std::unordered_set<int> assigned_out(sched.begin(), sched.end());
    for (int t : input) {
        if (t < 0) continue;
        assert(assigned_out.count(t) != 0 &&
               "#R1-5 an input-assigned unopened task never vanishes from the "
               "fleet ledger");
    }
}

int main() {
    test_background_profiles_use_all_workers();
    test_pickup_lock_uses_bounded_exact_distance();
    test_capped_free_fleet_never_receives();
    test_working_then_capped_keeps_finishing();
    test_dynamic_mask();
    test_deadline_abort_with_exclusion();
    test_ledger_conservation();
    return 0;
}
