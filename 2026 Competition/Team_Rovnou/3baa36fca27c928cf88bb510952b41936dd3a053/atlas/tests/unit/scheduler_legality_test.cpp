// S1 unit test -- minimal legal greedy scheduler (A0 slice node S1; SCHEDULER.md
// 2, 3, 5, 11). Framework-FREE: compiles with -I<atlas> only. No ../inc, no boost,
// no ../src, no TaskManager.cpp -- Atlas-owned task/state fixtures throughout.
//
// It pins the A4 legality contract:
//   * the assignment vector length equals the robot count;
//   * the validator rejects a duplicate task, a missing task, and a finished task,
//     and accepts a legal vector;
//   * an opened robot cannot switch task or become unassigned; an opened task
//     cannot move to another robot (validator level AND scheduler output level);
//   * an unopened (tentative) task CAN be reassigned to another robot legally;
//   * the ownership ledger classifies Locked/Tentative/Available/free correctly;
//   * an inconsistent snapshot (duplicate/missing ownership) yields a conservative
//     locks-only schedule that is still valid;
//   * the ordered-chain first leg targets ordered_locations[next_errand_index],
//     NOT a later errand, and the chain estimate sums the remaining legs in order;
//   * orientation AND a committed action change the first-leg estimate;
//   * an unreachable task is never assigned, and a reachable task is preferred
//     over an unreachable one;
//   * greedy output is ALWAYS valid under randomized task pools (property test;
//     the count of non-trivial (non -1) assignments is reported so an all- -1
//     false pass is impossible);
//   * the output is byte-identical across repeated runs.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "core/task.h"
#include "geom/box_motion.h"
#include "map/map_view.h"
#include "map/oriented_topology.h"
#include "route/oriented_astar.h"
#include "schedule/greedy_scheduler.h"
#include "schedule/ownership_ledger.h"

namespace {

using atlas::Act;
using atlas::GreedyScheduler;
using atlas::LegEstimate;
using atlas::OrientedTopology;
using atlas::OwnershipLedger;
using atlas::RobotState;
using atlas::SchedulerParams;
using atlas::TaskSnapshot;
using atlas::TaskStatus;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "scheduler_legality: FAIL: %s\n", what);
    }
}

OrientedTopology build_topo(int rows, int cols, const std::vector<int>& map) {
    return OrientedTopology::build(atlas::MapView::validated(rows, cols, map));
}

RobotState boundary_robot(int id, int cell, int ori, int d) {
    return RobotState(id, cell, ori, Act::NA, 0, d, 0, 0, false, 0);
}

RobotState committed_robot(int id, int cell, int ori, Act a, int count, int d) {
    return RobotState(id, cell, ori, a, count, d, 0, 0, false, 0);
}

TaskSnapshot task(int id, int assigned, int next_idx, std::vector<int> locs) {
    return TaskSnapshot(id, /*reveal_tick=*/0, assigned, next_idx, std::move(locs));
}

// ---- vector length -----------------------------------------------------------

void vector_length() {
    const std::vector<int> map(9, 0);  // 3x3 open
    const OrientedTopology t = build_topo(3, 3, map);
    const GreedyScheduler sched(t);
    const int d = 3;

    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, d),
                                      boundary_robot(1, 8, atlas::kWest, d)};
    std::vector<TaskSnapshot> tasks = {task(10, -1, 0, {4})};
    std::vector<int> current = {-1, -1};

    const std::vector<int> out = sched.assign(robots, current, tasks);
    check(out.size() == robots.size(), "length: one entry per robot");
}

// ---- deadline bounds free-robot assignment (R2/D2, recovery §2.5/§4.5) -------

void deadline_bounds_free_assignment() {
    const std::vector<int> map(9, 0);  // 3x3 open
    const OrientedTopology t = build_topo(3, 3, map);
    const GreedyScheduler sched(t);
    const int d = 3;

    // Two free robots; two unopened, unassigned, reachable tasks.
    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, d),
                                      boundary_robot(1, 8, atlas::kWest, d)};
    std::vector<TaskSnapshot> tasks = {task(10, -1, 0, {4}), task(11, -1, 0, {4})};
    std::vector<int> current = {-1, -1};

    // An unlimited deadline assigns free robots as usual.
    const std::vector<int> live =
        sched.assign(robots, current, tasks, atlas::Deadline::unlimited());
    int assigned_live = 0;
    for (int v : live) {
        if (v != -1) ++assigned_live;
    }
    check(assigned_live >= 1, "deadline: unlimited deadline assigns free robots");

    // An already-expired deadline stops the free-robot loop before it runs, so no
    // free robot receives a new task (there are no locks here -> all -1). The
    // returned vector is still a legal assignment.
    const atlas::Deadline expired = atlas::Deadline::create(
        /*start=*/0, /*budget=*/100, /*margin=*/5,
        atlas::ClockFn([] { return 1000000LL; }));
    check(expired.expired(), "deadline: fixture deadline reports expired");
    const std::vector<int> bounded = sched.assign(robots, current, tasks, expired);
    check(bounded.size() == robots.size(), "deadline: bounded vector keeps length");
    bool any_assigned = false;
    for (int v : bounded) {
        if (v != -1) any_assigned = true;
    }
    check(!any_assigned,
          "deadline: expired deadline assigns no free robot a new task");
}

// ---- validator: duplicate / missing / finished / legal -----------------------

void validator_rejects_and_accepts() {
    const std::vector<int> map(9, 0);
    const OrientedTopology t = build_topo(3, 3, map);
    const GreedyScheduler sched(t);

    // Two unopened tasks, none assigned. Robot count 2.
    std::vector<TaskSnapshot> tasks = {task(10, -1, 0, {4}), task(11, -1, 0, {6})};
    std::vector<int> current = {-1, -1};
    const OwnershipLedger ledger = OwnershipLedger::reconstruct(2, current, tasks);

    // Legal: distinct tasks / -1.
    check(sched.validate_schedule({10, 11}, tasks, ledger),
          "validate: distinct legal vector accepted");
    check(sched.validate_schedule({10, -1}, tasks, ledger),
          "validate: -1 is legal");

    // Duplicate task id across two robots.
    check(!sched.validate_schedule({10, 10}, tasks, ledger),
          "validate: duplicate task rejected");

    // Missing task id (not in the pool).
    check(!sched.validate_schedule({10, 999}, tasks, ledger),
          "validate: missing task rejected");

    // Wrong vector length.
    check(!sched.validate_schedule({10}, tasks, ledger),
          "validate: wrong length rejected");

    // Finished task in the pool -- assigning it is illegal.
    std::vector<TaskSnapshot> with_finished = {task(10, -1, 0, {4}),
                                               task(11, -1, 1, {6})};  // idx 1 == size
    const OwnershipLedger l2 =
        OwnershipLedger::reconstruct(2, {-1, -1}, with_finished);
    check(with_finished[1].is_finished(), "validate: fixture task 11 is finished");
    check(!sched.validate_schedule({10, 11}, with_finished, l2),
          "validate: finished task rejected");
}

// ---- opened lock cannot move / be dropped (validator level) ------------------

void validator_opened_lock() {
    const std::vector<int> map(9, 0);
    const OrientedTopology t = build_topo(3, 3, map);
    const GreedyScheduler sched(t);

    // Task 10 is OPENED (idx 1) and owned by robot 0 via both sources.
    std::vector<TaskSnapshot> tasks = {task(10, 0, 1, {8, 4}), task(11, -1, 0, {6})};
    std::vector<int> current = {10, -1};
    const OwnershipLedger ledger = OwnershipLedger::reconstruct(2, current, tasks);

    check(sched.validate_schedule({10, 11}, tasks, ledger),
          "opened: owner keeps opened task accepted");

    // Opened task moved to another robot -> illegal.
    check(!sched.validate_schedule({-1, 10}, tasks, ledger),
          "opened: task moved to another robot rejected");
    check(!sched.validate_schedule({11, 10}, tasks, ledger),
          "opened: task moved (owner takes other) rejected");

    // Opened robot becomes unassigned -> illegal.
    check(!sched.validate_schedule({-1, 11}, tasks, ledger),
          "opened: owner unassigned rejected");
    check(!sched.validate_schedule({-1, -1}, tasks, ledger),
          "opened: owner dropped rejected");
}

// ---- unopened task may be reassigned (validator + scheduler) -----------------

void unopened_reassignment_legal() {
    const std::vector<int> map(9, 0);
    const OrientedTopology t = build_topo(3, 3, map);
    const GreedyScheduler sched(t);

    // Task 10 UNOPENED but tentatively assigned to robot 0.
    std::vector<TaskSnapshot> tasks = {task(10, 0, 0, {8})};
    std::vector<int> current = {10, -1};
    const OwnershipLedger ledger = OwnershipLedger::reconstruct(2, current, tasks);

    // Moving an unopened task from robot 0 to robot 1 is LEGAL.
    check(sched.validate_schedule({-1, 10}, tasks, ledger),
          "unopened: reassignment to another robot accepted");
    // Keeping it is also legal.
    check(sched.validate_schedule({10, -1}, tasks, ledger),
          "unopened: keeping the tentative assignment accepted");

    // Scheduler-level: robot 1 sits ON the errand cell (cost 0), robot 0 is far.
    // The greedy claim should give the task to whoever yields the lowest estimate;
    // either way the result is a VALID reassignment-capable schedule.
    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, 3),
                                      boundary_robot(1, 8, atlas::kEast, 3)};
    const std::vector<int> out = sched.assign(robots, current, tasks);
    check(out.size() == 2, "unopened: scheduler length");
    check(sched.validate_schedule(out, tasks, ledger),
          "unopened: scheduler output valid");
    // Exactly one robot holds task 10 (a tentative task is assignable to one robot).
    const int holders = (out[0] == 10 ? 1 : 0) + (out[1] == 10 ? 1 : 0);
    check(holders == 1, "unopened: exactly one robot holds the reassignable task");
}

// ---- ledger classification (Locked / Tentative / Available / free) -----------

void ledger_classification() {
    // Robot count 3.
    std::vector<TaskSnapshot> tasks = {
        task(10, 0, 1, {5, 6}),  // opened, owned by robot 0 -> Locked
        task(11, 1, 0, {2}),     // unopened, assigned robot 1 -> Tentative
        task(12, -1, 0, {3})};   // unopened, unassigned -> Available
    std::vector<int> current = {10, 11, -1};
    const OwnershipLedger L = OwnershipLedger::reconstruct(3, current, tasks);

    check(L.consistent(), "ledger: consistent input");
    check(L.robot_count() == 3, "ledger: robot count");
    check(L.task_status()[0] == TaskStatus::Locked, "ledger: task 10 Locked");
    check(L.task_status()[1] == TaskStatus::Tentative, "ledger: task 11 Tentative");
    check(L.task_status()[2] == TaskStatus::Available, "ledger: task 12 Available");
    check(L.locked_owner()[0] == 0, "ledger: task 10 owned by robot 0");
    check(L.robot_locked_task()[0] == 10, "ledger: robot 0 locked to task 10");
    check(!L.robot_is_free(0), "ledger: robot 0 not free");
    check(L.robot_is_free(1), "ledger: robot 1 (tentative) still free");
    check(L.robot_is_free(2), "ledger: robot 2 free");

    // Available pool excludes the Locked task, includes tentative + unassigned.
    const auto& avail = L.available_task_indices();
    check(std::find(avail.begin(), avail.end(), 0) == avail.end(),
          "ledger: locked task not in available pool");
    check(std::find(avail.begin(), avail.end(), 1) != avail.end(),
          "ledger: tentative task in available pool");
    check(std::find(avail.begin(), avail.end(), 2) != avail.end(),
          "ledger: unassigned task in available pool");
    const auto& free = L.free_robots();
    check(std::find(free.begin(), free.end(), 0) == free.end(),
          "ledger: robot 0 not among free robots");
    check(free.size() == 2, "ledger: two free robots");
}

// ---- inconsistent snapshot -> conservative locks-only schedule ---------------

void ledger_inconsistent_conservative() {
    const std::vector<int> map(9, 0);
    const OrientedTopology t = build_topo(3, 3, map);
    const GreedyScheduler sched(t);

    // Two OPENED tasks both name robot 0 as owner -> a robot cannot own two opened
    // tasks: inconsistent. Task 20 locks first (provable); task 21 is Invalid.
    std::vector<TaskSnapshot> tasks = {task(20, 0, 1, {5, 6}), task(21, 0, 1, {7, 8})};
    std::vector<int> current = {20, -1};
    const OwnershipLedger L = OwnershipLedger::reconstruct(2, current, tasks);
    check(!L.consistent(), "inconsistent: duplicate opened ownership detected");
    check(L.robot_locked_task()[0] == 20, "inconsistent: provable lock 20 kept");

    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, 3),
                                      boundary_robot(1, 8, atlas::kWest, 3)};
    const std::vector<int> out = sched.assign(robots, current, tasks);
    check(out.size() == 2, "inconsistent: length");
    check(out[0] == 20, "inconsistent: conservative keeps provable lock");
    check(out[1] == -1, "inconsistent: conservative assigns -1 elsewhere");
    check(sched.validate_schedule(out, tasks, L),
          "inconsistent: conservative schedule is valid");

    // Missing task in the accepted schedule -> also inconsistent.
    std::vector<TaskSnapshot> t2 = {task(30, -1, 0, {4})};
    const OwnershipLedger L2 = OwnershipLedger::reconstruct(2, {999, -1}, t2);
    check(!L2.consistent(), "inconsistent: missing referenced task detected");
}

// ---- opened lock preserved by the scheduler; others assigned around it -------

void assign_preserves_opened_lock() {
    const std::vector<int> map(9, 0);  // 3x3 open, cells 0..8
    const OrientedTopology t = build_topo(3, 3, map);
    const GreedyScheduler sched(t);
    const int d = 3;

    // Robot 0 owns opened task 10 (idx 1). Robot 1 is free; task 11 is available.
    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, d),
                                      boundary_robot(1, 2, atlas::kSouth, d)};
    std::vector<TaskSnapshot> tasks = {task(10, 0, 1, {8, 4}), task(11, -1, 0, {6})};
    std::vector<int> current = {10, -1};

    const std::vector<int> out = sched.assign(robots, current, tasks);
    const OwnershipLedger L = OwnershipLedger::reconstruct(2, current, tasks);
    check(out.size() == 2, "assign-lock: length");
    check(out[0] == 10, "assign-lock: opened robot keeps its task");
    check(out[1] == 11, "assign-lock: free robot gets the available task");
    check(out[1] != 10, "assign-lock: opened task not given to another robot");
    check(sched.validate_schedule(out, tasks, L), "assign-lock: output valid");
}

// ---- ordered chain: first leg targets the CURRENT errand ---------------------

void first_leg_targets_next_errand() {
    const std::vector<int> map(5, 0);  // 1x5 corridor, cells 0..4
    const OrientedTopology t = build_topo(1, 5, map);
    const GreedyScheduler sched(t);
    const int d = 3;

    const RobotState robot = boundary_robot(0, 0, atlas::kEast, d);
    // Errand chain [1, 4, 0]; next_errand_index 1 -> the current errand cell is 4.
    const TaskSnapshot q = task(50, -1, 1, {1, 4, 0});
    check(q.next_errand_cell() == 4, "chain: next errand cell is index 1 (cell 4)");

    // First leg targets cell 4: 4 forwards * d == 12.
    const LegEstimate first = sched.first_leg_cost(robot, q.next_errand_cell());
    check(first.reachable, "chain: first leg reachable");
    check(first.cost == 12, "chain: first-leg cost to cell 4 is 4*FW*d = 12");

    // If it wrongly targeted index 0 (cell 1) it would be 3; index 2 (cell 0) is 0.
    check(sched.first_leg_cost(robot, 1).cost == 3, "chain: cell 1 would cost 3");
    check(sched.first_leg_cost(robot, 0).cost == 0, "chain: cell 0 is at-start (0)");

    // The chain estimate = first leg (12) + remaining ordered leg 4->0 (4*d = 12).
    const LegEstimate eta = sched.chain_eta(robot, q);
    check(eta.reachable, "chain: eta reachable");
    check(eta.cost == 24, "chain: eta == first(12) + Manhattan(4,0)*d(12) = 24");
}

// ---- orientation and committed action change the first-leg estimate ----------

void orientation_and_commit_affect_first_leg() {
    const std::vector<int> map(5, 0);  // 1x5 corridor
    const OrientedTopology t = build_topo(1, 5, map);
    const GreedyScheduler sched(t);
    const int d = 3;

    // Facing EAST toward cell 4: 4 forwards = 12.
    const LegEstimate east =
        sched.first_leg_cost(boundary_robot(0, 0, atlas::kEast, d), 4);
    check(east.reachable && east.cost == 12, "orient: east-facing cost 12");

    // Facing WEST (away): 2 turns + 4 forwards = 6 actions * d = 18.
    const LegEstimate west =
        sched.first_leg_cost(boundary_robot(0, 0, atlas::kWest, d), 4);
    check(west.reachable && west.cost == 18, "orient: west-facing cost 18");
    check(west.cost > east.cost, "orient: orientation changes the estimate");

    // Committed FW east at cell 0 (counter 1/3): the suffix departs from cell 1,
    // so 3 forwards remain in the suffix -> cost 9 (the committed head is excluded).
    const LegEstimate commit =
        sched.first_leg_cost(committed_robot(0, 0, atlas::kEast, Act::FW, 1, d), 4);
    check(commit.reachable && commit.cost == 9,
          "commit: committed FW leaves a 9-tick suffix (post-commit boundary)");
    check(commit.cost != east.cost, "commit: committed action changes the estimate");
}

// ---- unreachable never assigned; reachable preferred over unreachable ---------

void unreachable_handling() {
    // 1x5 corridor split by a wall at cell 2: {0,1} | wall | {3,4}.
    const std::vector<int> map = {0, 0, 1, 0, 0};
    const OrientedTopology t = build_topo(1, 5, map);
    const GreedyScheduler sched(t);
    const int d = 3;

    const RobotState robot = boundary_robot(0, 0, atlas::kEast, d);
    const TaskSnapshot far = task(60, -1, 0, {4});   // other component
    const TaskSnapshot near = task(61, -1, 0, {1});  // same component

    check(!sched.first_leg_cost(robot, 4).reachable, "unreach: cell 4 unreachable");
    check(!sched.chain_eta(robot, far).reachable, "unreach: far task eta unreachable");
    check(sched.first_leg_cost(robot, 1).reachable, "unreach: cell 1 reachable");

    // Only the unreachable task available -> robot gets -1 (never an unreachable task).
    {
        std::vector<TaskSnapshot> tasks = {far};
        std::vector<RobotState> robots = {robot};
        const std::vector<int> out = sched.assign(robots, {-1}, tasks);
        const OwnershipLedger L = OwnershipLedger::reconstruct(1, {-1}, tasks);
        check(out.size() == 1 && out[0] == -1, "unreach: unreachable task not assigned");
        check(sched.validate_schedule(out, tasks, L), "unreach: -1 output valid");
    }
    // Both available -> the reachable one is chosen.
    {
        std::vector<TaskSnapshot> tasks = {far, near};
        std::vector<RobotState> robots = {robot};
        const std::vector<int> out = sched.assign(robots, {-1}, tasks);
        check(out.size() == 1 && out[0] == 61,
              "unreach: reachable task preferred over unreachable");
    }
}

// ---- deterministic equality across repeated runs -----------------------------

void deterministic_repeat() {
    const std::vector<int> map(16, 0);  // 4x4 open
    const OrientedTopology t = build_topo(4, 4, map);
    const GreedyScheduler sched(t);
    const int d = 3;

    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, d),
                                      boundary_robot(1, 3, atlas::kSouth, d),
                                      boundary_robot(2, 12, atlas::kNorth, d)};
    std::vector<TaskSnapshot> tasks = {task(70, -1, 0, {15}), task(71, -1, 0, {5}),
                                       task(72, -1, 0, {10})};
    std::vector<int> current = {-1, -1, -1};

    const std::vector<int> a = sched.assign(robots, current, tasks);
    const std::vector<int> b = sched.assign(robots, current, tasks);
    check(a == b, "determinism: identical output across repeated runs");
    // Non-trivial: with 3 robots and 3 reachable tasks on an open grid, all assign.
    const int nontrivial = static_cast<int>(std::count_if(
        a.begin(), a.end(), [](int x) { return x != -1; }));
    check(nontrivial == 3, "determinism: all three robots assigned (non-trivial)");
}

// ---- property: greedy output is ALWAYS valid under randomized pools -----------

// A small deterministic LCG so the property run is byte-reproducible.
struct Lcg {
    unsigned long long s;
    explicit Lcg(unsigned long long seed) : s(seed) {}
    unsigned next() {
        s = s * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<unsigned>(s >> 33);
    }
    int range(int lo, int hi) {  // inclusive
        if (hi <= lo) return lo;
        return lo + static_cast<int>(next() % static_cast<unsigned>(hi - lo + 1));
    }
};

void property_always_valid() {
    const std::vector<int> map(36, 0);  // 6x6 fully open -> every cell reachable
    const OrientedTopology t = build_topo(6, 6, map);
    SchedulerParams params;
    params.candidate_cap = 32;  // small maps: consider every candidate
    const GreedyScheduler sched(t, params);
    const int d = 3;
    const int cells = 36;

    Lcg rng(0x51ED5CEDULL);
    long long total_nontrivial = 0;
    int iterations = 0;
    bool all_valid = true;
    bool determinism_held = true;

    for (int it = 0; it < 300; ++it) {
        const int n_robots = rng.range(1, 6);
        std::vector<RobotState> robots;
        robots.reserve(n_robots);
        for (int r = 0; r < n_robots; ++r) {
            robots.push_back(boundary_robot(r, rng.range(0, cells - 1),
                                            rng.range(0, 3), d));
        }
        const int n_tasks = rng.range(0, 6);
        std::vector<TaskSnapshot> tasks;
        tasks.reserve(n_tasks);
        for (int q = 0; q < n_tasks; ++q) {
            const int len = rng.range(1, 4);
            std::vector<int> locs;
            locs.reserve(len);
            for (int e = 0; e < len; ++e) locs.push_back(rng.range(0, cells - 1));
            // next index in [0, len]; assigned robot -1 or a valid robot id.
            const int next_idx = rng.range(0, len);
            const int assigned = rng.range(-1, n_robots - 1);
            tasks.push_back(task(1000 + q, assigned, next_idx, std::move(locs)));
        }
        // A messy accepted schedule: each robot -1 or a random existing task id.
        std::vector<int> current(n_robots, -1);
        for (int r = 0; r < n_robots; ++r) {
            if (n_tasks > 0 && rng.range(0, 1) == 1) {
                current[r] = 1000 + rng.range(0, n_tasks - 1);
            }
        }

        const std::vector<int> out = sched.assign(robots, current, tasks);
        const OwnershipLedger L =
            OwnershipLedger::reconstruct(n_robots, current, tasks);
        if (static_cast<int>(out.size()) != n_robots) all_valid = false;
        if (!sched.validate_schedule(out, tasks, L)) all_valid = false;

        // Determinism on the same inputs.
        const std::vector<int> out2 = sched.assign(robots, current, tasks);
        if (out != out2) determinism_held = false;

        for (int x : out)
            if (x != -1) ++total_nontrivial;
        ++iterations;
    }

    check(all_valid, "property: every randomized-pool schedule is valid");
    check(determinism_held, "property: randomized runs are deterministic");
    check(total_nontrivial > 0,
          "property: greedy produced non-trivial assignments (no all- -1 pass)");
    std::printf(
        "scheduler_legality: property ran %d iterations, %lld non-trivial "
        "assignments\n",
        iterations, total_nontrivial);
}

// ---- corrupt input: a duplicate task id in the pool never leaks a bad vector --
//
// Two DISTINCT opened task objects share id 1000 and name DIFFERENT owners. This
// cannot occur in a real SharedEnvironment (task ids are unique keys), but the
// scheduler must still never return a vector its own validator rejects. The ledger
// must never lock two robots to the same task id, and assign() must return a legal,
// duplicate-free, conservative schedule (SCHEDULER.md 3.2). Regression for the S1
// HIGH finding: the locks-only fallback used to return [1000, 1000].
void duplicate_task_id_conservative() {
    const std::vector<int> map(9, 0);  // 3x3 open
    const OrientedTopology t = build_topo(3, 3, map);
    const GreedyScheduler sched(t);
    const int d = 3;

    std::vector<TaskSnapshot> tasks = {task(1000, 0, 1, {8, 4}),
                                       task(1000, 1, 1, {7, 5})};
    std::vector<int> current = {-1, -1};
    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, d),
                                      boundary_robot(1, 8, atlas::kWest, d)};

    const OwnershipLedger L = OwnershipLedger::reconstruct(2, current, tasks);
    check(!L.consistent(), "dupid: duplicate task id makes the ledger inconsistent");
    // The ledger never locks two robots to the same task id (the root cause).
    const bool locks_collide = L.robot_locked_task()[0] != -1 &&
                               L.robot_locked_task()[0] == L.robot_locked_task()[1];
    check(!locks_collide, "dupid: ledger never locks two robots to one task id");

    const std::vector<int> out = sched.assign(robots, current, tasks);
    check(out.size() == 2, "dupid: length");
    const bool out_dup = out[0] != -1 && out[0] == out[1];
    check(!out_dup, "dupid: assign never returns a duplicate task id");
    check(sched.validate_schedule(out, tasks, L),
          "dupid: assign output passes its own validator");
}

// ---- rotation offset stays deterministic and legal ---------------------------

void rotation_offset_valid() {
    const std::vector<int> map(16, 0);  // 4x4 open
    const OrientedTopology t = build_topo(4, 4, map);
    const int d = 3;
    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, d),
                                      boundary_robot(1, 5, atlas::kEast, d),
                                      boundary_robot(2, 10, atlas::kEast, d)};
    std::vector<TaskSnapshot> tasks = {task(80, -1, 0, {6}), task(81, -1, 0, {9})};
    std::vector<int> current = {-1, -1, -1};
    const OwnershipLedger L = OwnershipLedger::reconstruct(3, current, tasks);

    for (int off = 0; off < 4; ++off) {
        SchedulerParams p;
        p.rotation_offset = off;
        const GreedyScheduler sched(t, p);
        const std::vector<int> a = sched.assign(robots, current, tasks);
        const std::vector<int> b = sched.assign(robots, current, tasks);
        check(a == b, "rotation: deterministic for a fixed offset");
        check(sched.validate_schedule(a, tasks, L), "rotation: output valid");
        const int assigned = static_cast<int>(
            std::count_if(a.begin(), a.end(), [](int x) { return x != -1; }));
        check(assigned == 2, "rotation: both tasks assigned regardless of offset");
    }
}

}  // namespace

int main() {
    vector_length();
    deadline_bounds_free_assignment();
    validator_rejects_and_accepts();
    validator_opened_lock();
    unopened_reassignment_legal();
    ledger_classification();
    ledger_inconsistent_conservative();
    assign_preserves_opened_lock();
    first_leg_targets_next_errand();
    orientation_and_commit_affect_first_leg();
    unreachable_handling();
    deterministic_repeat();
    property_always_valid();
    duplicate_task_id_conservative();
    rotation_offset_valid();

    if (g_fail != 0) {
        std::fprintf(stderr, "scheduler_legality: FAILED (%d of %d checks failed)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("scheduler_legality: OK (%d checks)\n", g_checks);
    return 0;
}
