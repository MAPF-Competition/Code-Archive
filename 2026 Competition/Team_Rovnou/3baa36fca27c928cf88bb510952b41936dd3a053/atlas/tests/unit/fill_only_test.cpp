// RED -- THE GREEDY OPTIMISES OVER A CANDIDATE SET THE PUBLISHER STRUCTURALLY CANNOT PUBLISH.
// Framework-FREE: stdlib + atlas headers only.
//
// controller_runtime.cpp:244 says, of the call it is about to make:
//
//     "The greedy assign above fills only the slots that are -1"
//
// It does not. `free_robots()` is every UNLOCKED robot (ownership_ledger.cpp:144), so a robot
// already holding a TENTATIVE task runs through the greedy too -- and its pick still consumes a
// task in `claimed[]` -- and then SchedulePatch throws the proposal away, because a robot whose
// observed slot is not -1 is ineligible for a change (schedule_patch.cpp:56). A proposal that can
// never be published still eats a task that could have been.
//
// And `available_task_indices()` is Available UNION Tentative (ownership_ledger.cpp:138), while the
// publisher can only publish Available (schedule_patch.cpp:61). So the greedy hands an unassigned
// robot a task ANOTHER robot holds, there is no fallback to the next-best candidate
// (greedy_scheduler.cpp:363 keeps one `best_ti` and stops), and the robot is left at -1.
//
// A 3000-tick remote maze run (build c08a40f, GCC 11.4.0) printed the size of it:
//
//   [ATLAS:SCHED] cycles=301 patch_entries=296 applied=296 skipped_build=3931 conserved=1
//                 skip_no_proposal_n=0 skip_already_assigned_n=2996
//                 skip_task_unavailable_n=935 skip_duplicate_claim_n=0
//                 skip_unknown_n=0 ledger_inconsistent_n=0
//
// 4,227 free robot-windows; 296 became assignments and 3,931 -- 93% -- were dropped at the build
// boundary, ALL OF THEM by these two failures and nothing else. The greedy never once dead-ended
// (no_proposal=0), no observation was ever inconsistent, and the protected validator rejected
// nothing. Agent 12 sat unassigned for 178 ticks six cells from an available task, in a maze whose
// 666 free cells are one connected component, because every window it was handed agent 27's task
// and dropped.
//
// So the fill-only arm's greedy runs over THE ROBOTS AND TASKS THE PUBLISHER CAN ACTUALLY PUBLISH:
// robots whose slot is -1, and tasks that are Available. The comment becomes true, the two skips
// become STRUCTURALLY IMPOSSIBLE (which is what the counters must show), and existing owners are
// preserved -- moving a tentative task is REASSIGNMENT, a transactional path that already exists
// and is not this.
//
// DEFAULT-OFF. This test pins BOTH arms: the default must keep proposing the unpublishable task
// (unchanged behaviour, byte for byte), and only the gated arm may differ.
#include <algorithm>
#include <cstdio>
#include <vector>

#include "core/action.h"
#include "core/robot_state.h"
#include "core/task.h"
#include "map/map_view.h"
#include "map/oriented_topology.h"
#include "schedule/greedy_scheduler.h"
#include "schedule/ownership_ledger.h"
#include "schedule/schedule_patch.h"
#include "telemetry/sched_line.h"

namespace {

using atlas::Act;
using atlas::Deadline;
using atlas::GreedyScheduler;
using atlas::OrientedTopology;
using atlas::OwnershipLedger;
using atlas::PatchSkipReason;
using atlas::RobotState;
using atlas::SchedCounters;
using atlas::SchedulerParams;
using atlas::SchedulePatch;
using atlas::TaskSnapshot;
using atlas::TaskStatus;

int g_checks = 0;
int g_fail = 0;
void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "fill_only: FAIL: %s\n", what);
    }
}

// A 1x12 open corridor: every cell is one connected component, so NOTHING here is explained by
// unreachability -- exactly as in the maze, whose 666 free cells are one component.
//
// It is a NAMED LOCAL, never a temporary: GreedyScheduler holds `const OrientedTopology&`
// (greedy_scheduler.h:238), so `GreedyScheduler(corridor(), p)` binds to a temporary that dies at
// the end of the full expression and every route it then computes reads freed memory. The first
// draft of this file did exactly that -- and it did not crash. It quietly returned -1 for every
// robot, and the DEFAULT arm's assertion failed, which is the only reason it was caught.
OrientedTopology corridor() {
    return OrientedTopology::build(atlas::MapView::validated(1, 12, std::vector<int>(12, 0)));
}
RobotState at(int id, int cell) {
    return RobotState(id, cell, /*ori=*/0, Act::NA, 0, /*counter_max=*/1, 0, 0, false, 0);
}

// THE MAZE TICK-2009 SHAPE.
//
//   cell:   0  1  2  3  4  5  6  7  8  9 10 11
//           r1       r3          t_far        t_near is at cell 3, t_far at cell 9
//
//   r1  free, UNASSIGNED at cell 0.
//   r3  free, holds TENTATIVE task 233 whose errand is at cell 4 -- two cells away.  <-- agent 27
//   t208 (id 208) is AVAILABLE, errand at cell 9 -- nine cells away.
//
// The greedy's ETA for r1 prefers 233 (nearer) over 208. 233 is r3's. The publisher can only
// publish Available. So r1 gets NOTHING -- with 208 sitting there, unclaimed, reachable.
struct Maze2009 {
    std::vector<RobotState> robots{at(0, 0), at(1, 2)};   // r0 = "agent 12", r1 = "agent 27"
    std::vector<TaskSnapshot> tasks{
        // id, reveal, assigned_robot, next_errand_index, ordered_locations
        TaskSnapshot(233, 0, /*assigned=*/1, /*unopened=*/0, {4}),   // TENTATIVE, r1 holds it
        TaskSnapshot(208, 0, /*assigned=*/-1, /*unopened=*/0, {9}),  // AVAILABLE, nobody holds it
    };
    std::vector<int> current{-1, 233};   // r0 unassigned; r1 tentatively holds 233

    const OrientedTopology topo = corridor();   // OWNED: the scheduler only borrows it

    std::vector<int> greedy(bool fill_only) const {
        SchedulerParams p;
        p.candidate_cap = 8;
        p.fill_only = fill_only;
        const GreedyScheduler s(topo, p);
        return s.assign(robots, current, tasks, Deadline::unlimited());
    }
    SchedulePatch patch(const std::vector<int>& proposed) const {
        const OwnershipLedger L = OwnershipLedger::reconstruct(2, current, tasks);
        return SchedulePatch::build(proposed, L, tasks, current, /*generation=*/1);
    }
};

// The fixture must actually be the trap, or it proves nothing about the trap.
void test_the_fixture_is_the_trap() {
    const Maze2009 m;
    const OwnershipLedger L = OwnershipLedger::reconstruct(2, m.current, m.tasks);
    check(L.consistent(), "the observation is well-formed: this is a WORKING scheduler failing");
    check(L.robot_is_free(0) && L.robot_is_free(1),
          "both robots are FREE -- neither has OPENED a task. That is the whole trouble: 'free' "
          "and 'unassigned' are different things and the greedy only knows the first");
    check(L.task_status()[0] == TaskStatus::Tentative, "233 is r1's, unopened");
    check(L.task_status()[1] == TaskStatus::Available, "208 is nobody's");
    check(L.available_task_indices().size() == 2,
          "and the candidate pool the greedy is handed contains BOTH -- including the one that "
          "cannot be published");
}

void test_the_default_arm_still_strands_the_robot() {
    const Maze2009 m;
    const std::vector<int> g = m.greedy(/*fill_only=*/false);
    check(g[0] == 233,
          "DEFAULT: the greedy hands the unassigned robot the task the OTHER robot holds, because "
          "233's errand is nearer than 208's. This is the behaviour the default arm must KEEP -- a "
          "default that changed would make every committed evidence row incomparable");

    const SchedulePatch p = m.patch(g);
    check(p.entries().empty(),
          "and the publisher drops it, so the robot is published NOTHING. Not the next-best task. "
          "Nothing. 208 is Available, reachable, and unclaimed, and it goes to no one");

    SchedCounters c;
    c.fold(p, 0, 0, 0, true);
    check(c.skip_task_unavailable == 1, "r0 -> TaskUnavailable: 935 of these in the maze run");
    check(c.skip_already_assigned == 1,
          "and r1 -> AlreadyAssigned: it ran through the greedy despite holding a task, and its "
          "proposal was discarded. 2,996 of these in the maze run -- the LARGER half");
}

void test_the_fill_only_arm_publishes_the_available_task() {
    const Maze2009 m;
    const std::vector<int> g = m.greedy(/*fill_only=*/true);

    check(g[0] == 208,
          "FILL-ONLY: the unassigned robot is offered only what can be published, so it takes 208 "
          "-- the task that was there the whole time");
    check(g[1] == -1,
          "and the tentatively-assigned robot is not re-picked at all. Its slot in the greedy's "
          "vector is never read (SchedulePatch::build is the ONLY consumer, and it skips that "
          "robot), and its LIVE assignment is untouched, so its task stays its own. Moving a "
          "tentative task is REASSIGNMENT -- a transactional path that already exists, with its "
          "own gates. This is not it");

    const SchedulePatch p = m.patch(g);
    check(p.entries().size() == 1 && p.entries()[0].agent == 0 && p.entries()[0].proposed_task == 208,
          "one entry, and it is the one the publisher can publish");
}

// THE ENGAGEMENT ASSERT, pre-registered -- and it is NOT the one I first wrote.
//
// I claimed the ON arm must drive BOTH skip_task_unavailable_n AND skip_already_assigned_n to zero.
// This test refused. SchedulePatch::build enumerates every FREE robot (schedule_patch.cpp:41), and
// a robot holding a tentative task is free -- so it records an AlreadyAssigned skip for it no
// matter what the greedy did, or whether the greedy ran over it at all. That counter is a CENSUS OF
// TENTATIVE ROBOTS, not a count of a defect, and the ON arm cannot move it. The claim that its 2,996
// were 2,996 stolen tasks is also unproven: a tentative robot's best ETA is usually its OWN task,
// the nearest one, and claiming that back costs nobody anything. The counters cannot separate the
// two, and I should not have said they could.
//
// What IS structural: the greedy is no longer SHOWN a task the publisher cannot publish, so
// TaskUnavailable cannot occur. That is the defect -- 935 stranded robot-windows, agent 12's 178
// ticks -- and zero is the only value that proves the arm engaged.
void test_the_unpublishable_proposal_becomes_structurally_impossible() {
    const Maze2009 m;
    SchedCounters on;
    on.fold(m.patch(m.greedy(/*fill_only=*/true)), 1, 0, 0, true);
    SchedCounters off;
    off.fold(m.patch(m.greedy(/*fill_only=*/false)), 0, 0, 0, true);

    check(on.skip_task_unavailable == 0,
          "ENGAGEMENT: skip_task_unavailable_n == 0. The greedy can no longer propose a task the "
          "publisher cannot publish, because it is no longer shown one. Not smaller: ZERO");
    check(off.skip_task_unavailable == 1, "and the default arm still commits it, so this discriminates");

    check(on.entries == 1 && off.entries == 0,
          "AND IT MUST ACTUALLY FILL SOMEBODY. An arm that engages and publishes no more assignments "
          "than the default has changed nothing worth measuring -- patch_entries is the mechanism's "
          "own output and it must rise");

    check(on.skip_already_assigned == 1 && off.skip_already_assigned == 1,
          "while the AlreadyAssigned census is UNCHANGED: the publisher still enumerates the "
          "tentative robot and still declines to change it. It was never the greedy's to fix");
    check(on.skip_no_proposal == 0,
          "and the tentative robot -- which the fill-only greedy never even considered -- is NOT "
          "reported as a dead end. schedule_patch.cpp asks eligibility BEFORE proposal, so a robot "
          "that may not be changed can never be miscounted as one the greedy failed to serve");
}

// A robot that is genuinely stuck must still be able to dead-end. Driving the two skips to zero by
// making the greedy propose SOMETHING for everyone would be a different bug wearing this fix's
// clothes -- so NoProposal must still be reachable.
void test_a_dead_end_is_still_a_dead_end() {
    // A robot alone with no tasks at all.
    const std::vector<RobotState> robots{at(0, 0)};
    const std::vector<TaskSnapshot> tasks{
        TaskSnapshot(1, 0, /*assigned=*/-1, /*FINISHED=*/1, {5}),
    };
    const std::vector<int> current{-1};
    const OrientedTopology topo = corridor();
    SchedulerParams p;
    p.fill_only = true;
    const GreedyScheduler s(topo, p);
    const std::vector<int> g = s.assign(robots, current, tasks, Deadline::unlimited());
    check(g[0] == -1, "no schedulable task, so no proposal");

    const OwnershipLedger L = OwnershipLedger::reconstruct(1, current, tasks);
    SchedCounters c;
    c.fold(SchedulePatch::build(g, L, tasks, current, 1), 0, 0, 0, true);
    check(c.skip_no_proposal == 1,
          "and it is reported as a DEAD END, not silently. If this fix made NoProposal unreachable "
          "it would be hiding the very failure it was built to expose");
}

// Locked robots were never in the patch's scope and must not enter it now.
void test_a_locked_robot_is_untouched_in_both_arms() {
    const std::vector<RobotState> robots{at(0, 0), at(1, 6)};
    const std::vector<TaskSnapshot> tasks{
        TaskSnapshot(500, 0, /*assigned=*/1, /*OPENED=*/1, {6, 9}),  // r1 has opened it: LOCKED
        TaskSnapshot(208, 0, /*assigned=*/-1, 0, {3}),               // Available
    };
    const std::vector<int> current{-1, 500};

    const OrientedTopology topo = corridor();
    for (const bool fill_only : {false, true}) {
        SchedulerParams p;
        p.fill_only = fill_only;
        const GreedyScheduler s(topo, p);
        const std::vector<int> g = s.assign(robots, current, tasks, Deadline::unlimited());
        check(g[1] == 500,
              "AN OPENED TASK STAYS WITH ITS ROBOT IN BOTH ARMS. The 2026 lock predicate is the one "
              "rule Atlas may never break, and a candidate-set change is not licence to break it");
        check(g[0] == 208, "and the unassigned robot still gets the available task");
    }
}

}  // namespace

int main() {
    test_the_fixture_is_the_trap();
    test_the_default_arm_still_strands_the_robot();
    test_the_fill_only_arm_publishes_the_available_task();
    test_the_unpublishable_proposal_becomes_structurally_impossible();
    test_a_dead_end_is_still_a_dead_end();
    test_a_locked_robot_is_untouched_in_both_arms();

    if (g_fail != 0) {
        std::fprintf(stderr, "fill_only: %d/%d FAILED\n", g_fail, g_checks);
        return 1;
    }
    std::printf("fill_only: %d checks, 0 failures\n", g_checks);
    return 0;
}
