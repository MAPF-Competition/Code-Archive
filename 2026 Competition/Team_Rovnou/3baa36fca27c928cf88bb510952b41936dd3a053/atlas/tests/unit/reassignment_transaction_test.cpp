// S0e RED -- TRANSACTIONAL UNOPENED-TASK REASSIGNMENT.
// Framework-FREE: standard library + atlas headers only.
//
// THE GAP THIS CLOSES. Atlas's SchedulePatch writes a slot only when the accepted entry is -1 --
// a robot that was FREE and UNASSIGNED. It can therefore never MOVE a tentative task from one
// robot to another, and Atlas has no publication path for reassignment at all. The scheduler's
// ownership ledger already understands tentative (assigned-but-unopened) ownership; the ledger
// knows, the patch cannot say it. S0e is the sentence, not a new opinion.
//
// AND IT IS A TRANSACTION, NOT TWO PATCHES. That is the whole design, and the reason is in the
// protected framework, not in taste: TaskManager rejects a schedule in which one task is held by
// two agents, or an OPENED task changes hands. A sequence of per-agent writes can pass through an
// intermediate state that is exactly that -- one task in two slots for the duration of a single
// write -- and the vector the planner reads is whatever the sequence happened to be at. A final
// vector that would have been legal does not make an illegal path to it legal, because the planner
// reads the path.
//
// So: ONE immutable transaction, validated against ONE fresh snapshot, applied to a whole-fleet
// vector, all or nothing. A stale slot, a task that opened while the scheduler was thinking, a
// duplicate, or a suffix identity that has moved rejects the ENTIRE transaction and leaves the old
// accepted generation exactly as it was.
//
// WHAT THIS FILE PINS:
//   1. A tentative task MOVES -- which SchedulePatch cannot do at all.
//   2. A SWAP is one transaction. Two robots exchanging tentative tasks passes through a duplicate
//      in every per-slot ordering; only a whole-vector publication can express it.
//   3. THE OPENED RACE FAILS CLOSED. The framework opens tasks on its own thread while the
//      scheduler computes. A task that reached idx_next_loc > 0 in that window may never move, and
//      finding one rejects the WHOLE transaction -- not just its own entry.
//   4. A STALE GENERATION FAILS CLOSED.
//   5. A DUPLICATE FAILS CLOSED, even when every individual entry looks sound.
//   6. A MOVED SUFFIX IDENTITY FAILS CLOSED. If the released robot's residual or plan generation
//      is not what the transaction was built against, its unstarted suffix cannot be proven
//      replaceable, and the transaction is ineligible.
//   7. AND A REJECTION CHANGES NOTHING. The old accepted vector survives byte-for-byte.
#include <cstdio>
#include <vector>

#include "core/task.h"
#include "schedule/ownership_ledger.h"
#include "schedule/reassignment_transaction.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

// A task with one errand. `opened` moves idx_next_loc off 0 -- which is the whole eligibility test.
atlas::TaskSnapshot task(int id, int owner, bool opened) {
    return atlas::TaskSnapshot(id, 0, owner, opened ? 1 : 0, {10 + id, 20 + id});
}

// The identity of a robot's unstarted suffix: the residual it is holding and the plan generation
// that produced it. If either has moved since the transaction was built, the suffix the transaction
// intends to replace is not the suffix the robot is holding.
atlas::RobotSuffixIdentity suffix(int robot, std::uint64_t digest, long long plan_gen) {
    return atlas::RobotSuffixIdentity{robot, digest, plan_gen};
}

// ------------------------------------------------------------------------ 1. THE MOVE ITSELF --
void test_a_tentative_task_moves() {
    // Two robots. Robot 0 tentatively holds task 0; robot 1 holds nothing. The scheduler decides
    // robot 1 is the better owner -- and SchedulePatch cannot say so, because slot 0 is not -1.
    const std::vector<int> accepted = {0, -1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, 0, false)};

    const atlas::UnopenedReassignmentTransaction tx =
        atlas::UnopenedReassignmentTransaction::build(
            /*generation=*/7,
            /*releases=*/{{0, 0, 0}},
            /*claims=*/{{1, 0, -1}},
            /*expected_tasks=*/{{0, 0, 0}},
            /*suffixes=*/{suffix(0, 0xABCD, 3)});

    std::vector<int> live = accepted;
    const atlas::ReassignResult r = tx.apply(live, /*fresh_generation=*/7, tasks, accepted,
                                             /*fresh_suffixes=*/{suffix(0, 0xABCD, 3)});

    check(r.reject == atlas::ReassignReject::None, "the transaction validates");
    check(r.applied, "and it is applied");
    check(live.size() == 2 && live[0] == -1 && live[1] == 0,
          "THE TASK MOVED: robot 0 released it and robot 1 claimed it, in ONE publication. "
          "SchedulePatch can express neither half -- it only ever writes a slot that was -1");
}

// ---------------------------------------------------- 2. A SWAP IS ONE TRANSACTION, OR NOTHING --
void test_a_swap_is_one_transaction() {
    // Robot 0 holds task 0; robot 1 holds task 1. The scheduler wants them exchanged.
    //
    // THERE IS NO LEGAL ORDER OF PER-SLOT WRITES. Write robot 0's slot first and task 1 is in two
    // slots; write robot 1's first and task 0 is. The protected TaskManager rejects exactly that
    // ("task is already assigned by the second agent at the same time"), and the planner reads the
    // vector between the two writes. Only a whole-vector publication can express a swap.
    const std::vector<int> accepted = {0, 1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, 0, false), task(1, 1, false)};

    const atlas::UnopenedReassignmentTransaction tx =
        atlas::UnopenedReassignmentTransaction::build(
            7, {{0, 0, 0}, {1, 1, 1}}, {{0, 1, 0}, {1, 0, 1}},
            {{0, 0, 0}, {1, 0, 1}},
            {suffix(0, 0x1, 3), suffix(1, 0x2, 3)});

    std::vector<int> live = accepted;
    const atlas::ReassignResult r =
        tx.apply(live, 7, tasks, accepted, {suffix(0, 0x1, 3), suffix(1, 0x2, 3)});

    check(r.reject == atlas::ReassignReject::None && r.applied, "the swap validates and applies");
    check(live[0] == 1 && live[1] == 0,
          "THE SWAP HAPPENED AS ONE PUBLICATION. Every per-slot ordering of it passes through a "
          "state the protected validator rejects -- one task in two agents' hands -- and the "
          "planner reads that state. A final vector that would have been legal does not make an "
          "illegal path to it legal");
}

// -------------------------------------------------------------- 3. THE OPENED RACE FAILS CLOSED --
void test_a_task_that_opened_rejects_the_whole_transaction() {
    // The scheduler proposes moving task 0 AND task 1. While it was thinking, the framework's own
    // thread OPENED task 1 -- its robot took the first step of its errand. An opened task may never
    // change hands (TaskManager: "task is already opened by other agent"), and it is not this
    // entry's problem alone: the transaction is one sentence, and one false clause makes it false.
    const std::vector<int> accepted = {0, 1, -1, -1};
    const std::vector<atlas::TaskSnapshot> fresh = {task(0, 0, false),
                                                    task(1, 1, /*opened=*/true)};

    const atlas::UnopenedReassignmentTransaction tx =
        atlas::UnopenedReassignmentTransaction::build(
            7, {{0, 0, 0}, {1, 1, 1}}, {{2, 0, -1}, {3, 1, -1}},
            {{0, 0, 0}, {1, 0, 1}},          // built when BOTH were still unopened
            {suffix(0, 0x1, 3), suffix(1, 0x2, 3)});

    std::vector<int> live = accepted;
    const atlas::ReassignResult r =
        tx.apply(live, 7, fresh, accepted, {suffix(0, 0x1, 3), suffix(1, 0x2, 3)});

    check(r.reject == atlas::ReassignReject::TaskOpened,
          "a task that OPENED between build and publication rejects the transaction");
    check(!r.applied, "and nothing is applied");
    check(live == accepted,
          "AND THE OLD ACCEPTED VECTOR SURVIVES BYTE FOR BYTE -- including task 0's move, which "
          "was perfectly legal on its own. Publishing the legal half is a PARTIAL publication, and "
          "the contract forbids it: the transaction is the unit, not the entry");
}

// ------------------------------------------------------------ 4 + 5. STALE, AND DUPLICATE --
void test_a_stale_generation_fails_closed() {
    const std::vector<int> accepted = {0, -1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, 0, false)};
    const atlas::UnopenedReassignmentTransaction tx =
        atlas::UnopenedReassignmentTransaction::build(
            /*generation=*/7, {{0, 0, 0}}, {{1, 0, -1}}, {{0, 0, 0}}, {suffix(0, 0x1, 3)});

    std::vector<int> live = accepted;
    const atlas::ReassignResult r =
        tx.apply(live, /*fresh_generation=*/8, tasks, accepted, {suffix(0, 0x1, 3)});

    check(r.reject == atlas::ReassignReject::StaleGeneration,
          "a transaction built against generation 7 may not publish onto generation 8");
    check(live == accepted, "and the accepted vector is untouched");
}

void test_a_slot_that_moved_fails_closed() {
    // The main thread completed robot 0's task while the scheduler was thinking, so its live slot
    // is now -1 -- not the 0 the transaction expects. The release is against a task the robot no
    // longer holds.
    const std::vector<int> built_against = {0, -1};
    const std::vector<int> now = {-1, -1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, -1, false)};

    const atlas::UnopenedReassignmentTransaction tx =
        atlas::UnopenedReassignmentTransaction::build(
            7, {{0, 0, 0}}, {{1, 0, -1}}, {{0, 0, 0}}, {suffix(0, 0x1, 3)});

    std::vector<int> live = now;
    const atlas::ReassignResult r = tx.apply(live, 7, tasks, now, {suffix(0, 0x1, 3)});

    check(r.reject == atlas::ReassignReject::SlotMismatch,
          "a source slot that no longer equals its expected value rejects the transaction");
    check(live == now, "and the live vector is untouched");
    (void)built_against;
}

void test_a_duplicate_fails_closed() {
    // Two claims on the SAME task. Every entry looks sound in isolation; the vector they produce
    // is one the protected validator would reject outright.
    const std::vector<int> accepted = {0, -1, -1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, 0, false)};

    const atlas::UnopenedReassignmentTransaction tx =
        atlas::UnopenedReassignmentTransaction::build(
            7, {{0, 0, 0}}, {{1, 0, -1}, {2, 0, -1}}, {{0, 0, 0}}, {suffix(0, 0x1, 3)});

    std::vector<int> live = accepted;
    const atlas::ReassignResult r = tx.apply(live, 7, tasks, accepted, {suffix(0, 0x1, 3)});

    check(r.reject == atlas::ReassignReject::Duplicate,
          "TWO ROBOTS CANNOT HOLD ONE TASK. Each entry passes on its own; the VECTOR does not, and "
          "the vector is what the framework validates");
    check(live == accepted, "and the accepted vector is untouched");
}

// ------------------------------------------------------ 6. A MOVED SUFFIX IDENTITY FAILS CLOSED --
void test_a_moved_suffix_identity_fails_closed() {
    // The transaction intends to replace robot 0's unstarted suffix -- the actions its released
    // task generated. But robot 0's residual has changed since the transaction was built: the
    // suffix it is holding is not the suffix the transaction was reasoning about, and there is no
    // longer any proof that replacing it is safe. §6.4.2: if the replacement cannot be proven for
    // EVERY affected robot, reassignment is ineligible for that window.
    const std::vector<int> accepted = {0, -1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, 0, false)};

    const atlas::UnopenedReassignmentTransaction tx =
        atlas::UnopenedReassignmentTransaction::build(
            7, {{0, 0, 0}}, {{1, 0, -1}}, {{0, 0, 0}}, {suffix(0, /*digest=*/0xAAAA, 3)});

    std::vector<int> live = accepted;
    const atlas::ReassignResult r =
        tx.apply(live, 7, tasks, accepted, {suffix(0, /*digest=*/0xBBBB, 3)});

    check(r.reject == atlas::ReassignReject::SuffixMismatch,
          "the robot's residual moved: the suffix this transaction meant to replace is not the "
          "suffix the robot is holding, and there is no proof left that replacing it is safe");
    check(live == accepted, "and the accepted vector is untouched");

    // The same, when only the PLAN GENERATION has moved.
    std::vector<int> live2 = accepted;
    const atlas::ReassignResult r2 =
        tx.apply(live2, 7, tasks, accepted, {suffix(0, 0xAAAA, /*plan_gen=*/4)});
    check(r2.reject == atlas::ReassignReject::SuffixMismatch,
          "and a plan generation that moved is the same failure: a newer plan may already have "
          "staged actions for the task we are about to take away");
}

// --------------------------------------------- AND AN OPENED TASK MAY NOT BE RELEASED AT ALL --
void test_only_unopened_tasks_are_eligible() {
    // Not a race this time: the transaction was BUILT against a task that is already open. That is
    // a scheduler bug, and it must not reach the framework -- TaskManager would record a schedule
    // error, and a schedule error invalidates every number the run produces.
    const std::vector<int> accepted = {0, -1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, 0, /*opened=*/true)};

    const atlas::UnopenedReassignmentTransaction tx =
        atlas::UnopenedReassignmentTransaction::build(
            7, {{0, 0, 0}}, {{1, 0, -1}}, {{0, /*next_errand_index=*/1, 0}},
            {suffix(0, 0x1, 3)});

    std::vector<int> live = accepted;
    const atlas::ReassignResult r = tx.apply(live, 7, tasks, accepted, {suffix(0, 0x1, 3)});

    check(r.reject == atlas::ReassignReject::TaskOpened,
          "ONLY idx_next_loc == 0 IS ELIGIBLE. An opened task is the robot's, and the framework "
          "says so; a transaction that proposes otherwise is refused here rather than becoming a "
          "schedule error there");
    check(live == accepted, "and the accepted vector is untouched");
}

}  // namespace

int main() {
    test_a_tentative_task_moves();
    test_a_swap_is_one_transaction();
    test_a_task_that_opened_rejects_the_whole_transaction();
    test_a_stale_generation_fails_closed();
    test_a_slot_that_moved_fails_closed();
    test_a_duplicate_fails_closed();
    test_a_moved_suffix_identity_fails_closed();
    test_only_unopened_tasks_are_eligible();

    if (failures != 0) {
        std::printf("reassignment_transaction_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("reassignment_transaction_test: OK\n");
    return 0;
}
