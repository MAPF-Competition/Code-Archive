// R1 unit test -- guarded SchedulePatch publication (recovery §4.4; defect D1).
// Framework-FREE: compiles with -I<atlas> only. No ../inc, no boost, no ../src.
//
// It pins the D1 fix at the value level: the bridge must translate a snapshot-
// relative greedy assignment into a MINIMAL patch applied to the LIVE shared
// schedule vector, and it must NEVER
//   * rewrite the whole vector (locked/tentative/unrelated entries are untouched);
//   * restore a task the protected main thread cleared during the async window
//     (a completed task's slot stays -1 even though the stale proposal names it);
//   * move an opened (locked) task or reassign a tentative one;
//   * publish a task that is not Available (revealed, unopened, unassigned) in the
//     observation, nor the same task to two agents.
//
// The five commit-rule clauses (recovery §4.4) are each exercised:
//   1. only agents that were FREE and unassigned in the observation get a change;
//   2. the live shared entry must still equal expected_current_task at apply time;
//   3. the proposed task must still be revealed + unallocated (Available) here;
//   4. no other accepted entry may claim the same task;
//   5. a task already present live (a lock the main thread kept) is never dup'd.
#include <cstdio>
#include <thread>
#include <utility>
#include <vector>

#include "core/task.h"
#include "schedule/ownership_ledger.h"
#include "schedule/schedule_patch.h"

namespace {

using atlas::OwnershipLedger;
using atlas::PatchApplyResult;
using atlas::PatchSkipReason;
using atlas::SchedulePatch;
using atlas::SchedulePatchEntry;
using atlas::TaskSnapshot;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "schedule_patch: FAIL: %s\n", what);
    }
}

// A revealed task fixture. next_errand_index 0 == unopened; >0 == opened/locked.
TaskSnapshot task(int id, int assigned_robot, int next_errand_index,
                  std::vector<int> locs) {
    return TaskSnapshot(id, /*reveal_tick=*/0, assigned_robot, next_errand_index,
                        std::move(locs));
}

int count_skip(const SchedulePatch& p, PatchSkipReason r) {
    int n = 0;
    for (const auto& s : p.skips()) {
        if (s.second == r) ++n;
    }
    return n;
}

bool has_entry_for(const SchedulePatch& p, int agent, int task_id) {
    for (const SchedulePatchEntry& e : p.entries()) {
        if (e.agent == agent && e.proposed_task == task_id) return true;
    }
    return false;
}

}  // namespace

int main() {
    // A shared observation used by most scenarios:
    //   robot 2 is LOCKED to opened task 12; robots 0,1,3 are free and unassigned.
    //   tasks 10, 11 are Available (unopened, unassigned); task 12 is opened.
    const std::vector<TaskSnapshot> tasks = {
        task(10, /*assigned=*/-1, /*next=*/0, {5}),
        task(11, /*assigned=*/-1, /*next=*/0, {8}),
        task(12, /*assigned=*/2, /*next=*/1, {6, 7}),  // opened -> locked to r2
    };
    const std::vector<int> observed_current = {-1, -1, 12, -1};
    const OwnershipLedger ledger =
        OwnershipLedger::reconstruct(4, observed_current, tasks);
    check(ledger.consistent(), "fixture ledger is consistent");
    check(!ledger.robot_is_free(2), "robot 2 is locked (not free)");
    check(ledger.robot_is_free(0) && ledger.robot_is_free(1) &&
              ledger.robot_is_free(3),
          "robots 0,1,3 are free");

    // Greedy (snapshot-relative) proposal: free 0->10, 1->11, keep lock 2->12,
    // no reachable task for 3.
    const std::vector<int> proposed = {10, 11, 12, -1};
    const long long gen = 7;

    // --- Scenario A: happy path (live == observation) ------------------------
    {
        const SchedulePatch p =
            SchedulePatch::build(proposed, ledger, tasks, observed_current, gen);
        check(p.generation() == gen, "A: generation carried");
        // Only the two free+unassigned robots with an Available proposal are
        // patch candidates; the locked robot and the no-proposal robot are not.
        check(p.entries().size() == 2, "A: exactly two apply candidates");
        check(has_entry_for(p, 0, 10), "A: entry robot0->task10");
        check(has_entry_for(p, 1, 11), "A: entry robot1->task11");

        std::vector<int> live = observed_current;  // {-1,-1,12,-1}
        const PatchApplyResult r = p.apply(live);
        check(r.applied == 2, "A: two entries applied");
        check(live[0] == 10, "A: robot0 published task10");
        check(live[1] == 11, "A: robot1 published task11");
        check(live[2] == 12, "A: robot2 lock untouched");
        check(live[3] == -1, "A: robot3 stays unassigned");
    }

    // --- Scenario B (T1): task 12 COMPLETED during the async window ----------
    // Main thread finished task 12 and reset robot 2's live slot to -1. The
    // STALE proposal still names 12 for robot 2. The patch must NOT reintroduce
    // it: robot 2 stays -1, while the disjoint free robots still get valid work.
    {
        const SchedulePatch p =
            SchedulePatch::build(proposed, ledger, tasks, observed_current, gen);
        std::vector<int> live = {-1, -1, -1, -1};  // 12 completed -> r2 cleared
        const PatchApplyResult r = p.apply(live);
        check(live[2] == -1, "B: completed task 12 NOT reintroduced at robot2");
        check(live[0] == 10 && live[1] == 11, "B: disjoint free robots still assigned");
        check(r.applied == 2, "B: two valid new assignments applied");
    }

    // --- Scenario C (rule 2): live entry changed since observation -----------
    // Robot 1's live slot differs from expected (-1); its patch entry must be
    // skipped as stale, leaving the live value untouched. Robot 0 still applies.
    {
        const SchedulePatch p =
            SchedulePatch::build(proposed, ledger, tasks, observed_current, gen);
        std::vector<int> live = {-1, 999, 12, -1};
        const PatchApplyResult r = p.apply(live);
        check(live[1] == 999, "C: stale live value at robot1 left untouched");
        check(r.skipped_stale >= 1, "C: one stale skip recorded");
        check(live[0] == 10, "C: robot0 still applied");
    }

    // --- Scenario D (rule 4): duplicate task in the proposal -----------------
    // Two free robots proposed the SAME task; only one may claim it.
    {
        const std::vector<int> dup_proposed = {10, 10, 12, -1};
        const SchedulePatch p =
            SchedulePatch::build(dup_proposed, ledger, tasks, observed_current, gen);
        check(p.entries().size() == 1, "D: duplicate collapses to one entry");
        check(count_skip(p, PatchSkipReason::DuplicateClaim) == 1,
              "D: duplicate claim recorded as a skip");
        std::vector<int> live = observed_current;
        p.apply(live);
        const bool exactly_one = (live[0] == 10) != (live[1] == 10);
        check(exactly_one, "D: task10 published to exactly one of robot0/robot1");
    }

    // --- Scenario E (rule 3): proposed task is not Available ------------------
    // A free robot proposed a locked task (12) and another proposed a task id
    // absent from the pool (999). Neither is publishable.
    {
        const std::vector<int> bad_proposed = {12, 999, 12, -1};
        const SchedulePatch p =
            SchedulePatch::build(bad_proposed, ledger, tasks, observed_current, gen);
        check(p.entries().empty(), "E: no unpublishable task becomes an entry");
        check(count_skip(p, PatchSkipReason::TaskUnavailable) == 2,
              "E: both unavailable proposals recorded");
        std::vector<int> live = observed_current;
        p.apply(live);
        check(live[0] == -1 && live[1] == -1, "E: robots 0,1 left unassigned");
        check(live[2] == 12, "E: robot2 lock untouched");
    }

    // --- Scenario F1 (finding 2): concurrent disjoint-slot apply --------------
    // apply() writes ONLY free+unassigned slots (robots 0,1); the protected main
    // thread clears ONLY finishing (locked) slots -- here robot 2's opened task 12.
    // The slot sets are disjoint, and apply() reads no slot the main thread writes
    // (it does not scan the whole live vector), so running them concurrently is a
    // race on distinct elements only. Verify no torn outcome across many real-thread
    // interleavings.
    {
        const SchedulePatch p =
            SchedulePatch::build(proposed, ledger, tasks, observed_current, gen);
        bool all_consistent = true;
        for (int iter = 0; iter < 4000 && all_consistent; ++iter) {
            std::vector<int> live = observed_current;  // {-1,-1,12,-1}
            std::thread apply_thread([&] { p.apply(live); });  // writes free slots 0,1
            std::thread main_thread([&] { live[2] = -1; });     // clears locked slot 2
            apply_thread.join();
            main_thread.join();
            if (!(live[0] == 10 && live[1] == 11 && live[2] == -1 && live[3] == -1)) {
                all_consistent = false;
            }
        }
        check(all_consistent,
              "F1: concurrent apply(free slots) vs main clear(locked slot): no torn slot");
    }

    // --- Scenario F2 (finding 1): the PUBLISHED vector is built race-free ------
    // The bridge fix builds the routed vector from the snapshot's DEEP-COPIED accepted
    // schedule (`observed_current` here) plus the same guarded patch applied to a
    // LOCAL copy -- it NEVER copies the shared live vector (the finding-1 full-vector
    // race). Model that: on one thread build `post_patch` from the snapshot copy AND
    // write the patch's free slots back to the live vector; on another thread the main
    // thread completes the locked task, clearing the live locked slot to -1. Over many
    // interleavings: (a) the published vector is deterministic -- it carries the frozen
    // lock (task 12) because it reads the snapshot copy, not the racy live slot; and
    // (b) the completion clear on the LIVE locked slot is never reintroduced (task 12
    // stays -1 live), while the free slots are still assigned. This is the value-level
    // proof that publishing no longer reads a slot the main thread writes.
    {
        const SchedulePatch p =
            SchedulePatch::build(proposed, ledger, tasks, observed_current, gen);
        bool all_consistent = true;
        for (int iter = 0; iter < 4000 && all_consistent; ++iter) {
            std::vector<int> live = observed_current;        // {-1,-1,12,-1}
            std::vector<int> post_patch = observed_current;  // race-free snapshot copy
            std::thread publish_thread([&] {
                p.apply(post_patch);  // routed vector, built from the SNAPSHOT copy
                p.apply(live);        // free-slot write-back to the shared live vector
            });
            std::thread main_thread([&] { live[2] = -1; });  // completion clears lock
            publish_thread.join();
            main_thread.join();
            const bool published_ok =
                (post_patch == std::vector<int>{10, 11, 12, -1});
            const bool live_ok = (live[0] == 10 && live[1] == 11 &&
                                  live[2] == -1 && live[3] == -1);
            if (!published_ok || !live_ok) all_consistent = false;
        }
        check(all_consistent,
              "F2: publish reads only the snapshot copy; live completion clear never "
              "reintroduced");
    }

    // --- Scenario G: never rewrites the whole vector -------------------------
    // Entries the patch does not target keep their exact incoming value.
    {
        const SchedulePatch p =
            SchedulePatch::build(proposed, ledger, tasks, observed_current, gen);
        std::vector<int> live = {-1, -1, 12, 42};  // r3 holds an arbitrary value
        p.apply(live);
        check(live[3] == 42, "G: non-targeted robot3 value preserved verbatim");
        check(live[2] == 12, "G: locked robot2 value preserved verbatim");
    }

    // --- Scenario H: telemetry counts add up ---------------------------------
    {
        const SchedulePatch p =
            SchedulePatch::build(proposed, ledger, tasks, observed_current, gen);
        // 2 entries + the free robot 3 had proposal -1 (NoProposal skip).
        check(count_skip(p, PatchSkipReason::NoProposal) == 1,
              "H: free robot with -1 proposal counted as NoProposal");
    }

    // --- Scenario I: apply_guarded re-qualifies against a FRESH observation ----
    // (owner 2nd review finding 2). The patch was built from the OLD observation
    // above (entries 0->10, 1->11). At plan time the observation is FRESH: task 10
    // has meanwhile been accepted by robot 3, so it is no longer Available; task 11
    // is still Available. The guarded compose must drop the stale 0->10 entry
    // (leaving robot 0's slot to the fresh truth) and still apply 1->11.
    {
        const SchedulePatch p =
            SchedulePatch::build(proposed, ledger, tasks, observed_current, gen);
        const std::vector<TaskSnapshot> fresh_tasks = {
            task(10, /*assigned=*/3, /*next=*/0, {5}),   // accepted elsewhere
            task(11, /*assigned=*/-1, /*next=*/0, {8}),  // still Available
            task(12, /*assigned=*/2, /*next=*/1, {6, 7}),
        };
        const std::vector<int> fresh_current = {-1, -1, 12, 10};
        const OwnershipLedger fresh_ledger =
            OwnershipLedger::reconstruct(4, fresh_current, fresh_tasks);
        std::vector<int> composed = fresh_current;
        const PatchApplyResult r =
            p.apply_guarded(composed, fresh_ledger, fresh_tasks);
        check(r.applied == 1, "I: only the still-Available entry applied");
        check(composed[0] == -1,
              "I: stale entry dropped -- task10 (accepted elsewhere) NOT routed");
        check(composed[1] == 11, "I: still-Available task11 applied to robot1");
        check(composed[3] == 10, "I: fresh observation's own slot untouched");
        check(r.skipped_stale >= 1, "I: the dropped entry is counted");
    }

    std::fprintf(stderr, "schedule_patch: %d checks, %d failures\n", g_checks,
                 g_fail);
    return g_fail == 0 ? 0 : 1;
}
