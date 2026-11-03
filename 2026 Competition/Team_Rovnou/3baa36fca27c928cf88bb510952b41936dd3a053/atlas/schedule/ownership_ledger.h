#pragma once
// atlas::OwnershipLedger -- the framework-free reconstruction of task/robot
// ownership from the accepted current schedule plus the revealed task snapshots
// (SCHEDULER.md 3.2; A0 slice node S1). It is rebuilt from scratch every planning
// call; it holds no cross-call state.
//
// It classifies each revealed task and each robot against the 2026 legality
// contract (SCHEDULER.md 2):
//   * Locked    -- an OPENED task (idx_next_loc > 0) and its one owning robot; the
//                  task is bound to that robot until completion.
//   * Tentative -- assigned but UNOPENED, and therefore still reassignable.
//   * Available -- revealed, unfinished, and not locked (includes tentatives);
//                  this is the pool a free robot may be (re)assigned from.
//   * Finished  -- every errand visited; not schedulable.
//   * Invalid   -- an opened task with no PROVABLE single owner, or duplicate
//                  ownership. The ledger never guesses a second owner.
// A robot is `free` when it does not own a Locked task.
//
// TWO ownership sources are reconciled: the accepted current schedule
// (robot -> task id) and each task's self-reported `assigned_robot`. When they
// agree, ownership is provable. When they contradict, or when an opened task has
// no owner, or when a robot would own two opened tasks, `consistent()` is false.
// The scheduler then emits a CONSERVATIVE legal schedule that preserves every
// PROVABLE opened (Locked) assignment and assigns -1 everywhere else; it does not
// invent an owner for an ambiguous opened task.
//
// The class body is a compact immutable view (accessors only); the non-trivial
// reconstruction lives in ownership_ledger.cpp (IMPLEMENTATION_PLAN 3.2).
#include <vector>

#include "core/task.h"

namespace atlas {

enum class TaskStatus { Available, Tentative, Locked, Finished, Invalid };

class OwnershipLedger {
public:
    // Rebuild ownership from `robot_count`, the accepted current schedule
    // (`current_assignment[r]` == task id or -1), and the revealed `tasks`. Pure
    // function of its inputs: identical inputs always yield an identical ledger.
    static OwnershipLedger reconstruct(int robot_count,
                                       const std::vector<int>& current_assignment,
                                       const std::vector<TaskSnapshot>& tasks);

    int robot_count() const { return robot_count_; }
    // False when any duplicate/missing/ambiguous ownership was detected. The
    // scheduler degrades to a conservative locks-only schedule when this is false.
    bool consistent() const { return consistent_; }

    // Per-task, parallel to the `tasks` vector passed to reconstruct().
    const std::vector<TaskStatus>& task_status() const { return task_status_; }
    // Per-task: the owning robot id when Locked, else -1.
    const std::vector<int>& locked_owner() const { return locked_owner_; }

    // Per-robot: the task id of the robot's Locked task, or -1 when free.
    const std::vector<int>& robot_locked_task() const { return robot_locked_task_; }
    bool robot_is_free(int robot) const {
        return robot >= 0 && robot < robot_count_ && robot_free_[robot] != 0;
    }

    // Ascending robot ids with no Locked task (candidates for greedy assignment).
    const std::vector<int>& free_robots() const { return free_robots_; }
    // Ascending indices into `tasks` for Available/Tentative tasks (the assignable
    // pool). Locked, Finished, and Invalid tasks are excluded.
    const std::vector<int>& available_task_indices() const {
        return available_task_indices_;
    }

    // ---- THE SETS THE PUBLISHER CAN ACTUALLY PUBLISH (the fill-only arm) ----------------
    // SchedulePatch changes the slot of a robot that was free AND UNASSIGNED, and only to a
    // task that was AVAILABLE (schedule_patch.cpp:56,61). The two sets above are strictly
    // WIDER than that on both axes, and the greedy has always optimised over the wider ones:
    //
    //   free_robots()            includes robots holding a TENTATIVE task. They run through
    //                            the greedy, consume a task in claimed[], and then have their
    //                            proposals discarded (AlreadyAssigned). 2,996 times in a
    //                            3000-tick maze run: a proposal that can never be published,
    //                            eating a task that could have been.
    //   available_task_indices() includes TENTATIVE tasks -- tasks another robot holds. The
    //                            greedy hands one to an unassigned robot whenever its ETA
    //                            wins, keeps a single best_ti with no fallback, and the
    //                            publisher drops it (TaskUnavailable), leaving the robot at
    //                            -1. 935 times in the same run -- 178 consecutive ticks for
    //                            one robot, six cells from a task nobody held.
    //
    // Those two accounted for ALL 3,931 build-time drops in that run: 93% of every free
    // robot-window, with no dead end (no_proposal=0), no inconsistent observation, and not one
    // rejection from the protected validator. controller_runtime.cpp:244 already claims the
    // greedy "fills only the slots that are -1". These are the sets that make that true.
    //
    // Moving a task off its tentative owner is REASSIGNMENT -- a transactional path that
    // exists, re-validates against a fresh snapshot, and has its own gates. It is not this.

    // Ascending robot ids that are free AND whose accepted slot was -1.
    const std::vector<int>& unassigned_free_robots() const {
        return unassigned_free_robots_;
    }
    // Ascending indices into `tasks` for AVAILABLE tasks only -- Tentative excluded.
    const std::vector<int>& publishable_task_indices() const {
        return publishable_task_indices_;
    }

private:
    OwnershipLedger() = default;

    int robot_count_ = 0;
    bool consistent_ = true;
    std::vector<TaskStatus> task_status_;
    std::vector<int> locked_owner_;
    std::vector<int> robot_locked_task_;
    std::vector<char> robot_free_;
    std::vector<int> free_robots_;
    std::vector<int> available_task_indices_;
    std::vector<int> unassigned_free_robots_;
    std::vector<int> publishable_task_indices_;
};

}  // namespace atlas
