// atlas::OwnershipLedger reconstruction (SCHEDULER.md 3.2). Framework-free:
// standard library plus atlas headers only.
//
// Ownership of each revealed task is resolved from TWO sources -- the accepted
// current schedule (robot -> task id) and the task's self-reported assigned_robot
// -- and the two must not contradict. A single provable owner locks an opened
// task; anything ambiguous (an opened task with no owner, contradictory sources,
// duplicate claims, a robot owning two opened tasks, a schedule entry naming a
// missing/finished task, or a duplicate task id in the pool) sets consistent()
// false so the scheduler degrades to a conservative locks-only schedule. The
// ledger never guesses a second owner for an opened task.
#include "schedule/ownership_ledger.h"

#include <algorithm>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace atlas {

OwnershipLedger OwnershipLedger::reconstruct(
    int robot_count, const std::vector<int>& current_assignment,
    const std::vector<TaskSnapshot>& tasks) {
    OwnershipLedger L;
    L.robot_count_ = robot_count;
    L.consistent_ = true;
    const int nt = static_cast<int>(tasks.size());
    L.task_status_.assign(nt, TaskStatus::Available);
    L.locked_owner_.assign(nt, -1);
    L.robot_locked_task_.assign(robot_count, -1);
    L.robot_free_.assign(robot_count, 1);

    // task id -> index; a duplicate id in the pool is a corrupt snapshot.
    std::unordered_map<int, int> id_to_index;
    id_to_index.reserve(static_cast<std::size_t>(nt) * 2 + 1);
    for (int i = 0; i < nt; ++i) {
        if (!id_to_index.emplace(tasks[i].task_id(), i).second) {
            L.consistent_ = false;  // duplicate task id in the pool
        }
    }

    // An accepted schedule must have one entry per robot.
    if (static_cast<int>(current_assignment.size()) != robot_count) {
        L.consistent_ = false;
    }
    const int ca_n =
        std::min(static_cast<int>(current_assignment.size()), robot_count);

    // Claimants: task id -> the robots whose accepted schedule names it.
    std::unordered_map<int, std::vector<int>> claimants;
    for (int r = 0; r < ca_n; ++r) {
        const int tid = current_assignment[r];
        if (tid != -1) claimants[tid].push_back(r);
    }

    // Classify each task and lock provable opened assignments. `locked_ids` holds
    // every task id already bound to a robot, so a duplicate task id in the pool
    // (corrupt input -- ids are unique keys in a real SharedEnvironment) can never
    // lock a second robot to the same id.
    std::unordered_set<int> locked_ids;
    locked_ids.reserve(static_cast<std::size_t>(nt) * 2 + 1);
    for (int i = 0; i < nt; ++i) {
        const TaskSnapshot& t = tasks[i];
        if (t.is_finished()) {
            L.task_status_[i] = TaskStatus::Finished;
            continue;
        }

        std::vector<int> cl;
        const auto itc = claimants.find(t.task_id());
        if (itc != claimants.end()) cl = itc->second;
        const int self = t.assigned_robot();
        const bool self_valid = self >= 0 && self < robot_count;

        // Resolve the single owner from the (schedule-claimant, self-report) pair.
        int owner = -1;
        bool ambiguous = false;
        if (cl.size() > 1) {
            ambiguous = true;  // two robots claim the same task
        } else if (cl.size() == 1) {
            const int r = cl[0];
            if (self_valid && self != r) {
                ambiguous = true;  // schedule and self-report contradict
            } else {
                owner = r;
            }
        } else {  // no claimant in the accepted schedule
            owner = self_valid ? self : -1;
        }

        if (t.opened()) {
            if (ambiguous || owner < 0) {
                // An opened task with no provable single owner: never guessed.
                L.task_status_[i] = TaskStatus::Invalid;
                L.consistent_ = false;
            } else if (L.robot_locked_task_[owner] != -1) {
                // The owner already holds another opened task: a robot cannot own
                // two. Keep the first (provable) lock; this one is invalid.
                L.task_status_[i] = TaskStatus::Invalid;
                L.consistent_ = false;
            } else if (locked_ids.count(t.task_id()) != 0) {
                // Another opened task already locked this SAME task id (a duplicate
                // id in the pool). Locking a second robot to it would make the
                // conservative locks-only schedule itself carry a duplicate task id
                // -- an illegal vector. Keep the first lock; this one is invalid.
                L.task_status_[i] = TaskStatus::Invalid;
                L.consistent_ = false;
            } else {
                L.task_status_[i] = TaskStatus::Locked;
                L.locked_owner_[i] = owner;
                L.robot_locked_task_[owner] = t.task_id();
                L.robot_free_[owner] = 0;
                locked_ids.insert(t.task_id());
            }
        } else {  // unopened, unfinished -> reassignable
            if (ambiguous) {
                L.consistent_ = false;
                L.task_status_[i] = TaskStatus::Available;
            } else {
                L.task_status_[i] =
                    owner >= 0 ? TaskStatus::Tentative : TaskStatus::Available;
            }
        }
    }

    // A schedule entry naming a missing or finished task is inconsistent.
    for (int r = 0; r < ca_n; ++r) {
        const int tid = current_assignment[r];
        if (tid == -1) continue;
        const auto it = id_to_index.find(tid);
        if (it == id_to_index.end()) {
            L.consistent_ = false;  // references a task not in the pool
        } else if (tasks[it->second].is_finished()) {
            L.consistent_ = false;  // references a finished task
        }
    }

    // Selections: the assignable pool and the free robots (ascending order), and -- for the
    // fill-only arm -- the strictly narrower pair the publisher can actually publish. Built in
    // the SAME passes, so the two views can never disagree about one observation.
    for (int i = 0; i < nt; ++i) {
        if (L.task_status_[i] == TaskStatus::Available ||
            L.task_status_[i] == TaskStatus::Tentative) {
            L.available_task_indices_.push_back(i);
        }
        // Tentative is another robot's task. SchedulePatch::build refuses to publish it
        // (schedule_patch.cpp:61), so offering it to the greedy only produces proposals that
        // die at the boundary -- with no fallback to the next-best candidate.
        if (L.task_status_[i] == TaskStatus::Available) {
            L.publishable_task_indices_.push_back(i);
        }
    }
    const int ca_free = std::min(static_cast<int>(current_assignment.size()), robot_count);
    for (int r = 0; r < robot_count; ++r) {
        if (L.robot_free_[r] == 0) continue;
        L.free_robots_.push_back(r);
        // "Free" is NOT "unassigned": a robot holding a TENTATIVE (unopened) task is free --
        // nothing is locked to it -- but its accepted slot is not -1, so SchedulePatch is
        // barred from changing it (schedule_patch.cpp:56). It is not a candidate for a FILL.
        if (r < ca_free && current_assignment[r] == -1) {
            L.unassigned_free_robots_.push_back(r);
        }
    }
    return L;
}

}  // namespace atlas
