// atlas::SchedulePatch -- guarded publication that fixes defect D1 (recovery §4.4).
// Framework-free: standard library + atlas headers only.
//
// build() decides, from ONE captured observation, which free+unassigned robots may
// receive a brand-new Available task. apply() enforces the two live-vector clauses
// (the slot still equals the expected value; the task is not already present live)
// so a stale generation can never overwrite a completion or duplicate a lock the
// protected main thread kept.
#include "schedule/schedule_patch.h"

#include <unordered_map>
#include <unordered_set>

namespace atlas {

SchedulePatch SchedulePatch::build(const std::vector<int>& proposed,
                                   const OwnershipLedger& ledger,
                                   const std::vector<TaskSnapshot>& tasks,
                                   const std::vector<int>& observed_current,
                                   long long generation) {
    SchedulePatch p;
    p.generation_ = generation;

    // task id -> status in this observation. Only Available (revealed, unopened,
    // unassigned, not locked) tasks are publishable to a free robot.
    const std::vector<TaskStatus>& status = ledger.task_status();
    std::unordered_map<int, TaskStatus> status_of;
    const int nt = static_cast<int>(tasks.size());
    status_of.reserve(static_cast<std::size_t>(nt) * 2 + 1);
    for (int i = 0; i < nt && i < static_cast<int>(status.size()); ++i) {
        status_of[tasks[i].task_id()] = status[i];
    }

    // Tasks already turned into an accepted entry this build (rule 4: no task is
    // claimed by two entries). Distinct from the live-duplicate check in apply().
    std::unordered_set<int> claimed;
    const int robots = ledger.robot_count();
    for (int r = 0; r < robots; ++r) {
        // Locked robots are out of the patch's scope entirely: their opened task
        // stays with them, and the patch never rewrites their slot. No skip record.
        if (!ledger.robot_is_free(r)) continue;

        // ELIGIBILITY BEFORE PROPOSAL. A free robot that still holds a tentative
        // (unopened) assignment is not eligible for a CHANGE at all -- reassigning it
        // risks moving a task that opened during the async window -- and that is true
        // whatever the greedy proposed for it, INCLUDING nothing. Asking `pr < 0` first
        // called such a robot a DEAD END (NoProposal), which is a different failure with
        // a different owner: NoProposal means the greedy searched and found nothing
        // reachable. The fill-only arm does not run the greedy over these robots at all,
        // so every one of them arrives here with pr == -1, and the old order would have
        // buried the real dead-end signal under thousands of robots that were never even
        // considered. The order below is the one that was always meant: ask whether the
        // robot may be changed, and only then what it was offered.
        const int oc =
            (r < static_cast<int>(observed_current.size())) ? observed_current[r]
                                                            : -1;
        if (oc != -1) {
            p.skips_.emplace_back(r, PatchSkipReason::AlreadyAssigned);
            continue;
        }
        const int pr =
            (r < static_cast<int>(proposed.size())) ? proposed[r] : -1;
        if (pr < 0) {
            p.skips_.emplace_back(r, PatchSkipReason::NoProposal);
            continue;
        }
        const auto it = status_of.find(pr);
        if (it == status_of.end() || it->second != TaskStatus::Available) {
            p.skips_.emplace_back(r, PatchSkipReason::TaskUnavailable);
            continue;
        }
        if (claimed.count(pr) != 0) {
            p.skips_.emplace_back(r, PatchSkipReason::DuplicateClaim);
            continue;
        }

        SchedulePatchEntry e;
        e.agent = r;
        e.expected_current_task = oc;  // -1 for an eligible free robot
        e.proposed_task = pr;
        e.observation_generation = generation;
        p.entries_.push_back(e);
        claimed.insert(pr);
    }
    return p;
}

PatchApplyResult SchedulePatch::apply_impl(
    std::vector<int>& schedule, const std::function<bool(int)>& task_ok) const {
    PatchApplyResult result;
    // `claimed` is a local intra-apply guard (defence in depth against a duplicate
    // ENTRY, which build() also prevents); it reads no shared state.
    std::unordered_set<int> claimed;
    claimed.reserve(entries_.size() * 2 + 1);
    for (const SchedulePatchEntry& e : entries_) {
        if (e.agent < 0 || e.agent >= static_cast<int>(schedule.size())) {
            continue;  // defensive: never index outside the vector.
        }
        // Rule 2: the FREE robot's own slot must still equal the observed value
        // (main-thread-safe: a free slot is never written by the main thread).
        if (schedule[e.agent] != e.expected_current_task) {
            ++result.skipped_stale;
            continue;
        }
        // Caller-supplied task qualifier (fresh-Available for the guarded compose).
        if (!task_ok(e.proposed_task)) {
            ++result.skipped_stale;
            continue;
        }
        if (claimed.count(e.proposed_task) != 0) {
            ++result.skipped_live_dup;  // duplicate entry (build() should prevent it)
            continue;
        }
        schedule[e.agent] = e.proposed_task;
        claimed.insert(e.proposed_task);
        ++result.applied;
    }
    return result;
}

PatchApplyResult SchedulePatch::apply(std::vector<int>& live_schedule) const {
    // CONCURRENCY (finding 2): the protected main thread writes ONLY finishing
    // (locked) agents' slots to -1 during the async window, while this runs on the
    // planner thread. Every entry here is a FREE, unassigned robot (see build()), a
    // slot the main thread never writes -- so reading/writing live_schedule[e.agent]
    // is a race on distinct elements only. This apply therefore reads NO slot the main
    // thread may write (it does NOT scan the whole live vector). The disjoint-slot
    // contract is exercised under real threads in the unit test.
    //
    // Duplicate freedom does NOT need a live scan: build() only ever proposes
    // AVAILABLE tasks (revealed, unopened, and UNASSIGNED in the observation), so a
    // proposed task cannot equal any task already present live (the live vector is a
    // subset of the observation's assignments -- the main thread only clears, never
    // adds, during the window).
    return apply_impl(live_schedule, [](int) { return true; });
}

PatchApplyResult SchedulePatch::apply_guarded(
    std::vector<int>& schedule, const OwnershipLedger& fresh_ledger,
    const std::vector<TaskSnapshot>& fresh_tasks) const {
    // Owner 2nd review finding 2: this patch may be OLDER than the observation the
    // caller composes onto (controller_plan rebuilds its snapshot per call). Beyond
    // the slot guard, every entry's proposed task must still be Available in the
    // FRESH observation -- a task that finished, opened, or was accepted elsewhere
    // since build() must be dropped, because the fresh observation already carries
    // the truth for that slot and re-proposing the task would route work the
    // framework can no longer accept.
    const std::vector<TaskStatus>& status = fresh_ledger.task_status();
    std::unordered_map<int, TaskStatus> status_of;
    const int nt = static_cast<int>(fresh_tasks.size());
    status_of.reserve(static_cast<std::size_t>(nt) * 2 + 1);
    for (int i = 0; i < nt && i < static_cast<int>(status.size()); ++i) {
        status_of[fresh_tasks[i].task_id()] = status[i];
    }
    return apply_impl(schedule, [&status_of](int task_id) {
        const auto it = status_of.find(task_id);
        return it != status_of.end() && it->second == TaskStatus::Available;
    });
}

}  // namespace atlas
