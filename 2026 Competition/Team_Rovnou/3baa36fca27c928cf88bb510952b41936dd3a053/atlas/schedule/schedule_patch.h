#pragma once
// atlas::SchedulePatch -- the guarded, framework-free translation of a snapshot-
// relative greedy assignment into a MINIMAL patch applied to the LIVE shared
// schedule vector (recovery plan §4.4; defect D1 fix). It exists because the
// protected task manager completes and opens tasks on the MAIN thread WHILE the
// planner thread is computing from a frozen observation. Publishing the planner's
// stale full vector over the live one reintroduces a just-finished task or moves a
// just-opened one -- the exact `scheduleErrors` the recovery R0 evidence froze.
//
// The patch NEVER rewrites the whole vector. It only ever CHANGES the slot of an
// agent that, in the captured observation, was FREE (held no locked/opened task)
// AND unassigned (its accepted schedule entry was -1), and only to a task that was
// AVAILABLE (revealed, unopened, unassigned) in that same observation. Every other
// slot -- a lock the main thread kept, a slot the main thread cleared on
// completion, a tentative assignment, an unrelated value -- is left exactly as the
// live vector holds it. This is why a completed task is never restored: its live
// slot is already -1 (the main thread cleared it) and the patch does not touch it.
//
// build() is a pure function of the observation (proposal, ledger, tasks,
// accepted schedule). apply() enforces the two conditions that depend on the LIVE
// vector at publication time: the live slot must still equal expected_current_task
// (a slot the main thread changed since the observation is stale and skipped), and
// the proposed task must not already be present live (never duplicate a lock the
// main thread kept). Both stages are single-threaded value logic; the concurrency
// contract is that apply() runs against whatever the shared vector currently holds.
//
// Framework-free: standard library + atlas headers only.
#include <functional>
#include <utility>
#include <vector>

#include "core/task.h"
#include "schedule/ownership_ledger.h"

namespace atlas {

// Why a free+unassigned robot's proposal was NOT turned into an apply entry.
// Recorded at build() time for scheduler telemetry (recovery §6.2). Locked robots
// are out of the patch's scope entirely and produce no skip record.
enum class PatchSkipReason {
    None = 0,
    NoProposal,        // greedy proposed -1 for this free robot
    AlreadyAssigned,   // free robot's observed schedule entry was not -1 (tentative)
    TaskUnavailable,   // proposed task was not Available in the observation
    DuplicateClaim,    // another earlier entry already claims this task
};

// One accepted change: publish `proposed_task` to `agent`, but only while the live
// slot still equals `expected_current_task` (recovery §4.4 rule 2).
struct SchedulePatchEntry {
    int agent = -1;
    int expected_current_task = -1;
    int proposed_task = -1;
    long long observation_generation = 0;
};

// The outcome of applying the patch to a live vector, for conservation telemetry.
struct PatchApplyResult {
    int applied = 0;          // entries written to the live vector
    int skipped_stale = 0;    // live slot != expected_current_task (main-thread change)
    int skipped_live_dup = 0; // proposed task already present in the live vector
};

class SchedulePatch {
public:
    // Build the guarded patch. Inputs are all from ONE captured observation:
    //   * `proposed`         the snapshot-relative assignment (GreedyScheduler out);
    //   * `ledger`           the OwnershipLedger of that observation;
    //   * `tasks`            the revealed TaskSnapshots (index-aligned with ledger);
    //   * `observed_current` the accepted schedule the observation captured
    //                        (robot -> task id or -1); the per-agent expected value;
    //   * `generation`       the observation generation id (telemetry / staleness).
    // Pure function of its inputs.
    static SchedulePatch build(const std::vector<int>& proposed,
                               const OwnershipLedger& ledger,
                               const std::vector<TaskSnapshot>& tasks,
                               const std::vector<int>& observed_current,
                               long long generation);

    // Apply the patch to the LIVE shared schedule IN PLACE. Writes an entry only
    // when the live slot still equals expected_current_task and the proposed task
    // is not already present live. Never resizes; never clears a slot the caller
    // did not propose.
    PatchApplyResult apply(std::vector<int>& live_schedule) const;

    // Apply the patch to a FRESH observation's schedule copy (owner 2nd review
    // finding 2). controller_plan rebuilds its snapshot per call, so this patch may
    // be OLDER than the observation it is composed onto; beyond the slot guard,
    // every entry must re-qualify against the FRESH observation: the proposed task
    // must still be Available in `fresh_ledger`/`fresh_tasks` (a task that finished,
    // opened, or was accepted elsewhere since the patch was built is silently
    // dropped -- the fresh observation already carries the truth for that slot).
    PatchApplyResult apply_guarded(std::vector<int>& schedule,
                                   const OwnershipLedger& fresh_ledger,
                                   const std::vector<TaskSnapshot>& fresh_tasks) const;

    const std::vector<SchedulePatchEntry>& entries() const { return entries_; }
    const std::vector<std::pair<int, PatchSkipReason>>& skips() const {
        return skips_;
    }
    long long generation() const { return generation_; }

private:
    SchedulePatch() = default;

    // Shared entry loop for apply()/apply_guarded(): slot guard + intra-apply
    // duplicate guard, plus the caller-supplied per-task qualifier (always-true for
    // the live apply; fresh-Available for the guarded compose).
    PatchApplyResult apply_impl(std::vector<int>& schedule,
                                const std::function<bool(int)>& task_ok) const;

    std::vector<SchedulePatchEntry> entries_;
    std::vector<std::pair<int, PatchSkipReason>> skips_;
    long long generation_ = 0;
};

}  // namespace atlas
