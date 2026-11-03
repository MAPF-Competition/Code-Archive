#pragma once
// THE SCHEDULER LINE. Framework-FREE: stdlib + atlas headers only.
//
// WHY IT NAMES ITS SKIPS NOW. A 3000-tick maze run printed:
//
//   [ATLAS:SCHED] cycles=301 patch_entries=296 applied=296 skipped_stale=0
//                 skipped_live_dup=0 skipped_build=3931 conserved=1
//
// Every gate in that line is green. The framework's validator rejected nothing (skipped_stale=0,
// skipped_live_dup=0, numScheduleErrors=0). And in the same run agent 12 sat unassigned for 178
// ticks with 26 revealed, unheld tasks in the pool, the nearest 6 cells away, in a maze whose 666
// free cells are ONE connected component; 2894 of 3000 ticks had both an idle robot and an unheld
// task, and 10.92% of the fleet-episode burned. The entire account of that loss was inside
// `skipped_build`, and `skipped_build` was `patch.skips().size()` -- FOUR DIFFERENT DEFECTS WITH
// FOUR DIFFERENT OWNERS, ADDED TOGETHER.
//
// They are not the same defect:
//
//   NoProposal       the greedy dead-ended -- no reachable candidate, or its deadline cut the scan.
//   AlreadyAssigned  a free robot that already holds a TENTATIVE task. The greedy still runs it
//                    (free_robots is every unlocked robot, ownership_ledger.cpp:144) and its pick
//                    still consumes a task in claimed[] -- and then the publisher throws the
//                    proposal away. A proposal that can never be published still eats a task that
//                    could have been.
//   TaskUnavailable  the greedy proposed a task ANOTHER robot tentatively holds. Its candidate pool
//                    is Available UNION Tentative (ownership_ledger.cpp:138); the publisher can only
//                    publish Available (schedule_patch.cpp:61). The greedy optimises over a set the
//                    publisher structurally cannot publish, there is no fallback to the next-best
//                    candidate (greedy_scheduler.cpp:363), and the robot is left at -1. THIS IS
//                    AGENT 12 -- and it is deterministic: it re-proposes the same unpublishable task
//                    every window until the geometry moves under it.
//   DuplicateClaim   two entries wanted the same task; the second is dropped.
//
// So each prints, and they must CLOSE: `skipped_build` is DERIVED from its parts, with zero
// tolerance and no independent counter left to drift away from them. `ledger_inconsistent_n` is
// separate on purpose -- a window whose observation could not resolve an owner sends the greedy
// down a locks-only path that leaves EVERY free robot at -1, which is a different failure with a
// different fix, and folding it into skipped_build would make the two indistinguishable.
//
// This line changes no behaviour and no published action. It exists so the next change can prove it
// engaged: a repaired fill-only candidate set must drive skip_task_unavailable_n and
// skip_already_assigned_n to ZERO, and without these fields the only evidence would have been a
// smaller total that could not say which failure stopped.
#include <cstddef>
#include <cstdio>
#include <utility>

#include "schedule/schedule_patch.h"

namespace atlas {

// Cumulative scheduler accounting for one run. Written on the planner thread inside
// controller_schedule; read at exit.
struct SchedCounters {
    long long cycles = 0;
    long long entries = 0;            // free+unassigned robots that produced a publishable change
    long long applied = 0;            // entries written to the live vector
    long long skipped_stale = 0;      // live slot changed since the observation (D1 prevention)
    long long skipped_live_dup = 0;   // task already present live (D1 prevention)

    // The build-time skips, BY OWNER. `skipped_build()` is their sum and nothing else.
    long long skip_no_proposal = 0;
    long long skip_already_assigned = 0;
    long long skip_task_unavailable = 0;
    long long skip_duplicate_claim = 0;
    long long skip_unknown = 0;       // PatchSkipReason::None, or a reason added and not wired here.
                                      // MUST stay 0: any increment means this ledger stopped
                                      // accounting for a skip it is still counting.

    // Windows whose observation ledger could not resolve ownership. NOT a build skip: the greedy
    // falls back to a locks-only schedule and leaves every free robot at -1, so one inconsistent
    // window can strand the whole fleet without adding a single skip record.
    long long ledger_inconsistent = 0;

    // LATCHED (never recovers): entries != applied + apply-skips is an assignment-ledger fault.
    bool conserved = true;

    long long skipped_build() const {
        return skip_no_proposal + skip_already_assigned + skip_task_unavailable +
               skip_duplicate_claim + skip_unknown;
    }

    // Fold ONE scheduler cycle: the patch it built, what apply() did with it, and whether the
    // observation the patch was built from closed.
    void fold(const SchedulePatch& patch, int applied_now, int skipped_stale_now,
              int skipped_live_dup_now, bool ledger_consistent) {
        cycles += 1;
        entries += static_cast<long long>(patch.entries().size());
        applied += applied_now;
        skipped_stale += skipped_stale_now;
        skipped_live_dup += skipped_live_dup_now;
        if (!ledger_consistent) ledger_inconsistent += 1;

        for (const std::pair<int, PatchSkipReason>& s : patch.skips()) {
            switch (s.second) {
                case PatchSkipReason::NoProposal: skip_no_proposal += 1; break;
                case PatchSkipReason::AlreadyAssigned: skip_already_assigned += 1; break;
                case PatchSkipReason::TaskUnavailable: skip_task_unavailable += 1; break;
                case PatchSkipReason::DuplicateClaim: skip_duplicate_claim += 1; break;
                case PatchSkipReason::None: skip_unknown += 1; break;
            }
        }

        // §6.4 eq4: every ENTRY is dispositioned at apply time into applied OR an apply-skip.
        // Build-skips are NOT in this equation -- they are candidates filtered BEFORE they became
        // entries. Latched, because a ledger that broke once and rebalanced later still broke.
        if (entries != applied + skipped_stale + skipped_live_dup) conserved = false;
    }
};

// Renders the line into `buf` WITHOUT a trailing newline. Returns the characters written, or -1 if
// it did not fit -- a truncated ledger line is not a short one, it is a wrong one.
//
// The leading fields are BYTE-UNCHANGED: every committed evidence row and every parser reads them.
inline int format_sched_line(char* buf, std::size_t cap, const SchedCounters& c) {
    if (buf == nullptr || cap == 0) return -1;

    // owner=planner. SchedCounters is written only inside controller_schedule, on the planner
    // thread, and it is PRINTED only from that thread. An earlier version of this comment said the
    // FINAL [ATLAS:SCHED] came from the exit hook on MAIN and was "safe because the exit hook waits
    // on the quiesce barrier first". There is no such barrier -- in_flight()==0 is satisfied by a
    // planner that has NOT YET ARRIVED, which is exactly the framework's never-joined last launch --
    // and TSan counted 33/33/31 races per run behind that sentence. The exit hook no longer prints
    // this record at all; the planner's final [ATLAS:SCHED] awaits a node that can produce a real
    // join (R2). The token says whose numbers these are, not which thread's fprintf carried them.
    const int written = std::snprintf(
        buf, cap,
        "[ATLAS:SCHED] owner=planner cycles=%lld patch_entries=%lld applied=%lld "
        "skipped_stale=%lld skipped_live_dup=%lld skipped_build=%lld conserved=%d "
        "skip_no_proposal_n=%lld skip_already_assigned_n=%lld skip_task_unavailable_n=%lld "
        "skip_duplicate_claim_n=%lld skip_unknown_n=%lld ledger_inconsistent_n=%lld",
        c.cycles, c.entries, c.applied, c.skipped_stale, c.skipped_live_dup, c.skipped_build(),
        c.conserved ? 1 : 0, c.skip_no_proposal, c.skip_already_assigned, c.skip_task_unavailable,
        c.skip_duplicate_claim, c.skip_unknown, c.ledger_inconsistent);

    if (written < 0 || static_cast<std::size_t>(written) >= cap) return -1;
    return written;
}

}  // namespace atlas
