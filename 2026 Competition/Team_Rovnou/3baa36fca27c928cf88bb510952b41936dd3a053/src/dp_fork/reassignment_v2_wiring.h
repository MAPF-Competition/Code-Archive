#pragma once
// ============================================================================
// REASSIGNMENT V2 WIRING (adapter for src/dp_fork/reassignment_v2.h)
//
// A PURE adapter: it maps the scheduler's live state into V2's inputs and the
// solved matching back into a commit list, and it makes all SIX funnel stages
// countable:
//
//     eligible -> selected -> legal_swap -> paying -> accepted
//              -> executor_survived
//
// NO env reads, NO globals, NO framework types. Every input is a plain struct
// the OWNER fills in at the call site, so the whole funnel is drivable from a
// unit test (tests/reassignment_v2_wiring_test.cpp). The gate itself stays in
// reassignment_v2.h (ReassignmentV2::enabled/banner_token); this header is
// only reached once the gate is ON, so the OFF path costs one cached branch.
//
// WHY AN ADAPTER AT ALL -- the legacy ATPP path is near-inert:
//   compute_lag(now, t_assign, h0, remaining) (src/reassignment.h:67) is fed
//   now = env->curr_timestep and a t_assign recorded from the SAME field
//   (TaskScheduler.cpp:226,455). env->curr_timestep is the planner's rollout
//   scratch -- restored at planner.cpp:2498 and NEVER advanced by the
//   framework (the real tick is env->system_timestep, Simulator.cpp:611). The
//   elapsed term is therefore identically ZERO and lag degenerates to
//   remaining-h0. Since h0 prices the FULL chain while remaining prices the
//   pickup leg ONLY, a stalled agent scores NEGATIVE (-tail) and is never
//   reconsidered; only an agent shoved >= kMinLag cells BACKWARDS ever enters
//   the Hungarian. V2 fixes the clock, the units and the scope together; this
//   header supplies V2 with a real tick and full-chain endpoints at BOTH ends.
//
// LEGALITY IS NOT INVENTED HERE -- it mirrors the framework validator,
// TaskManager::validate_task_assignment (src/TaskManager.cpp:15-69), which
// does NOT reject a bad schedule wholesale: apart from a size mismatch it
// SILENTLY NULLS the offending entry. The rules a swap must survive:
//   R1 the target task must still be ongoing          (else entry -> -1)
//   R2 a task must not appear twice in the assignment (else 2nd agent -> -1)
//   R3 an agent that opened its task must keep it     (else reverted)
//   R4 a task opened by ANOTHER agent is untakeable   (else entry -> -1)
// R3 is enforced upstream, at eligibility (an opened task is never a row);
// R1/R2/R4 are enforced in swap_legal/decide. A swap that would be nulled is
// counted at NO stage past `selected` -- that is the whole point of splitting
// legal_swap from accepted.
//
// R2 IS NOT A PER-ROW PROPERTY. "A takes T from H" is legal only while H's own
// proposal SURVIVES; drop H's row and the license is retroactively false. So
// decide() iterates to a FIXPOINT over the surviving set and never treats mere
// membership in the solve as a release witness. Getting this wrong does not
// merely waste a swap: the validator's ascending scan nulls the SECOND agent,
// so an innocent agent LOSES ITS TASK AND GOES IDLE while we report success.
//
// DIMENSIONS (kept apart on purpose, the legacy fault):
//   * lag and its threshold are in TICKS (via ticks_per_cell).
//   * the swap gain and its threshold are in the caller's MATRIX COST units,
//     i.e. CELLS (TaskScheduler.cpp task_cost). Never add the two.
//
// This header holds NO solver: the OWNER runs the existing Hungarian
// (Reassignment::hungarian) and hands the solved rows back as Proposals, so no
// solver is duplicated.
//
// C++17, header-only, standalone-compilable.
// ============================================================================

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

#include "reassignment_v2.h"

namespace ReassignmentV2 {
namespace Wiring {

// ---------------------------------------------------------------------------
// The scheduler's live state, as plain data.
// ---------------------------------------------------------------------------

// One reassignment candidate. The OWNER fills this from sched/g_assign_meta/
// env->task_pool/env->curr_states at the call site.
struct AgentRow {
    int agent = -1;
    // The incumbent task (sched[agent]); < 0 means unassigned.
    int task = -1;
    // The REAL system tick the task was handed out at. MUST come from
    // env->system_timestep -- NEVER env->curr_timestep (see the header note).
    long long assign_tick = 0;
    // Full-chain cells recorded AT ASSIGNMENT (task_cost's shape: pickup leg
    // plus every tail leg).
    long long eta0_cells = 0;
    // Residual cells to the next waypoint NOW.
    long long head_cells = 0;
    // The untouched tail legs NOW. Same scope as eta0_cells, so identical
    // tails cancel exactly inside the lag (legacy fault 3).
    std::vector<long long> tail_legs_cells;
    // idx_next_loc > 0: the framework has locked the task (validator R3).
    bool task_opened = false;
    // The stored meta still matches the live schedule and the task is in the
    // pool. A stale row must never be priced.
    bool meta_valid = true;
};

// The live view of a task a swap may target.
struct TaskRow {
    int task = -1;
    // Still in env->task_pool / ongoing_tasks (validator R1).
    bool in_pool = true;
    // idx_next_loc > 0 (validator R4).
    bool opened = false;
    // Task::agent_assigned; < 0 means free.
    int agent_assigned = -1;
};

struct Params {
    // The REAL tick (env->system_timestep).
    long long now_tick = 0;
    // Action-model factor: agentMaxCounter == 3 in this framework (one cell of
    // motion costs up to 3 ticks with rotations). Explicit, never baked in.
    long long ticks_per_cell = 3;
    // At most this many laggers enter one solve (bounds the O(rows^3) solve).
    int max_laggers = 10;
    // Minimum realized lag, in TICKS, before an agent is reconsidered.
    long long min_lag_ticks = 8;
    // An agent closer than this to its next waypoint is about to open the task
    // -- a swap racing the open is silently nulled by the validator.
    long long min_head_cells_for_swap = 6;
    // PER-SWAP floor, in MATRIX COST units (cells). The invariant is SINGULAR:
    // every goal change forces its OWN guide-path rebuild, so each swap must
    // strictly pay for itself -- a batch bar cannot express that, because one
    // big winner would fund arbitrarily many free riders. This matters because
    // the Hungarian MINIMIZES TOTAL COST and is INDIFFERENT among equal-cost
    // assignments, so it emits arbitrary zero-gain permutations; registered
    // campaign law says that churn invalidates guide paths (orz -33%, iron
    // -80%, hidden room -49%/-39%), making every free rider a pure loss.
    // 1 = "strictly pays for itself", the literal reading of the invariant and
    // the only value that claims nothing unmeasured. Raising it to the true
    // rebuild price is an OWNER action behind a measured remote ABBA.
    long long min_swap_gain = 1;
    // BATCH hysteresis, in MATRIX COST units (cells), applied to the sum over
    // the PAYING subset. Independent of min_swap_gain, not a replacement for
    // it: this one asks whether the batch is worth a solve at all.
    long long min_total_gain = 8;
};

// One row of the solved matching, handed back by the OWNER after the
// Hungarian. cost_now/cost_new are the caller's matrix costs for the incumbent
// and the proposed pair.
struct Proposal {
    int agent = -1;
    int task_old = -1;
    int task_new = -1;
    long long cost_now = 0;
    long long cost_new = 0;
};

struct SwapPlan {
    // The swaps to commit. EMPTY unless gain_met.
    std::vector<Proposal> commits;
    // Totals over the PAYING subset only: neither an illegal swap nor a
    // free rider may lend its gain to the batch (see decide).
    long long cur_total = 0;
    long long new_total = 0;
    long long gain = 0;
    bool gain_met = false;
};

// An accepted swap, pending its executor receipt.
struct Commitment {
    int agent = -1;
    int task = -1;
    long long commit_tick = 0;
};

// ---------------------------------------------------------------------------
// Stage 1 -> 2: eligibility and selection.
// ---------------------------------------------------------------------------

// THE lag for a row: one coherent ETA quantity in ticks, full-chain at BOTH
// endpoints. Normal modeled progress -> 0; a pure stall -> +1 per tick.
inline long long lag_of(const AgentRow& r, const Params& p) {
    return lag_from_cells(p.now_tick, r.assign_tick, r.eta0_cells,
                          chain_cells(r.head_cells, r.tail_legs_cells),
                          p.ticks_per_cell);
}

// Stage 1: may this row be priced and swapped at all? (validator R3 lives
// here: an opened task is never a candidate.)
inline bool eligible(const AgentRow& r, const Params& p) {
    return r.agent >= 0 && r.task >= 0 && r.meta_valid &&
           reassignable(r.task_opened) &&
           r.head_cells >= p.min_head_cells_for_swap;
}

// Stages 1->2. Prices every eligible row and returns the worst-K laggers
// (lag desc, ties by agent id asc -- a strict total order, so deterministic).
// The caller then builds its columns and cost matrix over exactly these rows.
inline std::vector<LagEntry> select(const std::vector<AgentRow>& rows,
                                    const Params& p, EngagementCounters& c) {
    std::vector<LagEntry> entries;
    entries.reserve(rows.size());
    for (const AgentRow& r : rows) {
        if (!eligible(r, p)) continue;
        ++c.eligible;
        entries.push_back({r.agent, lag_of(r, p)});
    }
    std::vector<LagEntry> out =
        select_worst_k(std::move(entries), p.max_laggers, p.min_lag_ticks);
    c.selected += static_cast<long long>(out.size());
    return out;
}

// ---------------------------------------------------------------------------
// Stages 3 -> 5: legality (a FIXPOINT), the per-swap floor, acceptance.
// ---------------------------------------------------------------------------

namespace detail {

inline bool contains(const std::vector<int>& v, int x) {
    return std::find(v.begin(), v.end(), x) != v.end();
}

inline const TaskRow* find_task(const std::vector<TaskRow>& targets, int task) {
    for (const TaskRow& t : targets) {
        if (t.task == task) return &t;
    }
    return nullptr;
}

}  // namespace detail

// THE RELEASE WITNESS.
//
// R2 licenses "agent A takes task T held by H" only if H actually gives T up in
// THIS solve. Membership in selected_agents does NOT witness that: being in the
// solve only means H was PRICED, not that H moves. H moves iff H has a proposal
// that SURVIVES every filter -- and a filter can drop it (R1/R4/duplicate),
// after which H keeps T and any swap onto T duplicates it.
//
// So the witness is the surviving set itself, which is self-referential: each
// drop can invalidate a swap that the dropped row licensed. `decide` therefore
// iterates to a FIXPOINT and asks this set, never selected_agents.
struct ReleaseSet {
    // (agent, task_old) of every SURVIVING proposal: the tasks really let go.
    std::vector<std::pair<int, int>> released;

    // Does `agent` actually give up `task` in this solve?
    bool releases(int agent, int task) const {
        for (const auto& r : released) {
            if (r.first == agent && r.second == task) return true;
        }
        return false;
    }
};

// The releases implied by a surviving set. A survivor moves its agent off
// task_old (swap_legal rejects task_new == task_old, so the move is real).
inline ReleaseSet releases_of(const std::vector<Proposal>& survivors) {
    ReleaseSet rel;
    rel.released.reserve(survivors.size());
    for (const Proposal& pr : survivors) {
        if (pr.agent >= 0 && pr.task_old >= 0) {
            rel.released.push_back({pr.agent, pr.task_old});
        }
    }
    return rel;
}

// Stage 3: would this swap survive TaskManager::validate_task_assignment?
// `target` MUST be the live view of pr.task_new. `rel` MUST be the releases of
// the CURRENT surviving set (see ReleaseSet) -- passing the merely-selected
// agents here is the defect this signature exists to make unsayable.
inline bool swap_legal(const Proposal& pr, const TaskRow& target,
                       const ReleaseSet& rel) {
    if (pr.agent < 0 || pr.task_new < 0) return false;
    // A no-op is not a swap: it must not be counted at any stage.
    if (pr.task_new == pr.task_old) return false;
    // Guard against a mismatched view being passed in.
    if (target.task != pr.task_new) return false;
    // R1: the task must still be ongoing.
    if (!target.in_pool) return false;
    // R4: a task opened by ANOTHER agent is untakeable.
    if (target.opened && target.agent_assigned != pr.agent) return false;
    // R2: the task must be free, or ACTUALLY RELEASED by its holder in this
    // solve. A holder that is merely in the solve, or whose own proposal was
    // dropped, KEEPS the task -- and this assignment would duplicate it.
    if (target.agent_assigned >= 0 && target.agent_assigned != pr.agent &&
        !rel.releases(target.agent_assigned, target.task)) {
        return false;
    }
    return true;
}

// ONE filtering round over the current survivors. Returns the subset that is
// still legal GIVEN the releases those survivors imply. Order-preserving and a
// strict subset of its input, so `decide`'s loop shrinks monotonically.
namespace detail {

inline std::vector<Proposal> filter_once(const std::vector<Proposal>& survivors,
                                         const std::vector<TaskRow>& targets) {
    const ReleaseSet rel = releases_of(survivors);
    std::vector<Proposal> next;
    next.reserve(survivors.size());
    std::vector<int> claimed_tasks;   // R2: two agents, one task.
    std::vector<int> claimed_agents;  // one agent, two tasks: an ambiguous
                                      // commit, and it would break the
                                      // one-release-per-agent invariant that
                                      // ReleaseSet relies on.
    claimed_tasks.reserve(survivors.size());
    claimed_agents.reserve(survivors.size());

    for (const Proposal& pr : survivors) {
        const TaskRow* target = find_task(targets, pr.task_new);
        if (target == nullptr) continue;
        if (!swap_legal(pr, *target, rel)) continue;
        if (contains(claimed_tasks, pr.task_new)) continue;
        if (contains(claimed_agents, pr.agent)) continue;
        claimed_tasks.push_back(pr.task_new);
        claimed_agents.push_back(pr.agent);
        next.push_back(pr);
    }
    return next;
}

}  // namespace detail

// Stages 3->4->5. Filters the solved rows to a FIXPOINT of mutually-consistent
// legal swaps, drops the ones that do not pay for their own guide-path rebuild,
// then applies the batch hysteresis to what is left.
//
// WHY A FIXPOINT: legality is not a per-row property. "A takes T from H" is
// legal only while H's own proposal survives, so dropping H's row (R1/R4/
// duplicate) retroactively falsifies A's license. Filtering each row
// INDEPENDENTLY in one pass therefore commits duplicates -- and the framework
// does not reject those, it silently nulls the SECOND agent
// (TaskManager.cpp:39-44, ascending scan), so an innocent agent LOSES ITS TASK
// AND GOES IDLE while we report success.
//
// The iteration starts from every well-formed row and only ever REMOVES, so it
// terminates in at most proposals.size() rounds and is conservative by
// construction: a row dropped in an earlier round is never re-admitted, so the
// fixpoint can only under-commit, never over-commit. Under-committing is the
// safe direction -- a missed swap costs one solve, a duplicate costs an agent.
//
// The gain bars are applied to the SURVIVING subset only: neither an illegal
// swap nor a free rider may lend its gain to the batch.
inline SwapPlan decide(const std::vector<Proposal>& proposals,
                       const std::vector<TaskRow>& targets,
                       const std::vector<int>& selected_agents,
                       const Params& p, EngagementCounters& c) {
    SwapPlan plan;

    // Seed: well-formed rows from agents that were actually in this solve.
    std::vector<Proposal> survivors;
    survivors.reserve(proposals.size());
    for (const Proposal& pr : proposals) {
        if (pr.agent < 0) continue;
        if (!detail::contains(selected_agents, pr.agent)) continue;
        survivors.push_back(pr);
    }

    // Shrink to the fixpoint. `next` is always a subset of `survivors` built by
    // filtering it in order, so equal SIZE means equal SET: the loop is done.
    for (;;) {
        std::vector<Proposal> next = detail::filter_once(survivors, targets);
        const bool stable = next.size() == survivors.size();
        survivors = std::move(next);
        if (stable) break;
    }
    c.legal_swap += static_cast<long long>(survivors.size());

    // Stage 4: every swap must pay for the guide-path rebuild it forces. The
    // Hungarian minimizes the TOTAL and is indifferent among equal-cost
    // assignments, so without this floor its arbitrary zero-gain permutations
    // ride in on one winner's gain -- pure churn against a registered law.
    std::vector<Proposal> paying;
    paying.reserve(survivors.size());
    for (const Proposal& pr : survivors) {
        if (pr.cost_now - pr.cost_new >= p.min_swap_gain) paying.push_back(pr);
    }
    c.paying += static_cast<long long>(paying.size());

    for (const Proposal& pr : paying) {
        plan.cur_total += pr.cost_now;
        plan.new_total += pr.cost_new;
    }
    plan.gain = plan.cur_total - plan.new_total;
    plan.gain_met = plan.gain >= p.min_total_gain;
    if (!plan.gain_met) return plan;

    plan.commits = std::move(paying);
    c.accepted += static_cast<long long>(plan.commits.size());
    return plan;
}

// ---------------------------------------------------------------------------
// Stage 6: the executor receipt.
// ---------------------------------------------------------------------------

inline std::vector<Commitment> to_commitments(const SwapPlan& plan,
                                              long long commit_tick) {
    std::vector<Commitment> out;
    out.reserve(plan.commits.size());
    for (const Proposal& pr : plan.commits) {
        out.push_back({pr.agent, pr.task_new, commit_tick});
    }
    return out;
}

// Stage 6. `live_schedule` is agent_id -> task_id, i.e. EXACTLY the shape of
// env->curr_task_schedule -- what TaskManager actually committed
// (TaskManager.cpp:197), observed on a LATER tick.
//
// This is the knob-is-a-ceiling receipt: `accepted` only says what we
// PROPOSED. A proposal the validator silently nulled still increments
// `accepted`, so without this stage an inert mechanism is indistinguishable
// from a working one. Only what is still committed here reached the executor.
// A commitment we could not READ (agent out of range of the live schedule, or
// no task) is NOT a dead swap -- it is a MISSING OBSERVATION, and the two must
// never share the same zero. Only readable slots count as probes, so
// `executor_probed == 0` says "we never looked" and format() then refuses to
// print a survivor count at all.
inline long long confirm_survivors(const std::vector<Commitment>& pending,
                                   const std::vector<int>& live_schedule,
                                   EngagementCounters& c) {
    long long survived = 0;
    long long probed = 0;
    for (const Commitment& cm : pending) {
        if (cm.agent < 0 || cm.task < 0 ||
            cm.agent >= static_cast<int>(live_schedule.size())) {
            continue;  // unreadable: not an observation, not a zero
        }
        ++probed;
        const std::size_t idx = static_cast<std::size_t>(cm.agent);
        if (live_schedule[idx] == cm.task) ++survived;
    }
    c.executor_probed += probed;
    c.executor_survived += survived;
    return survived;
}

// ---------------------------------------------------------------------------
// Meta upkeep (the pure core of TaskScheduler.cpp record_assignments): the
// OWNER holds the map, this header holds the rule. V2 keeps its OWN meta --
// it must NOT reuse g_assign_meta, whose t_assign is stamped from the dead
// env->curr_timestep and whose h0 is never refreshed against a real tick.
// ---------------------------------------------------------------------------

struct Meta {
    int task = -1;
    // Stamped from env->system_timestep -- the REAL tick.
    long long assign_tick = 0;
    // Full-chain cells at assignment (task_cost's shape).
    long long eta0_cells = 0;
};

// True when the stored meta must be (re)recorded for this agent: no meta yet,
// or the live task changed under it.
inline bool meta_needs_record(bool have_meta, int meta_task, int live_task) {
    return live_task >= 0 && (!have_meta || meta_task != live_task);
}

}  // namespace Wiring
}  // namespace ReassignmentV2
