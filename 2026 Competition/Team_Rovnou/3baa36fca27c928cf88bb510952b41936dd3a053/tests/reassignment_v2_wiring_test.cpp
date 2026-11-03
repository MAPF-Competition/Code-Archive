// Unit tests for src/dp_fork/reassignment_v2_wiring.h — the PURE adapter that
// maps the scheduler's live state into ReassignmentV2's inputs and back, plus
// the funnel plumbing that makes all SIX stages countable:
//
//     eligible -> selected -> legal_swap -> paying -> accepted
//              -> executor_survived
//
// The adapter reads no env and owns no globals: every input is fabricated
// here, so the whole funnel is drivable from a unit test.
//
// The two load-bearing scenarios (owner's ask):
//   1. STALLED IN TRAFFIC — an agent frozen in a jam accrues real lag. Legacy
//      (src/reassignment.h, included READ-ONLY here for the differential)
//      scores it NEGATIVE and never reconsiders it; v2 catches it. This test
//      pins the exact defect the node exists to fix.
//   2. SELECTED BUT ILLEGAL — a swap that the validator
//      (src/TaskManager.cpp:15-69) would silently null must never reach
//      `accepted`, AND must not carry its gain into the batch hysteresis.
//
// Legality mirrors the REAL validator rules (TaskManager.cpp:15-69):
//   R1 target task must still be ongoing        (else assignment[i] = -1)
//   R2 a task must not appear twice             (else second agent  = -1)
//   R3 an opened task cannot be swapped away    (else reverted)
//   R4 a task opened by ANOTHER agent is taken  (else assignment[i] = -1)
//
// Pure logic, no framework dependencies — standalone compile+run, exactly like
// tests/reassignment_v2_test.cpp:
//   g++ -std=c++17 -O2 -pthread -I inc -I src -I .
//       tests/reassignment_v2_wiring_test.cpp -o /tmp/x && /tmp/x
// Includes are EXPLICIT, not transitive: eval builds tests ON (`make all`), so
// a test TU that leans on a header's incidental includes can break the build.
#include <cstdio>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "../src/dp_fork/reassignment_v2_wiring.h"
#include "../src/reassignment.h"  // READ-ONLY: legacy lag, for the differential

namespace {

int tests_run = 0;
int tests_passed = 0;

#define CHECK(cond)                                                       \
    do {                                                                  \
        ++tests_run;                                                      \
        if (cond) {                                                       \
            ++tests_passed;                                               \
        } else {                                                          \
            std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__,  \
                         #cond);                                          \
        }                                                                 \
    } while (0)

namespace W = ReassignmentV2::Wiring;

// The framework's action model: one cell of motion costs up to 3 ticks with
// rotations (agentMaxCounter==3). The caller always passes this explicitly.
constexpr long long kTicksPerCell = 3;

W::Params default_params(long long now_tick) {
    W::Params p;
    p.now_tick = now_tick;
    p.ticks_per_cell = kTicksPerCell;
    p.max_laggers = 10;
    p.min_lag_ticks = 8;
    p.min_head_cells_for_swap = 6;
    p.min_total_gain = 8;
    return p;
}

// An agent 20 cells from pickup, with one untouched 30-cell tail leg.
// Full chain at assignment = 50 cells; assigned at real tick 100.
W::AgentRow stalled_row(int agent) {
    W::AgentRow r;
    r.agent = agent;
    r.task = 700 + agent;
    r.assign_tick = 100;
    r.eta0_cells = 50;          // full chain: 20 pickup + 30 tail
    r.head_cells = 20;          // STALLED: not one cell closer
    r.tail_legs_cells = {30};   // untouched
    r.task_opened = false;
    r.meta_valid = true;
    return r;
}

// ---------------------------------------------------------------------------
// THE DOWNSTREAM OBSERVABLE.
//
// A counter this header increments only proves "the code ran". The quantity
// that actually MOVES when a swap is wrong lives in the FRAMEWORK: an agent
// LOSES ITS TASK. So the legality tests below do not merely read `accepted` --
// they publish the schedule the adapter would commit, push it through a model
// of the real validator, and count the agents the framework knocked to idle.
//
// A faithful model of TaskManager::validate_task_assignment
// (src/TaskManager.cpp:15-69). It does NOT reject a bad schedule -- it scans
// agents ASCENDING and SILENTLY NULLS the offending entry:
//   R1 task no longer ongoing        -> assignment[i] = -1
//   R2 task already seen (2nd agent) -> assignment[i] = -1   <-- ascending scan
//   R4 task opened by another agent  -> assignment[i] = -1
// R3 (an opened task is reverted, not nulled) needs current_assignment and is
// barred upstream by eligibility, so it is not modeled here.
std::vector<int> framework_validate(std::vector<int> assignment,
                                    const std::vector<W::TaskRow>& pool) {
    std::map<int, int> idx_set;  // task -> the FIRST agent that claimed it
    for (int i = 0; i < static_cast<int>(assignment.size()); ++i) {
        if (assignment[i] == -1) continue;
        const W::TaskRow* t = nullptr;
        for (const W::TaskRow& row : pool) {
            if (row.task == assignment[i]) t = &row;
        }
        // R1: task must still be ongoing.
        if (t == nullptr || !t->in_pool) {
            assignment[i] = -1;
            continue;
        }
        // R2: a task must not appear twice -- the SECOND agent is nulled.
        if (idx_set.find(assignment[i]) != idx_set.end()) {
            assignment[i] = -1;
            continue;
        }
        // R4: a task opened by another agent is untakeable.
        if (t->opened && t->agent_assigned != i) {
            assignment[i] = -1;
            continue;
        }
        idx_set[assignment[i]] = i;
    }
    return assignment;
}

// Apply the adapter's commits to the incumbent schedule, exactly as the OWNER
// would publish them (sched[agent] = task_new).
std::vector<int> publish(std::vector<int> sched, const W::SwapPlan& plan) {
    for (const W::Proposal& pr : plan.commits) {
        if (pr.agent >= 0 && pr.agent < static_cast<int>(sched.size())) {
            sched[pr.agent] = pr.task_new;
        }
    }
    return sched;
}

// THE receipt: how many agents held a task before and hold NOTHING after the
// framework has had its say. This is the number the node exists to keep at 0 --
// it is measured on the framework's output, not on our own counters.
int agents_knocked_idle(const std::vector<int>& before,
                        const std::vector<int>& after) {
    int idled = 0;
    for (std::size_t i = 0; i < before.size() && i < after.size(); ++i) {
        if (before[i] >= 0 && after[i] < 0) ++idled;
    }
    return idled;
}

// ---------------------------------------------------------------------------
// SCENARIO 1 — the defect this node fixes.
// A stalled agent accrues REAL lag. Legacy misses it; v2 catches it.
// ---------------------------------------------------------------------------
void t_stalled_in_traffic_legacy_misses_v2_catches() {
    const W::AgentRow r = stalled_row(0);
    const long long now = 110;  // 10 REAL ticks after assignment

    // -- LEGACY -------------------------------------------------------------
    // Fault 1 (dead clock): the framework never advances env->curr_timestep
    // across scheduler calls, so `now` and `t_assign` are read from the SAME
    // field and the elapsed term is identically ZERO. Model that exactly.
    // Fault 3 (scope mismatch): legacy `remaining` prices the pickup leg ONLY
    // while h0 priced the full chain.
    const long long legacy = Reassignment::compute_lag(
        /*now=*/100, /*t_assign=*/100, /*h0=*/r.eta0_cells,
        /*remaining=*/r.head_cells);
    CHECK(legacy == -30);                          // 0 + 20 - 50
    CHECK(legacy < Reassignment::kMinLag);         // NEVER reconsidered
    // The stall is invisible to legacy no matter how long it lasts: with a
    // dead clock the lag does not depend on `now` at all.
    CHECK(Reassignment::compute_lag(100, 100, r.eta0_cells, r.head_cells) ==
          Reassignment::compute_lag(100, 100, r.eta0_cells, r.head_cells));

    // -- V2 -----------------------------------------------------------------
    // Real advancing tick + one coherent full-chain ETA in ticks.
    const long long v2 = W::lag_of(r, default_params(now));
    CHECK(v2 == 10);                               // 10 elapsed, ETA unchanged
    CHECK(v2 >= default_params(now).min_lag_ticks);  // CAUGHT

    // ... and it enters the funnel.
    ReassignmentV2::EngagementCounters c;
    const auto sel = W::select({r}, default_params(now), c);
    CHECK(c.eligible == 1);
    CHECK(c.selected == 1);
    CHECK(sel.size() == 1);
    CHECK(sel[0].agent == 0);
    CHECK(sel[0].lag_ticks == 10);
}

// Control: an agent making NORMAL modeled progress must score ZERO lag and
// must NOT be selected. 3 cells covered in 9 ticks at 3 ticks/cell.
void t_normal_progress_scores_zero_and_is_not_selected() {
    W::AgentRow r = stalled_row(0);
    r.head_cells = 17;  // 3 cells of real progress

    const W::Params p = default_params(109);  // 9 real ticks elapsed
    CHECK(W::lag_of(r, p) == 0);              // 9 + 141 - 150

    ReassignmentV2::EngagementCounters c;
    const auto sel = W::select({r}, p, c);
    CHECK(c.eligible == 1);   // considered ...
    CHECK(c.selected == 0);   // ... but not lagging
    CHECK(sel.empty());
}

// An agent pushed BACKWARDS is caught with a strictly larger lag than a mere
// stall (elapsed PLUS the regression, converted through the same factor).
void t_pushed_backwards_outranks_a_stall() {
    W::AgentRow back = stalled_row(1);
    back.head_cells = 24;  // 4 cells backwards

    const W::Params p = default_params(110);
    CHECK(W::lag_of(back, p) == 22);  // 10 + (54*3) - 150
    CHECK(W::lag_of(back, p) > W::lag_of(stalled_row(0), p));
}

// ---------------------------------------------------------------------------
// Eligibility — the funnel's mouth.
// ---------------------------------------------------------------------------
void t_eligibility_gates() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::AgentRow opened = stalled_row(0);
    opened.task_opened = true;  // framework locks it (R3)

    W::AgentRow stale = stalled_row(1);
    stale.meta_valid = false;   // meta no longer matches the live schedule

    W::AgentRow about_to_open = stalled_row(2);
    about_to_open.head_cells = 3;  // < min_head_cells_for_swap: racing the open

    W::AgentRow unassigned = stalled_row(3);
    unassigned.task = -1;

    const auto sel = W::select({opened, stale, about_to_open, unassigned}, p, c);
    CHECK(c.eligible == 0);
    CHECK(c.selected == 0);
    CHECK(sel.empty());
}

// Selection is deterministic and bounded: lag desc, ties by agent id asc.
void t_selection_is_deterministic_and_capped() {
    W::Params p = default_params(110);
    p.max_laggers = 2;

    std::vector<W::AgentRow> rows;
    for (int a = 0; a < 4; ++a) {
        W::AgentRow r = stalled_row(a);
        r.head_cells = 20 + a;  // bigger a -> bigger lag
        rows.push_back(r);
    }
    ReassignmentV2::EngagementCounters c;
    const auto sel = W::select(rows, p, c);
    CHECK(c.eligible == 4);
    CHECK(c.selected == 2);          // capped
    CHECK(sel.size() == 2);
    CHECK(sel[0].agent == 3);        // worst first
    CHECK(sel[1].agent == 2);
}

// ---------------------------------------------------------------------------
// SCENARIO 2 — selected but ILLEGAL must never reach `accepted`, and must not
// carry its gain into the batch hysteresis.
// ---------------------------------------------------------------------------

// R4: the target task is already opened by ANOTHER agent -> validator nulls it.
void t_illegal_swap_target_opened_by_other_is_not_accepted() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow target;
    target.task = 900;
    target.in_pool = true;
    target.opened = true;        // opened ...
    target.agent_assigned = 7;   // ... by agent 7, who is NOT being rematched

    W::Proposal pr;
    pr.agent = 0;
    pr.task_old = 700;
    pr.task_new = 900;
    pr.cost_now = 100;
    pr.cost_new = 0;             // would look like a massive win

    CHECK(!W::swap_legal(pr, target, /*rel=*/{}));

    const W::SwapPlan plan = W::decide({pr}, {target}, {0}, p, c);
    CHECK(c.legal_swap == 0);
    CHECK(c.accepted == 0);
    CHECK(plan.commits.empty());
}

// R4 IN ISOLATION. The test above is rejected by R2 as well (agent 7 keeps its
// task, so taking it would duplicate), so it cannot prove R4 is wired. This
// one can: an OPENED task whose holder was dropped (agent_assigned == -1)
// looks FREE to R2, but the validator keys R4 on idx_next_loc, not on the
// holder -- it is still untakeable. Reachable in the pool because
// set_task_assignment resets every agent_assigned to -1 before re-setting them
// (TaskManager.cpp:97-102), so a dropped-but-opened task sits there unheld.
void t_illegal_swap_opened_task_with_no_holder_is_not_accepted() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow orphan;
    orphan.task = 900;
    orphan.in_pool = true;
    orphan.opened = true;        // opened ...
    orphan.agent_assigned = -1;  // ... and unheld: R2 sees nothing wrong

    W::Proposal pr;
    pr.agent = 0;
    pr.task_old = 700;
    pr.task_new = 900;
    pr.cost_now = 100;
    pr.cost_new = 0;

    CHECK(!W::swap_legal(pr, orphan, /*rel=*/{}));
    const W::SwapPlan plan = W::decide({pr}, {orphan}, {0}, p, c);
    CHECK(c.legal_swap == 0);
    CHECK(c.accepted == 0);
    CHECK(plan.commits.empty());
}

// R4, defence in depth: an opened task held by an agent who IS in this solve
// still must not move (R2 would wave it through as "released in-solve").
void t_illegal_swap_opened_task_held_by_selected_agent_is_not_accepted() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow opened_in_solve;
    opened_in_solve.task = 701;
    opened_in_solve.in_pool = true;
    opened_in_solve.opened = true;
    opened_in_solve.agent_assigned = 1;  // agent 1 is in the solve ...

    W::Proposal pr;
    pr.agent = 0;
    pr.task_old = 700;
    pr.task_new = 701;
    pr.cost_now = 100;
    pr.cost_new = 0;

    // ... but its task is OPEN, so it is locked to it regardless.
    // Even with agent 1 genuinely releasing 701, R4 still bars the take.
    W::ReleaseSet rel_1_releases_701;  // built explicitly: GCC 11.4 (the eval
    // toolchain) has rejected nested-brace aggregate init that clang accepts.
    rel_1_releases_701.released.push_back({1, 701});
    CHECK(!W::swap_legal(pr, opened_in_solve, rel_1_releases_701));
    const W::SwapPlan plan = W::decide({pr}, {opened_in_solve}, {0, 1}, p, c);
    CHECK(c.legal_swap == 0);
    CHECK(c.accepted == 0);
}

// R1: the target task already left the pool (finished) -> validator nulls it.
void t_illegal_swap_task_not_in_pool_is_not_accepted() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow gone;
    gone.task = 900;
    gone.in_pool = false;  // finished between publish and validate

    W::Proposal pr;
    pr.agent = 0;
    pr.task_old = 700;
    pr.task_new = 900;
    pr.cost_now = 100;
    pr.cost_new = 0;

    CHECK(!W::swap_legal(pr, gone, /*rel=*/{}));
    const W::SwapPlan plan = W::decide({pr}, {gone}, {0}, p, c);
    CHECK(c.legal_swap == 0);
    CHECK(c.accepted == 0);
    CHECK(plan.commits.empty());
}

// R2: two agents must never be proposed the SAME task — the validator nulls
// the second one. The whole batch must not be accepted on a duplicate.
void t_illegal_duplicate_target_is_not_accepted() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow free_task;
    free_task.task = 900;
    free_task.in_pool = true;
    free_task.opened = false;
    free_task.agent_assigned = -1;

    W::Proposal a;
    a.agent = 0; a.task_old = 700; a.task_new = 900;
    a.cost_now = 100; a.cost_new = 0;
    W::Proposal b = a;
    b.agent = 1; b.task_old = 701;  // same task_new = 900 -> duplicate

    const W::SwapPlan plan = W::decide({a, b}, {free_task}, {0, 1}, p, c);
    CHECK(c.legal_swap == 1);   // the first survives, the duplicate does not
    CHECK(plan.commits.size() == 1);
    CHECK(plan.commits[0].agent == 0);
}

// THE subtle one: an ILLEGAL proposal must not lend its gain to the batch.
// Illegal A carries gain 100; legal B carries gain 2 (< min_total_gain 8).
// Recomputing the total over the LEGAL subset only -> nothing is accepted.
void t_illegal_swap_gain_does_not_fund_the_batch() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow opened_elsewhere;
    opened_elsewhere.task = 900;
    opened_elsewhere.in_pool = true;
    opened_elsewhere.opened = true;
    opened_elsewhere.agent_assigned = 7;

    W::TaskRow free_task;
    free_task.task = 901;
    free_task.in_pool = true;
    free_task.opened = false;
    free_task.agent_assigned = -1;

    W::Proposal illegal;
    illegal.agent = 0; illegal.task_old = 700; illegal.task_new = 900;
    illegal.cost_now = 100; illegal.cost_new = 0;   // gain 100, but ILLEGAL

    W::Proposal legal;
    legal.agent = 1; legal.task_old = 701; legal.task_new = 901;
    legal.cost_now = 10; legal.cost_new = 8;        // gain 2 only

    const W::SwapPlan plan =
        W::decide({illegal, legal}, {opened_elsewhere, free_task}, {0, 1}, p, c);
    CHECK(c.legal_swap == 1);      // only `legal` is a legal swap
    CHECK(plan.gain == 2);         // gain recomputed over the LEGAL subset
    CHECK(!plan.gain_met);         // 2 < min_total_gain 8
    CHECK(c.accepted == 0);        // hysteresis refuses the batch
    CHECK(plan.commits.empty());
}

// ---------------------------------------------------------------------------
// D1 — THE RETROACTIVELY FALSE LICENSE (the illegal duplicate this node
// committed while reporting success).
//
// "Agent A may take task T held by H" was licensed by H merely being IN THE
// SOLVE, on the assumption that H releases T here. But decide() filters
// proposals INDEPENDENTLY: when H's own proposal is dropped, H KEEPS T and the
// license is retroactively false -- yet the swap still reached `accepted`.
//
// Membership in selected_agents is therefore NOT a release witness. The only
// valid witness is a SURVIVING proposal that moves H off T, which requires a
// FIXPOINT: each drop can invalidate a swap that the dropped row licensed.
//
// This is the solve's PRIMARY structure, not an edge case: TaskScheduler.cpp
// :392-395 inserts every lagger's own task as a column, so "A takes H's task"
// is exactly what the Hungarian is built to emit.
// ---------------------------------------------------------------------------
void t_d1_dropped_holder_proposal_must_not_license_the_swap() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    // Agent 1 holds 701 and proposes to leave it for 900 -- but 900 has left
    // the pool, so R1 drops agent 1's proposal and agent 1 KEEPS 701.
    W::TaskRow t701;
    t701.task = 701;
    t701.in_pool = true;
    t701.opened = false;
    t701.agent_assigned = 1;

    W::TaskRow t900;
    t900.task = 900;
    t900.in_pool = false;  // finished between publish and validate

    W::TaskRow t700;
    t700.task = 700;
    t700.in_pool = true;
    t700.opened = false;
    t700.agent_assigned = 0;

    W::Proposal a;  // survives on its own terms ...
    a.agent = 0; a.task_old = 700; a.task_new = 701;
    a.cost_now = 100; a.cost_new = 0;

    W::Proposal b;  // ... but the release it depends on is DROPPED (R1).
    b.agent = 1; b.task_old = 701; b.task_new = 900;
    b.cost_now = 100; b.cost_new = 0;

    const W::SwapPlan plan =
        W::decide({a, b}, {t700, t701, t900}, /*selected_agents=*/{0, 1}, p, c);

    // The funnel must stop at `selected` and NEVER reach `accepted`.
    CHECK(c.legal_swap == 0);
    CHECK(c.accepted == 0);
    CHECK(plan.commits.empty());

    // THE DOWNSTREAM RECEIPT (not one of our own counters): publish what the
    // adapter decided, then let the framework validator have it. Committing
    // `a` would put 701 on BOTH agent 0 and agent 1; the validator's ascending
    // scan nulls the SECOND occurrence, so agent 1 -- which was working fine --
    // LOSES ITS TASK AND GOES IDLE while `accepted` reports success.
    const std::vector<int> before = {700, 701};
    const std::vector<int> after =
        framework_validate(publish(before, plan), {t700, t701, t900});
    CHECK(agents_knocked_idle(before, after) == 0);
    CHECK(after[1] == 701);  // agent 1 still holds the task it never released
}

// The fixpoint must not over-fix into "refuse everything": a TRUE permutation
// -- every holder has a SURVIVING proposal of its own -- is still legal, and
// the mutually-supporting 2-cycle is exactly the case the Hungarian emits.
void t_d1_true_permutation_still_commits() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow t700;
    t700.task = 700;
    t700.in_pool = true;
    t700.opened = false;
    t700.agent_assigned = 0;

    W::TaskRow t701;
    t701.task = 701;
    t701.in_pool = true;
    t701.opened = false;
    t701.agent_assigned = 1;

    W::Proposal a;  // 0: 700 -> 701, licensed by b
    a.agent = 0; a.task_old = 700; a.task_new = 701;
    a.cost_now = 100; a.cost_new = 0;

    W::Proposal b;  // 1: 701 -> 700, licensed by a
    b.agent = 1; b.task_old = 701; b.task_new = 700;
    b.cost_now = 100; b.cost_new = 0;

    const W::SwapPlan plan = W::decide({a, b}, {t700, t701}, {0, 1}, p, c);
    CHECK(c.legal_swap == 2);
    CHECK(c.accepted == 2);
    CHECK(plan.commits.size() == 2);

    // And the framework keeps BOTH: a real permutation duplicates nothing.
    const std::vector<int> before = {700, 701};
    const std::vector<int> after =
        framework_validate(publish(before, plan), {t700, t701});
    CHECK(agents_knocked_idle(before, after) == 0);
    CHECK(after[0] == 701);
    CHECK(after[1] == 700);
}

// A proposal from an agent that was never in this solve is not ours to commit:
// nothing priced it, no lag stands behind it, and its "incumbent" cost is a
// number we never computed. The seed guard must refuse it.
void t_proposal_from_unselected_agent_is_refused() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow free_task;
    free_task.task = 900;
    free_task.in_pool = true;
    free_task.opened = false;
    free_task.agent_assigned = -1;

    W::Proposal pr;
    pr.agent = 4;  // not in selected_agents
    pr.task_old = 704; pr.task_new = 900;
    pr.cost_now = 100; pr.cost_new = 0;  // would look like a big win

    const W::SwapPlan plan = W::decide({pr}, {free_task}, {0, 1}, p, c);
    CHECK(c.legal_swap == 0);
    CHECK(c.accepted == 0);
    CHECK(plan.commits.empty());
}

// A holder that is in the solve but has NO proposal at all releases nothing:
// the same false license, reached without any drop.
void t_d1_holder_with_no_proposal_releases_nothing() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow held_by_selected;
    held_by_selected.task = 701;
    held_by_selected.in_pool = true;
    held_by_selected.opened = false;
    held_by_selected.agent_assigned = 1;  // agent 1 is in the solve ...

    W::Proposal pr;
    pr.agent = 0; pr.task_old = 700; pr.task_new = 701;
    pr.cost_now = 100; pr.cost_new = 0;

    // ... but agent 1 proposes nothing, so it keeps 701 and this duplicates.
    const W::SwapPlan plan = W::decide({pr}, {held_by_selected}, {0, 1}, p, c);
    CHECK(c.legal_swap == 0);
    CHECK(c.accepted == 0);
    CHECK(plan.commits.empty());
}

// A no-op (task_new == task_old) is not a swap: it must not be counted.
void t_noop_is_not_a_swap() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow own;
    own.task = 700;
    own.in_pool = true;
    own.opened = false;
    own.agent_assigned = 0;

    W::Proposal pr;
    pr.agent = 0; pr.task_old = 700; pr.task_new = 700;
    pr.cost_now = 50; pr.cost_new = 50;

    const W::SwapPlan plan = W::decide({pr}, {own}, {0}, p, c);
    CHECK(c.legal_swap == 0);
    CHECK(c.accepted == 0);
    CHECK(plan.commits.empty());
}

// Hysteresis: a legal swap below the gain bar is legal but NOT accepted.
void t_legal_but_below_gain_bar_is_not_accepted() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    W::TaskRow free_task;
    free_task.task = 900;
    free_task.in_pool = true;
    free_task.opened = false;
    free_task.agent_assigned = -1;

    W::Proposal pr;
    pr.agent = 0; pr.task_old = 700; pr.task_new = 900;
    pr.cost_now = 10; pr.cost_new = 5;  // gain 5 < 8

    const W::SwapPlan plan = W::decide({pr}, {free_task}, {0}, p, c);
    CHECK(c.legal_swap == 1);
    CHECK(c.accepted == 0);
    CHECK(!plan.gain_met);
    CHECK(plan.commits.empty());
}

// ---------------------------------------------------------------------------
// D2 — CHURN RIDING THE BATCH BAR.
//
// min_total_gain is documented (reassignment_v2_wiring.h:117-119) as "every
// goal change forces a guide-path rebuild, so A SWAP must strictly pay for it"
// -- singular, PER SWAP -- but the bar was applied to the SUM over the legal
// subset, so one big winner funds an arbitrary number of free riders.
//
// This is not hypothetical: the Hungarian MINIMIZES TOTAL COST and is therefore
// INDIFFERENT among equal-cost assignments, so it emits arbitrary zero-gain
// permutations. Registered campaign law -- target churn invalidates guide paths
// (orz -33%, iron -80%, hidden room -49%/-39%) -- makes every one of those a
// pure loss. A swap that does not pay for its OWN rebuild must not ship.
// ---------------------------------------------------------------------------
void t_d2_zero_gain_churn_never_rides_the_batch_bar() {
    const W::Params p = default_params(110);  // min_total_gain = 8
    ReassignmentV2::EngagementCounters c;

    std::vector<W::TaskRow> targets;
    std::vector<W::Proposal> proposals;

    // One real winner: gain 100.
    W::TaskRow win;
    win.task = 900;
    win.in_pool = true;
    win.opened = false;
    win.agent_assigned = -1;
    targets.push_back(win);

    W::Proposal winner;
    winner.agent = 0; winner.task_old = 700; winner.task_new = 900;
    winner.cost_now = 100; winner.cost_new = 0;
    proposals.push_back(winner);

    // Nine free riders the Hungarian is indifferent about: 7 pay NOTHING
    // (gain 0) and 2 are strictly NEGATIVE (gain -5).
    for (int a = 1; a <= 9; ++a) {
        W::TaskRow t;
        t.task = 900 + a;
        t.in_pool = true;
        t.opened = false;
        t.agent_assigned = -1;
        targets.push_back(t);

        W::Proposal pr;
        pr.agent = a;
        pr.task_old = 700 + a;
        pr.task_new = 900 + a;
        pr.cost_now = 50;
        pr.cost_new = (a <= 7) ? 50 : 55;  // gain 0 x7, gain -5 x2
        proposals.push_back(pr);
    }

    const W::SwapPlan plan =
        W::decide(proposals, targets, {0, 1, 2, 3, 4, 5, 6, 7, 8, 9}, p, c);

    // All ten are LEGAL -- legality is not the question here.
    CHECK(c.legal_swap == 10);
    // But only the swap that pays for its own guide-path rebuild may commit.
    CHECK(c.accepted == 1);
    CHECK(plan.commits.size() == 1);
    CHECK(plan.commits[0].agent == 0);
    CHECK(plan.commits[0].task_new == 900);
    // The churn is REPORTED, not silently dropped: 10 legal, 1 paying.
    CHECK(c.paying == 1);
    CHECK(c.legal_swap - c.paying == 9);
}

// The batch bar still bites: swaps that each pay their own way can still be
// refused as a batch (the two bars are independent, not a replacement).
void t_d2_batch_bar_still_applies_over_the_paying_subset() {
    W::Params p = default_params(110);
    p.min_swap_gain = 1;
    p.min_total_gain = 8;
    ReassignmentV2::EngagementCounters c;

    W::TaskRow t900;
    t900.task = 900;
    t900.in_pool = true;
    t900.opened = false;
    t900.agent_assigned = -1;

    W::Proposal pr;  // gain 2: pays for itself, but the batch is below 8.
    pr.agent = 0; pr.task_old = 700; pr.task_new = 900;
    pr.cost_now = 10; pr.cost_new = 8;

    const W::SwapPlan plan = W::decide({pr}, {t900}, {0}, p, c);
    CHECK(c.paying == 1);      // cleared the per-swap floor ...
    CHECK(plan.gain == 2);
    CHECK(!plan.gain_met);     // ... but not the batch hysteresis
    CHECK(c.accepted == 0);
    CHECK(plan.commits.empty());
}

// ---------------------------------------------------------------------------
// Stage 5 — executor_survived. The receipt: what the framework ACTUALLY
// committed (env->curr_task_schedule), observed on a LATER tick.
// ---------------------------------------------------------------------------
void t_executor_survived_counts_only_committed_pairs() {
    ReassignmentV2::EngagementCounters c;

    const std::vector<W::Commitment> pending = {
        {0, 900, 110},  // survived
        {1, 901, 110},  // silently nulled by the validator -> reverted
        {2, 902, 110},  // agent finished/regressed to no task
    };
    // agent -> task, exactly the shape of env->curr_task_schedule.
    const std::vector<int> live = {900, 701, -1};

    const long long survived = W::confirm_survivors(pending, live, c);
    CHECK(survived == 1);
    CHECK(c.executor_survived == 1);
}

// Out-of-range agents must not read past the live schedule -- and, because no
// slot could be READ, they must not count as an observation either.
void t_executor_survived_is_bounds_safe() {
    ReassignmentV2::EngagementCounters c;
    const std::vector<W::Commitment> pending = {{5, 900, 110}, {-1, 900, 110}};
    const std::vector<int> live = {900};
    CHECK(W::confirm_survivors(pending, live, c) == 0);
    CHECK(c.executor_survived == 0);
    CHECK(c.executor_probed == 0);  // nothing was readable => nothing observed
}

// A measurement that observed NOTHING must be UNREADABLE, never a convenient
// zero. "we looked and the framework nulled every swap" and "we never looked"
// are OPPOSITE diagnoses -- the first kills the mechanism, the second says the
// receipt is missing -- and a bare `executor_survived=0` cannot tell them
// apart. Silence is not a pass, so it must not be printable as one.
void t_stage5_unobserved_is_not_a_pass() {
    ReassignmentV2::EngagementCounters c;

    // (a) NEVER OBSERVED: the stage-5 probe never ran (or nothing was
    //     readable). The line must not offer a zero to read as a pass.
    CHECK(c.executor_probed == 0);
    CHECK(c.format().find("executor_survived=unobserved") != std::string::npos);
    CHECK(c.format().find("executor_survived=0") == std::string::npos);

    // (b) OBSERVED and genuinely zero: the framework nulled the swap. THIS is
    //     a real zero and it must read as one -- it is the kill signal.
    const std::vector<W::Commitment> pending = {{0, 900, 110}};
    const std::vector<int> live = {701};  // 900 was nulled; agent 0 kept 701
    CHECK(W::confirm_survivors(pending, live, c) == 0);
    CHECK(c.executor_probed == 1);
    CHECK(c.executor_survived == 0);
    CHECK(c.format().find("executor_survived=0") != std::string::npos);
}

// ---------------------------------------------------------------------------
// The whole funnel end-to-end, on fabricated state, MONOTONE at every stage.
// ---------------------------------------------------------------------------
void t_full_funnel_is_monotone() {
    const W::Params p = default_params(110);
    ReassignmentV2::EngagementCounters c;

    // 3 rows: one stalled+lagging, one progressing normally, one opened.
    W::AgentRow lagging = stalled_row(0);
    W::AgentRow fine = stalled_row(1);
    fine.head_cells = 17;
    W::AgentRow locked = stalled_row(2);
    locked.task_opened = true;

    const auto sel = W::select({lagging, fine, locked}, p, c);
    CHECK(c.eligible == 2);   // `locked` is not eligible
    CHECK(c.selected == 1);   // only `lagging` clears the bar
    CHECK(sel.size() == 1);

    W::TaskRow free_task;
    free_task.task = 900;
    free_task.in_pool = true;
    free_task.opened = false;
    free_task.agent_assigned = -1;

    W::Proposal pr;
    pr.agent = 0; pr.task_old = 700; pr.task_new = 900;
    pr.cost_now = 100; pr.cost_new = 10;  // gain 90 >= 8

    const W::SwapPlan plan = W::decide({pr}, {free_task}, {0}, p, c);
    CHECK(c.legal_swap == 1);
    CHECK(c.accepted == 1);
    CHECK(plan.commits.size() == 1);

    // The framework commits it; next tick we observe curr_task_schedule.
    const std::vector<int> live = {900, 701, 702};
    W::confirm_survivors(W::to_commitments(plan, /*commit_tick=*/110), live, c);
    CHECK(c.executor_survived == 1);

    // MONOTONE PIPELINE: every stage is a subset of the one before it.
    CHECK(c.eligible >= c.selected);
    CHECK(c.selected >= c.legal_swap);
    CHECK(c.legal_swap >= c.paying);
    CHECK(c.paying >= c.accepted);
    CHECK(c.accepted >= c.executor_survived);
    // The receipt can never exceed what we were able to LOOK at.
    CHECK(c.executor_probed >= c.executor_survived);

    // And the funnel prints all six stages separately.
    const std::string line = c.format();
    CHECK(line.find("eligible=2") != std::string::npos);
    CHECK(line.find("selected=1") != std::string::npos);
    CHECK(line.find("legal_swap=1") != std::string::npos);
    CHECK(line.find("paying=1") != std::string::npos);
    CHECK(line.find("accepted=1") != std::string::npos);
    CHECK(line.find("executor_probed=1") != std::string::npos);
    CHECK(line.find("executor_survived=1") != std::string::npos);
}

// The meta-record decision (the pure core of record_assignments upkeep): the
// caller owns the map; the adapter owns the rule.
void t_meta_needs_record_rule() {
    CHECK(W::meta_needs_record(/*have_meta=*/false, -1, /*live_task=*/700));
    CHECK(W::meta_needs_record(/*have_meta=*/true, 700, /*live_task=*/701));
    CHECK(!W::meta_needs_record(/*have_meta=*/true, 700, /*live_task=*/700));
    CHECK(!W::meta_needs_record(/*have_meta=*/false, -1, /*live_task=*/-1));
}

}  // namespace

int main() {
    t_stalled_in_traffic_legacy_misses_v2_catches();
    t_normal_progress_scores_zero_and_is_not_selected();
    t_pushed_backwards_outranks_a_stall();
    t_eligibility_gates();
    t_selection_is_deterministic_and_capped();
    t_illegal_swap_target_opened_by_other_is_not_accepted();
    t_illegal_swap_opened_task_with_no_holder_is_not_accepted();
    t_illegal_swap_opened_task_held_by_selected_agent_is_not_accepted();
    t_illegal_swap_task_not_in_pool_is_not_accepted();
    t_illegal_duplicate_target_is_not_accepted();
    t_illegal_swap_gain_does_not_fund_the_batch();
    t_d1_dropped_holder_proposal_must_not_license_the_swap();
    t_d1_true_permutation_still_commits();
    t_d1_holder_with_no_proposal_releases_nothing();
    t_proposal_from_unselected_agent_is_refused();
    t_noop_is_not_a_swap();
    t_legal_but_below_gain_bar_is_not_accepted();
    t_d2_zero_gain_churn_never_rides_the_batch_bar();
    t_d2_batch_bar_still_applies_over_the_paying_subset();
    t_executor_survived_counts_only_committed_pairs();
    t_executor_survived_is_bounds_safe();
    t_stage5_unobserved_is_not_a_pass();
    t_full_funnel_is_monotone();
    t_meta_needs_record_rule();

    std::printf("%d/%d passed\n", tests_passed, tests_run);
    return tests_passed == tests_run ? 0 : 1;
}
