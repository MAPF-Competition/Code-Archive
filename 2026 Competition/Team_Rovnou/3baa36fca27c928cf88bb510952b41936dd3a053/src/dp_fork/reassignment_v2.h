#pragma once
// ============================================================================
// REASSIGNMENT V2 (LORR_REASSIGN_V2, default OFF)
// -- dimensionally correct lag for ATPP-style local reassignment
// (plans/PLANVIZ_REVIEW_CORRECTION_PLAN.md §4 A0, §3.2).
//
// The legacy ATPP path (src/reassignment.h, untouched) has three semantic
// faults this header corrects at the pure-logic level:
//   1. DEAD CLOCK: it reads env->curr_timestep, which this framework never
//      advances across scheduler calls, so elapsed time is identically zero.
//      V2 takes `now_tick` / `assign_tick` as plain arguments; the CALLER
//      must source them from a real, advancing system tick.
//   2. UNIT MIXING: it adds simulator ticks to grid-cell distances. In this
//      framework agentMaxCounter==3 (one cell of motion costs up to 3 ticks
//      with rotations; CompetitionSystem.cpp writes it from
//      simulator.get_max_counter()). V2 converts cells -> ticks through an
//      EXPLICIT ticks_per_cell factor passed in by the caller, so the lag is
//      ONE coherent ETA quantity measured entirely in ticks.
//   3. SCOPE MISMATCH: legacy h0 prices the full errand chain while its
//      `remaining` prices only the current pickup leg, a large negative bias
//      on multi-stop tasks. V2 requires the SAME full-chain scope at both
//      endpoints (chain_cells at assignment AND at observation), so identical
//      untouched tail legs cancel exactly.
//
// Gate discipline (three-state, modeled EXACTLY on preopen_rematch_gate.h):
//   LORR_REASSIGN_V2   on/1 forces ON, off/0 forces OFF,
//                      unset -> per-map default (0 = OFF everywhere).
// The env is read ONCE per process (static cache); no per-call getenv. The
// per-map default ships 0 (OFF for ALL signatures = ZERO REGRESSION) until a
// measured remote ABBA flips a signature (an OWNER action, never in this
// pass). env_override wins over the map default in BOTH directions.
//
// OFF path (enabled()==false): nothing here is called from the scheduler, so
// the committed schedule is byte-identical to the incumbent. This header adds
// NO wiring; the TaskScheduler.cpp insertion is a later OWNER patch (the
// C0/A0 wiring order is owner-decided).
//
// Determinism: pure integer/string logic; worst-K selection orders by
// (lag desc, agent id asc), a strict total order over unique agent ids.
//
// Standalone-compilable, framework-free: <algorithm>/<cstdio>/<cstdlib>/
// <cstring>/<string>/<vector> plus a forward declaration of
// SharedEnvironment (the pointer is never dereferenced here). Unit tested by
// tests/reassignment_v2_test.cpp. No effect claim: correctness only.
//
// OWNER-WIRED (NOT in this pass): verify_knobs.py KNOB_MAP entry, bench.sh -e
// passthrough, the [Knobs] banner token, counter increments in the scheduler,
// and any per-signature default flip after a measured remote ABBA.
// ============================================================================

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

// Only a pointer is taken (never dereferenced here); a forward declaration
// keeps this header framework-free and standalone-compilable.
class SharedEnvironment;

namespace ReassignmentV2 {

// ---------------------------------------------------------------------------
// Gate (the preopen_rematch_gate.h tri-state idiom).
// ---------------------------------------------------------------------------

// PURE, UNCACHED tri-state parse of a LORR_REASSIGN_V2-shaped string:
//   nullptr/empty/garbage -> 0 (unset / fall through to the per-map default)
//   "on" / "1"            -> +1 (force ON)
//   "off" / "0"           -> -1 (force OFF)
// Uncached so tests can exercise every arm in one process; the cached
// env_override() below delegates to it exactly once.
inline int parse_tristate(const char* p) {
    if (p == nullptr || *p == '\0') return 0;
    if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
    if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
    return 0;
}

// PURE resolution: env override wins, else the per-map default. Exposed so
// the override-precedence logic is unit-testable without env.
inline bool resolve(int env_tri, int map_def) {
    return env_tri != 0 ? (env_tri > 0) : map_def > 0;
}

// LORR_REASSIGN_V2 three-state env override, read ONCE (static): no getenv
// on the hot path.
inline int env_override() {
    static const int v = parse_tristate(std::getenv("LORR_REASSIGN_V2"));
    return v;
}

// PER-MAP default (tri-state, 0 = fall through / OFF). Ships 0 for EVERY
// signature so the OFF path is byte-identical = ZERO REGRESSION. `env` is
// accepted so a future OWNER can dispatch a per-signature default here once a
// remote ABBA validates a class; today it is uniformly 0 and unused.
inline int map_default(const SharedEnvironment* /*env*/) { return 0; }

// THE single gate: env override wins, else the per-map default. `env` may be
// nullptr; the default is env-independent.
inline bool enabled(const SharedEnvironment* env) {
    return resolve(env_override(), map_default(env));
}

// Banner token for the [Knobs] line (prints the EFFECTIVE state so
// verify_knobs.py can assert engagement). OWNER wires this into the banner.
inline const char* banner_token(const SharedEnvironment* env) {
    return enabled(env) ? "reassign_v2=on" : "reassign_v2=off";
}

// ---------------------------------------------------------------------------
// One coherent ETA quantity (ticks).
// ---------------------------------------------------------------------------

// Converts a grid-cell distance to simulator ticks through the explicit
// action-model factor. The caller sources ticks_per_cell from the action
// model: agentMaxCounter==3 in this framework (one cell of motion costs up to
// 3 ticks with rotations). Keeping the factor a parameter (never a baked-in
// constant) is the fix for legacy fault 2 (unit mixing).
inline long long cells_to_ticks(long long cells, long long ticks_per_cell) {
    return cells * ticks_per_cell;
}

// Full-chain distance in cells: the current (head) leg's residual plus every
// untouched tail leg of the errand chain. Using this SAME shape at the
// assignment endpoint (head = full first leg) and at the observation endpoint
// (head = residual to the current waypoint) is the fix for legacy fault 3:
// identical untouched tails cancel exactly inside lag_ticks.
inline long long chain_cells(long long head_cells,
                             const std::vector<long long>& tail_legs_cells) {
    long long total = head_cells;
    for (const long long leg : tail_legs_cells) total += leg;
    return total;
}

// THE lag: elapsed ticks plus remaining ETA minus original ETA, all in ticks.
// Both eta0_ticks and remaining_ticks MUST be full-chain distances converted
// through the same cells_to_ticks factor (see lag_from_cells). `now_tick` and
// `assign_tick` MUST come from a real, advancing system tick — NEVER from
// env->curr_timestep, which this framework does not advance (legacy fault 1).
// Semantics: normal modeled progress -> 0; pure wait -> grows 1 per tick;
// moving away -> positive (elapsed plus the regression in ticks).
inline long long lag_ticks(long long now_tick, long long assign_tick,
                           long long eta0_ticks, long long remaining_ticks) {
    return (now_tick - assign_tick) + remaining_ticks - eta0_ticks;
}

// Convenience form: converts BOTH endpoints from cells through the SAME
// explicit ticks_per_cell factor, then delegates to lag_ticks. This is the
// documented call shape for the scheduler (eta0_cells and remaining_cells are
// both full-chain, e.g. via chain_cells).
inline long long lag_from_cells(long long now_tick, long long assign_tick,
                                long long eta0_cells, long long remaining_cells,
                                long long ticks_per_cell) {
    return lag_ticks(now_tick, assign_tick,
                     cells_to_ticks(eta0_cells, ticks_per_cell),
                     cells_to_ticks(remaining_cells, ticks_per_cell));
}

// ---------------------------------------------------------------------------
// Eligibility.
// ---------------------------------------------------------------------------

// Opened-task lock: the framework forbids reassigning a task once it is
// opened (TaskManager locks it when idx_next_loc > 0). The caller passes
// task_opened = (idx_next_loc > 0); an opened task is NEVER reassignable.
inline bool reassignable(bool task_opened) { return !task_opened; }

// ---------------------------------------------------------------------------
// Deterministic worst-K selection.
// ---------------------------------------------------------------------------

struct LagEntry {
    int agent;
    long long lag_ticks;
};

// Keeps entries with lag >= min_lag_ticks, orders by lag descending with ties
// broken by agent id ascending (a strict total order over unique agent ids,
// so the result is deterministic), and truncates to max_count.
inline std::vector<LagEntry> select_worst_k(std::vector<LagEntry> entries,
                                            int max_count,
                                            long long min_lag_ticks) {
    std::vector<LagEntry> out;
    out.reserve(entries.size());
    for (const auto& e : entries) {
        if (e.lag_ticks >= min_lag_ticks) out.push_back(e);
    }
    std::sort(out.begin(), out.end(), [](const LagEntry& a, const LagEntry& b) {
        if (a.lag_ticks != b.lag_ticks) return a.lag_ticks > b.lag_ticks;
        return a.agent < b.agent;
    });
    if (max_count >= 0 && static_cast<int>(out.size()) > max_count) {
        out.resize(max_count);
    }
    return out;
}

// ---------------------------------------------------------------------------
// Engagement counters (plan §4 A0 GREEN criterion: the funnel stages are
// reported SEPARATELY). The scheduler increments these later — OWNER wiring;
// this header only defines the shape and the banner line.
// ---------------------------------------------------------------------------

// A MONOTONE pipeline: each stage is a subset of the one before it, so
//   eligible >= selected >= legal_swap >= paying >= accepted
//            >= executor_survived
// always holds. The stages are reported SEPARATELY and never aggregated,
// because the ratio between two ADJACENT stages is the diagnosis, and each drop
// means something different:
//   selected -> legal_swap   the validator would have nulled it
//   legal_swap -> paying     it did not pay for its own guide-path rebuild
//   paying -> accepted       the batch as a whole was not worth the solve
//   accepted -> survived     THE ONE THAT MATTERS: we proposed it and the
//                            framework did not take it (see executor_probed --
//                            a zero here is only readable once we have looked).
// reassignment_v2_wiring.h is what drives all six from the scheduler.
struct EngagementCounters {
    // Stage 1: rows that may be priced and swapped at all -- task unopened
    // (the framework locks an opened task), meta still live, and not already
    // so close to its waypoint that a swap would race the open.
    long long eligible = 0;
    // Stage 2: cleared the lag bar and entered the worst-K matrix.
    long long selected = 0;
    // Stage 3: a solved swap that would SURVIVE TaskManager's validator
    // (src/TaskManager.cpp:15-69, which silently nulls offending entries
    // rather than rejecting the schedule). LEGALITY ONLY -- the gain bar is
    // stage 4, and an illegal swap must never lend its gain to the batch.
    long long legal_swap = 0;
    // Stage 4: cleared the PER-SWAP gain floor -- it pays for its own
    // guide-path rebuild. legal_swap minus paying is the churn the Hungarian
    // emitted out of indifference and we refused to ship.
    long long paying = 0;
    // Stage 5: cleared the batch gain hysteresis and was COMMITTED to the
    // published schedule. This says only what we PROPOSED, never what stuck.
    long long accepted = 0;
    // Stage 6: THE RECEIPT -- the pair was still in env->curr_task_schedule on
    // a later tick, so the framework really did take it. `accepted` with no
    // `executor_survived` is an inert mechanism that looks like a working one;
    // this is the stage that tells them apart.
    long long executor_survived = 0;
    // How many commitments we could actually READ in the live schedule. This
    // exists so `executor_survived == 0` is never ambiguous: a zero with
    // executor_probed == 0 means WE NEVER LOOKED, which is the opposite
    // diagnosis from "we looked and the framework nulled everything". format()
    // refuses to print an unobserved stage as a zero -- silence is not a pass.
    long long executor_probed = 0;

    // One banner line for the log (the [REASSIGN_V2] token); consumers grep
    // the six stages independently, so no stage is aggregated into another.
    //
    // executor_survived prints as `unobserved` when no commitment was ever
    // readable. That is deliberate and load-bearing: a stage-6 zero is the KILL
    // signal (the framework nulled every swap we accepted), while a never-run
    // probe is a MISSING RECEIPT. Printing both as `=0` would let silence be
    // read as a measurement, so an unobserved stage is printed as something no
    // consumer can mistake for a count.
    std::string format() const {
        char surv[32];
        if (executor_probed == 0) {
            std::snprintf(surv, sizeof(surv), "unobserved");
        } else {
            std::snprintf(surv, sizeof(surv), "%lld", executor_survived);
        }
        char buf[256];
        std::snprintf(buf, sizeof(buf),
                      "[REASSIGN_V2] eligible=%lld selected=%lld "
                      "legal_swap=%lld paying=%lld accepted=%lld "
                      "executor_probed=%lld executor_survived=%s",
                      eligible, selected, legal_swap, paying, accepted,
                      executor_probed, surv);
        return std::string(buf);
    }
};

}  // namespace ReassignmentV2
