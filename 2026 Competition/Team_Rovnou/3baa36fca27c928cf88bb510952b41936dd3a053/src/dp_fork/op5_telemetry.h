#pragma once
// ============================================================================
// OP5 TELEMETRY -- the [OP5] funnel line + the executor-reach engagement
// predicate (docs/FIVE_STEP_GENERATION_PLAN.md §7 F0, §8).
//
// L7 (the acc% funnel receipt): the KILLED op engine accepted only 5.9-7.8% of
// the ops it TRIED (distance-only). acc_pct = accepted/considered (won/tried)
// mirrors that ratio; the funnel below is published EVERY run so a single-digit
// acc% at F3 stops the campaign BEFORE any score is read. The four op counters
// form a MONOTONE narrowing pipeline -- generated (pool offered) >= valid (legal)
// >= considered (ranked/tried) >= accepted (won) -- so attrition is legible and
// no stage collapses onto another. Each counter names a pipeline STAGE and its
// UNIT (ops vs actions vs motions) so the funnel cannot be mis-multiplied (the
// "read the unit before you multiply it" receipt).
//
// ENGAGEMENT (§8, the atlas rule): the asserted quantity is what REACHES THE
// EXECUTOR -- committed_from_5slot / actions_committed >= 0.95 AND
// motions_staged > 0. Planner-side counters ALONE never prove engagement
// (L8: a knob may be a ceiling; assert the quantity moved). engaged() is the
// predicate a later gate calls.
//
// Determinism: acc_pct()/engaged() are DIAGNOSTIC predicates, never ordering
// keys, so their double arithmetic violates no ordering-determinism rule.
//
// Header-only, framework-free: <cstdio>/<string> only, plus op5_gate.h for the
// emit() guard (emit ONLY when enabled()).
// ============================================================================

#include <cstdio>
#include <string>

#include "op5_gate.h"

namespace DPFork {
namespace Op5 {

// The per-window outcome tag (complete-or-refuse, §1 / L12). NEVER a partial
// fleet and NEVER a 1-step PIBT fallback: a window the engine cannot serve
// completely is a complete all-W refuse that SAYS SO in its own counter.
enum class Outcome { GreedyComplete, AllWRefuse };

inline const char* outcome_token(Outcome o) {
    return o == Outcome::GreedyComplete ? "greedy_complete" : "all_w_refuse";
}

// --- the funnel -------------------------------------------------------------
// Units are load-bearing: *ops* are candidate 5-slot operations; *actions* are
// committed executor slots (commit_slots per robot); *motions* are non-wait
// staged actions that reach the executor's wire.
struct Op5Funnel {
    long long ops_generated = 0;       // ops the pool produced for the fleet
    long long ops_valid = 0;           // ops that passed wall/action legality
    long long ops_considered = 0;      // ops the joint selection actually ranked
    long long ops_accepted = 0;        // ops that won a robot's assignment
    long long actions_committed = 0;   // executor action slots committed
    long long committed_from_5slot = 0;  // THE MANDATE COUNTER: committed
                                         // actions whose source op had 5
                                         // evaluated slots (§1)
    long long motions_staged = 0;      // non-wait actions reaching the executor
    int race_workers = 0;              // independent searches that produced candidates
    long long race_iterations = 0;     // completed destroy/rebuild trials
    long long race_wall_us = 0;        // shared-deadline race wall time
    Outcome outcome = Outcome::AllWRefuse;  // this window's complete-or-refuse tag

    void reset() { *this = Op5Funnel{}; }

    // acc_pct = 100 * accepted / CONSIDERED (won / tried) -- a PERCENT; L7's
    // single-digit bar reads this field. The denominator is ops_considered (the
    // ops the greedy joint selection actually ranked), NOT ops_generated: with
    // generated = the full pool offered (~128/robot) a healthy fleet that keeps one
    // op per robot would land near 1/128 (~0.8%) and trip the kill-gate falsely.
    // accepted/considered is the reference's "accepted X% of tried" meaning (the
    // killed engine's 5.9-7.8% signature). considered==0 -> 0 (no divide-by-zero).
    double acc_pct() const {
        if (ops_considered <= 0) return 0.0;
        return 100.0 * static_cast<double>(ops_accepted) /
               static_cast<double>(ops_considered);
    }

    // Executor-reach engagement (§8): >=95% of committed actions descend from a
    // 5-slot op AND real motion reached the executor. Zero committed or zero
    // staged is NOT engaged, whatever the planner-side ratio says.
    bool engaged() const {
        if (motions_staged <= 0) return false;
        if (actions_committed <= 0) return false;
        return static_cast<double>(committed_from_5slot) >=
               0.95 * static_cast<double>(actions_committed);
    }
};

// The ONE [OP5] line (§7 F0). op5=on is literal: emit() only fires when the
// gate is ON, so a line in the log always means the engine ran.
inline std::string format_line(const Op5Funnel& f) {
    char buf[420];
    std::snprintf(
        buf, sizeof(buf),
        "[OP5] owner=planner op5=on generated=%lld valid=%lld considered=%lld "
        "accepted=%lld committed=%lld committed_from_5slot=%lld staged=%lld "
        "outcome=%s acc_pct=%.2f race_workers=%d race_iterations=%lld "
        "race_wall_us=%lld",
        f.ops_generated, f.ops_valid, f.ops_considered, f.ops_accepted,
        f.actions_committed, f.committed_from_5slot, f.motions_staged,
        outcome_token(f.outcome), f.acc_pct(), f.race_workers,
        f.race_iterations, f.race_wall_us);
    return std::string(buf);
}

// Emit the [OP5] line ONLY when the gate is enabled (§7 F0). A no-op on the OFF
// path, so the incumbent's log is byte-identical.
inline void emit(const Op5Funnel& f, std::FILE* out = stderr) {
    if (!enabled()) return;
    std::fprintf(out, "%s\n", format_line(f).c_str());
}

}  // namespace Op5
}  // namespace DPFork
