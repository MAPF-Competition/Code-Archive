#pragma once
// ============================================================================
// src/dp_fork/closed_loop_select.h -- CLOSED-LOOP candidate selection ranker.
//
// The correct objective for lifelong throughput is "expected task/errand
// completions per unit time under the real closed-loop policy", not congestion
// or distance. This ranker encodes that priority for choosing among candidate
// plans that have each been advanced through the PRODUCTION 4-step stage kernel:
//
//   1. prefix_completions  -- task/errand milestones actually reached in the
//                             executed prefix (the throughput ground truth).
//                             A real completion always outranks any distance or
//                             congestion improvement (cost != throughput).
//   2. chain_cost_to_go    -- the DENSE continuation value: remaining
//                             errand-chain travel time after the prefix
//                             (errand_chain_cost.h). This breaks the pervasive
//                             completion ties -- a 4-step prefix usually
//                             completes nothing, so without a dense value every
//                             candidate ties (the measured service_better=0/48
//                             degeneracy) and a bare distance proxy wins by
//                             accident. Lower == better.
//   3. tiebreak            -- final dense tie-break (e.g. -congestion), lower
//                             == better; the LAST resort, never primary.
//
// PURE: candidates carry pre-computed scalars, so the ranker has no dependency
// on the stage-kernel/rollout machinery and unit-tests in isolation. The live
// wiring supplies prefix_completions from the real ExecutorStage and
// chain_cost_to_go from errand_chain_cost.h over the post-prefix state.
// ============================================================================

#include <vector>

namespace DPFork::ClosedLoopSelect {

struct Candidate {
    int id = -1;
    long long prefix_completions = 0;  // higher is better (primary)
    long long chain_cost_to_go = 0;    // lower is better (dense continuation)
    long long tiebreak = 0;            // lower is better (last resort)
};

// Returns the id of the best candidate, or -1 if none. Deterministic: a full
// tie resolves to the smallest id so the choice is reproducible across runs.
inline int select_best(const std::vector<Candidate>& candidates) {
    const Candidate* best = nullptr;
    for (const Candidate& c : candidates) {
        if (best == nullptr) {
            best = &c;
            continue;
        }
        if (c.prefix_completions != best->prefix_completions) {
            if (c.prefix_completions > best->prefix_completions) best = &c;
            continue;
        }
        if (c.chain_cost_to_go != best->chain_cost_to_go) {
            if (c.chain_cost_to_go < best->chain_cost_to_go) best = &c;
            continue;
        }
        if (c.tiebreak != best->tiebreak) {
            if (c.tiebreak < best->tiebreak) best = &c;
            continue;
        }
        if (c.id < best->id) best = &c;
    }
    return best != nullptr ? best->id : -1;
}

}  // namespace DPFork::ClosedLoopSelect
