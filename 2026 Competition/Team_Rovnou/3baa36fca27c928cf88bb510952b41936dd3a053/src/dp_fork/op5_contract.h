#pragma once
// ============================================================================
// OP5 INVARIANT CONTRACTS -- the three atlas-campaign invariants imported as
// TEST SCAFFOLDS the later nodes (F3 joint assignment, F5 commit) must satisfy
// (docs/FIVE_STEP_GENERATION_PLAN.md §7 F0, §1, L12).
//
// These are reusable predicates, unit-tested NOW at F0 so the contracts exist
// before the code that must honour them:
//   (a) is_complete_or_refuse       -- §1 / L12 complete-or-refuse output.
//   (b) committed_actions_five_slot_backed -- §1 the >=5 evaluation mandate.
//   (c) off_path_identical          -- L12 the OFF-path byte-identity contract.
//
// FleetResult is a MINIMAL model of one window's fleet output; the real engine
// fills a richer structure, but every later node must keep its output shaped so
// these predicates pass. Header-only, framework-free (<vector> + the Outcome
// tag from op5_telemetry.h).
// ============================================================================

#include <vector>

#include "op5_telemetry.h"

namespace DPFork {
namespace Op5 {

// A window's committed fleet output. `per_robot[r]` is robot r's committed
// action slots this window ('F' forward, 'R' CW, 'C' CCW, 'W' wait); a COMPLETE
// result has exactly `fleet` entries.
struct FleetResult {
    std::vector<std::vector<char>> per_robot;
    Outcome outcome = Outcome::AllWRefuse;
};

// (a) COMPLETE-OR-REFUSE (§1, L12). A window's output is EITHER a full-fleet
// vector (one entry per robot) OR a documented all-W refuse (full-fleet AND
// every committed action is Wait). It is NEVER a partial fleet, and NEVER a
// silent 1-step PIBT fallback dressed as the engine. A result TAGGED
// AllWRefuse that hides a real motion is rejected -- the tag must not lie.
inline bool is_complete_or_refuse(const FleetResult& r, int fleet) {
    if (fleet < 0) return false;
    if (static_cast<int>(r.per_robot.size()) != fleet) return false;  // partial
    if (r.outcome == Outcome::AllWRefuse) {
        for (const std::vector<char>& slots : r.per_robot)
            for (char a : slots)
                if (a != 'W') return false;  // a refuse must be all-W
    }
    return true;
}

// (b) THE >=5 EVALUATION ASSERT (§1). Every committed action must descend from
// an op whose evaluation horizon was >= 5 slots. The commit node records, per
// committed action, how many slots its source op was evaluated over;
// `source_op_eval_slots` is that list and none may be < required_slots (5). An
// empty commit is vacuously satisfied (an all-W refuse commits from WWWWW,
// itself a 5-slot op, so in practice the list is never empty at engage time).
inline bool committed_actions_five_slot_backed(
    const std::vector<int>& source_op_eval_slots, int required_slots = 5) {
    for (int n : source_op_eval_slots)
        if (n < required_slots) return false;
    return true;
}

// (c) OFF-PATH IDENTITY (L12, the swap contract). When LORR_OP5 is OFF the swap
// gate is never entered, so the engine output must byte-equal the incumbent
// rollout (env never mutated, `decided` restored). F5's OFF-path test compares
// engine-OFF output against incumbent output through this one predicate.
template <class T>
inline bool off_path_identical(const T& off_output, const T& incumbent_output) {
    return off_output == incumbent_output;
}

}  // namespace Op5
}  // namespace DPFork
