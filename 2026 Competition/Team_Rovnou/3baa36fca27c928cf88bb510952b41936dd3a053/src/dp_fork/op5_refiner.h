#pragma once

// Incumbent-preserving OP5 adoption policy. Current-errand completions observed
// by the planner's executable prefix replay are lexicographically primary;
// the existing flow-aware block score breaks ties. This keeps an OP5 candidate
// from buying distance progress by sacrificing an incumbent completion.

#include <algorithm>
#include <limits>

#include "refine.h"

namespace DPFork {
namespace Op5 {

struct PrefixScore {
    long long completed_errands = 0;
    long long tie_break_score = 0;
};

inline Refine::RefineCandidate make_refine_candidate(
        const PrefixScore& incumbent, const PrefixScore& candidate,
        bool feasible) {
    if (!feasible ||
        candidate.completed_errands < incumbent.completed_errands) {
        return {0, false};
    }
    if (candidate.completed_errands == incumbent.completed_errands) {
        return {candidate.tie_break_score, true};
    }
    const long long best_score = std::max(
        incumbent.tie_break_score, candidate.tie_break_score);
    if (best_score == std::numeric_limits<long long>::max()) {
        return {0, false};
    }
    return {best_score + 1, true};
}

}  // namespace Op5
}  // namespace DPFork
