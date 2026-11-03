#pragma once

#include <unordered_set>

#include "lorr_lib/AgentExecState.h"
#include "lorr_lib/DriftDetector.h"
#include "lorr_lib/SafetyScorer.h"

namespace lorr {

class GoStopPolicy {
public:
    struct Config {
        float tau = 0.5f;
        int   lookahead = 5;
        int   drift_threshold = 3;
        float bottleneck_weight = 0.6f;
        float neighbor_delay_factor = 0.9f;
        int   bottleneck_window = 3;
    };

    enum class Decision {
        GO,
        STOP_BLOCKED,   // target cell occupied
        STOP_UNSAFE,    // p_safe < tau
        WAIT_STALE,     // drift detected
    };

    explicit GoStopPolicy(const Config& cfg);

    // Input:
    //   s: agent state
    //   next_action_target_cell: cell the agent would move to if GO (-1 if not moving)
    //   pDelay_eff: blended delay probability
    //   neighbor_count: imminent neighbors
    //   occupied_cells: set of cells currently occupied by other agents (for cell-empty check)
    Decision decide(const AgentExecState& s,
                    int next_action_target_cell,
                    float pDelay_eff,
                    int neighbor_count,
                    const std::unordered_set<int>& occupied_cells) const;

private:
    DriftDetector drift_;
    SafetyScorer  safety_;
    Config cfg_;
};

}  // namespace lorr
