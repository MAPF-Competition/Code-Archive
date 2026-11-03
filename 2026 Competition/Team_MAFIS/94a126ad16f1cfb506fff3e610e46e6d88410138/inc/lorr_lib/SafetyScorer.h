#pragma once

#include "lorr_lib/AgentExecState.h"

namespace lorr {

class SafetyScorer {
public:
    struct Config {
        float bottleneck_weight = 0.6f;   // multiplier when on bottleneck path within lookahead window
        int   lookahead = 5;              // ticks ahead to consider
        float neighbor_delay_factor = 0.9f;  // p_nbrs decays by this per imminent neighbor
        int   bottleneck_window = 3;      // ticks: apply bottleneck_weight only if next_bottleneck_tick <= this
    };

    explicit SafetyScorer(const Config& cfg);

    // Compute p_safe for one agent. Inputs:
    //   s: agent state
    //   pDelay_eff: blended delay probability
    //   neighbor_count: number of imminent neighbors approaching agent's path
    // Output: float in [0, 1].
    float p_safe(const AgentExecState& s, float pDelay_eff, int neighbor_count) const;

private:
    Config cfg_;
};

}  // namespace lorr
