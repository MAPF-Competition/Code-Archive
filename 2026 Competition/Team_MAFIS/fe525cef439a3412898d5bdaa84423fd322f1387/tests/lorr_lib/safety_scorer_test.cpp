#include <cassert>
#include <cmath>
#include <iostream>
#include <unordered_set>
#include <vector>

#include "lorr_lib/AgentExecState.h"
#include "lorr_lib/SafetyScorer.h"

int main() {
    lorr::SafetyScorer::Config cfg;
    cfg.bottleneck_weight = 0.6f;
    cfg.lookahead = 5;

    lorr::SafetyScorer scorer(cfg);

    lorr::AgentExecState s;
    s.agent_id = 0;
    s.predicted_cell = 10;
    s.actual_cell = 10;
    s.on_bottleneck_path = false;

    // pDelay=0 => p_self = 1.0, no neighbors => p_nbrs=1.0, no bottleneck => weight=1.0
    float p = scorer.p_safe(s, /*pDelay_eff=*/0.0f, /*neighbor_count=*/0);
    assert(std::fabs(p - 1.0f) < 1e-5f);

    // pDelay=0.1, 5 actions lookahead => p_self = 0.9^5 ≈ 0.59049
    p = scorer.p_safe(s, 0.1f, 0);
    assert(std::fabs(p - 0.59049f) < 1e-3f);

    // With a neighbor imminent => p_nbrs decays (one neighbor: factor 0.9)
    p = scorer.p_safe(s, 0.0f, 1);
    assert(std::fabs(p - 0.9f) < 1e-3f);

    // Bottleneck path => weight 0.6
    s.on_bottleneck_path = true;
    s.next_bottleneck_tick = 2;
    p = scorer.p_safe(s, 0.0f, 0);
    assert(std::fabs(p - 0.6f) < 1e-3f);

    std::cout << "safety_scorer_test ok\n";
    return 0;
}
