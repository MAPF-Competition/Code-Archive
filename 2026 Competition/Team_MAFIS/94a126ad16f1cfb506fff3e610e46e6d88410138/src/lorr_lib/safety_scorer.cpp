#include "lorr_lib/SafetyScorer.h"

#include <algorithm>
#include <cmath>

namespace lorr {

SafetyScorer::SafetyScorer(const Config& cfg) : cfg_(cfg) {}

float SafetyScorer::p_safe(const AgentExecState& s, float pDelay_eff, int neighbor_count) const {
    // p_self = (1 - pDelay_eff)^lookahead
    float p_self = 1.0f;
    float one_minus = std::max(0.0f, std::min(1.0f, 1.0f - pDelay_eff));
    for (int i = 0; i < cfg_.lookahead; ++i) p_self *= one_minus;

    // p_nbrs = factor^neighbor_count
    float p_nbrs = 1.0f;
    for (int i = 0; i < neighbor_count; ++i) p_nbrs *= cfg_.neighbor_delay_factor;

    // bottleneck weight
    float weight = 1.0f;
    if (s.on_bottleneck_path && s.next_bottleneck_tick >= 0 &&
        s.next_bottleneck_tick <= cfg_.bottleneck_window) {
        weight = cfg_.bottleneck_weight;
    }

    return p_self * p_nbrs * weight;
}

}  // namespace lorr
