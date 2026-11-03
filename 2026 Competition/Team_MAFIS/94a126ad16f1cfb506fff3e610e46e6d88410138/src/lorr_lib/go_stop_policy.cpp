#include "lorr_lib/GoStopPolicy.h"

namespace lorr {

GoStopPolicy::GoStopPolicy(const Config& cfg)
    : safety_([&]{
          SafetyScorer::Config c;
          c.bottleneck_weight = cfg.bottleneck_weight;
          c.lookahead = cfg.lookahead;
          c.neighbor_delay_factor = cfg.neighbor_delay_factor;
          c.bottleneck_window = cfg.bottleneck_window;
          return c;
      }()),
      cfg_(cfg) {
    drift_.set_drift_threshold(cfg.drift_threshold);
}

GoStopPolicy::Decision GoStopPolicy::decide(
    const AgentExecState& s,
    int next_action_target_cell,
    float pDelay_eff,
    int neighbor_count,
    const std::unordered_set<int>& occupied_cells) const {

    // 1. Drift check: if stale, wait for planner re-sync
    if (drift_.is_stale(s)) return Decision::WAIT_STALE;

    // 2. Cell-empty pre-check: if target cell is occupied, stop
    if (next_action_target_cell >= 0 && occupied_cells.count(next_action_target_cell)) {
        return Decision::STOP_BLOCKED;
    }

    // 3. Safety score: gate on p_safe >= tau
    float p = safety_.p_safe(s, pDelay_eff, neighbor_count);
    if (p < cfg_.tau) return Decision::STOP_UNSAFE;

    return Decision::GO;
}

}  // namespace lorr
