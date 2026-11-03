#pragma once

#include <deque>

namespace lorr {

// Sliding-window estimator for per-agent-per-tick delay probability. Caller
// feeds `observe_tick(total_delays_this_tick)` each simulation tick; estimator
// maintains a sum over the last `window_ticks` observations. Effective pDelay
// is a 50/50 blend of configured value and observation once `warmup_ticks`
// ticks have been seen.
class OnlineDelayEstimator {
public:
    OnlineDelayEstimator(int window_ticks, int num_agents);

    void observe_tick(int delay_count);   // aggregate number of delayed agents this tick

    float p_delay_observed() const;       // 0..1
    float p_delay_effective() const;      // blended with config after warmup
    int   ticks_seen() const { return ticks_seen_; }

    void set_config_p_delay(float p) { p_config_ = p; }
    void set_warmup_ticks(int t) { warmup_ticks_ = t; }
    void set_num_agents(int n) { num_agents_ = n; }

private:
    int window_ticks_;
    int num_agents_;
    int warmup_ticks_ = 500;
    float p_config_ = 0.0f;

    std::deque<int> window_;
    long long window_sum_ = 0;
    int ticks_seen_ = 0;
};

}  // namespace lorr
