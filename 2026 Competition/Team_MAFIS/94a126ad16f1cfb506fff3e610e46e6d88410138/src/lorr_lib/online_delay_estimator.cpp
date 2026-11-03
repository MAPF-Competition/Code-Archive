#include "lorr_lib/OnlineDelayEstimator.h"

namespace lorr {

OnlineDelayEstimator::OnlineDelayEstimator(int window_ticks, int num_agents)
    : window_ticks_(window_ticks), num_agents_(num_agents) {}

void OnlineDelayEstimator::observe_tick(int delay_count) {
    window_.push_back(delay_count);
    window_sum_ += delay_count;
    if ((int)window_.size() > window_ticks_) {
        window_sum_ -= window_.front();
        window_.pop_front();
    }
    ticks_seen_++;
}

float OnlineDelayEstimator::p_delay_observed() const {
    if (window_.empty() || num_agents_ == 0) return 0.0f;
    return (float)window_sum_ / ((float)window_.size() * (float)num_agents_);
}

float OnlineDelayEstimator::p_delay_effective() const {
    if (ticks_seen_ < warmup_ticks_) return p_config_;
    return 0.5f * p_config_ + 0.5f * p_delay_observed();
}

}  // namespace lorr
