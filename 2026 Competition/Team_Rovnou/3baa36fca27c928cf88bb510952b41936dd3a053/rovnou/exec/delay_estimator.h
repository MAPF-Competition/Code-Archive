#pragma once
#include <algorithm>
#include <cstdint>

namespace rovnou {

struct DelayEstimate {
    std::int16_t ticks_left = 0;
    bool delayed() const { return ticks_left > 0; }
};

struct DelayEstimator {
    static DelayEstimate tick_down(DelayEstimate current) {
        return DelayEstimate{
            static_cast<std::int16_t>(std::max<int>(0, current.ticks_left - 1))};
    }
};

struct DelayStats {
    std::uint64_t exposure_ticks = 0;
    std::uint32_t events = 0;
    std::uint32_t completed = 0;
    float mean_duration = 0.0F;

    float event_rate() const {
        return exposure_ticks == 0
                   ? 0.0F
                   : static_cast<float>(events) /
                         static_cast<float>(exposure_ticks);
    }

    float expected_hold() const {
        return event_rate() * mean_duration;
    }
};

class OnlineDelayEstimator {
  public:
    static DelayStats observe_exposure(const DelayStats& stats,
                                       std::uint64_t ticks) {
        DelayStats next = stats;
        next.exposure_ticks += ticks;
        return next;
    }

    static DelayStats observe_start(const DelayStats& stats) {
        DelayStats next = stats;
        ++next.events;
        return next;
    }

    static DelayStats observe_completion(const DelayStats& stats,
                                         std::uint32_t duration) {
        DelayStats next = stats;
        ++next.completed;
        const float n = static_cast<float>(next.completed);
        next.mean_duration =
            stats.mean_duration + (static_cast<float>(duration) -
                                   stats.mean_duration) /
                                      n;
        return next;
    }
};

}  // namespace rovnou
