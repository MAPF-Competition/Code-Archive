#include <scheduler/greedy/greedy_scheduler.hpp>

#include <environment/heuristic_matrix.hpp>
#include <environment/robot.hpp>
#include <utils/config.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <limits>


namespace straple {

uint32_t GreedyScheduler::get_dist(uint32_t r, uint32_t t) const {
    if (t == kNoTask) {
        return kUnreachablePenalty;
    }
    // get_config() резолвит LORR_GREEDY_SOURCE_WEIGHT при первом вызове и кэширует.
    const uint64_t source_weight = get_config().scheduler.greedy.source_weight;
    const uint32_t source = robots[r].node;
    const uint64_t dist_to_target = get_hm().get(source, task_target[t]);
    const uint64_t dist = dist_to_target * source_weight + task_metric[t];
    // Lazy HM на больших картах может вернуть manhattan × max_weight_; clamp в uint32.
    constexpr uint64_t kMax = std::numeric_limits<uint32_t>::max();
    return static_cast<uint32_t>(std::min(dist, kMax));
}

void GreedyScheduler::solve(TimePoint end_time) {
    Timer timer_solve;
    {
        const auto remaining = std::chrono::duration_cast<std::chrono::microseconds>(
                end_time - get_now()).count();
        stats_.solve_budget_remaining_us = remaining;
    }

    // Отмена старых desires у free_robots (чтобы cur_score учёл переназначение).
    for (uint32_t r : free_robots) {
        remove(r);
    }

    solve_greedy_heap(end_time);
    validate();
    fallback_fill();

    stats_.solve_ms = static_cast<double>(timer_solve.get_ns()) / 1e6;
}

} // namespace straple
