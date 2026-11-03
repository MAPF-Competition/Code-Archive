#include <planner/msepibtx/pmsepibtx_lns5.hpp>

#include <planner/msepibtx/msepibtx_lns3.hpp>
#include <utils/config.hpp>
#include <utils/tools.hpp>

#include <chrono>
#include <cstdint>
#include <limits>
#include <vector>


namespace straple {

namespace {

struct ThreadResult {
    double score = -std::numeric_limits<double>::infinity();
    std::vector<std::vector<ActionType>> action_horizon;
    std::vector<uint32_t> desires;
    bool finished = false;
};

constexpr uint32_t kItersPerThread = 2;

[[nodiscard]] uint32_t pick_k_for_thread(uint32_t thr) {
    const uint32_t mod = thr % 3;
    if (mod == 0) {
        return 2;
    }
    if (mod == 1) {
        return 3;
    }
    return 1;
}

[[nodiscard]] uint64_t derive_seed(uint64_t base, uint32_t thr, uint32_t iter) {
    uint64_t x = base;
    x ^= static_cast<uint64_t>(thr) * 0x9E3779B97F4A7C15ull;
    x ^= static_cast<uint64_t>(iter) * 0xBF58476D1CE4E5B9ull;
    x += 426136423ull * (static_cast<uint64_t>(thr) + 1ull);
    x += static_cast<uint64_t>(iter) * 0x94D049BB133111EBull;
    return x;
}

} // namespace

PMSEPIBTX_LNS5::PMSEPIBTX_LNS5(Robots &robots_arg, TimePoint end_time_arg,
                               const std::vector<uint32_t> &operations,
                               uint32_t min_plan_steps_arg)
    : robots(robots_arg),
      end_time(end_time_arg),
      min_plan_steps(min_plan_steps_arg),
      initial_desires(operations),
      best_action_horizon(robots_arg.size(), std::vector<ActionType>(min_plan_steps_arg, ActionType::WAIT)),
      best_desires(operations) {
}

void PMSEPIBTX_LNS5::solve(uint64_t seed) {
    const uint32_t threads_count = std::max<uint32_t>(1, get_config().threads);

    std::vector<ThreadResult> results(threads_count);

    launch_threads(threads_count, [&](uint32_t thr) {
        Robots local_robots(static_cast<uint32_t>(robots.size()));
        for (uint32_t ri = 0; ri < robots.size(); ri++) {
            local_robots[ri] = robots[ri];
        }

        const uint32_t k_value = pick_k_for_thread(thr);

        ThreadResult &out = results[thr];

        const TimePoint now_at_start = std::chrono::steady_clock::now();
        const auto total_budget = end_time - now_at_start;
        if (total_budget.count() <= 0) {
            // Budget already exhausted — single mini-solve до end_time.
            MSEPIBTX_LNS3 solver(local_robots, end_time, initial_desires, min_plan_steps);
            solver.set_neighborhood_size(k_value);
            solver.solve(derive_seed(seed, thr, 0));
            out.score = solver.get_score();
            out.action_horizon = solver.get_action_horizon();
            out.desires = solver.get_desires();
            out.finished = true;
            return;
        }

        for (uint32_t iter = 0; iter < kItersPerThread; iter++) {
            // Sub-deadline на каждую итерацию: накопительные доли total_budget.
            const auto sub_budget = total_budget * (iter + 1) / kItersPerThread;
            const TimePoint sub_end = now_at_start + sub_budget;
            // Финальная итерация работает до полного end_time, чтобы не терять
            // хвост на округление целочисленных деленинй duration.
            const TimePoint effective_end =
                    (iter + 1 == kItersPerThread) ? end_time : sub_end;

            if (std::chrono::steady_clock::now() >= effective_end) {
                continue;
            }

            MSEPIBTX_LNS3 solver(local_robots, effective_end, initial_desires, min_plan_steps);
            solver.set_neighborhood_size(k_value);
            solver.solve(derive_seed(seed, thr, iter));

            const double iter_score = solver.get_score();
            if (iter_score > out.score) {
                out.score = iter_score;
                out.action_horizon = solver.get_action_horizon();
                out.desires = solver.get_desires();
            }
        }
        out.finished = true;
    });

    double best_score = -std::numeric_limits<double>::infinity();
    bool any_finished = false;
    for (uint32_t thr = 0; thr < threads_count; thr++) {
        const ThreadResult &res = results[thr];
        if (!res.finished) {
            continue;
        }
        any_finished = true;
        if (res.score > best_score) {
            best_score = res.score;
            best_action_horizon = res.action_horizon;
            best_desires = res.desires;
        }
    }

    if (!any_finished) {
        best_action_horizon.assign(robots.size(), std::vector<ActionType>(min_plan_steps, ActionType::WAIT));
        best_desires = initial_desires;
    }
}

std::vector<uint32_t> PMSEPIBTX_LNS5::get_desires() const {
    return best_desires;
}

std::vector<std::vector<ActionType>> PMSEPIBTX_LNS5::get_action_horizon() const {
    return best_action_horizon;
}

} // namespace straple
