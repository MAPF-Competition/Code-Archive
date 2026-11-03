#include <planner/msepibtx/pmsepibtx_lns4.hpp>

#include <planner/msepibtx/msepibtx_lns3.hpp>
#include <utils/config.hpp>
#include <utils/tools.hpp>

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

// splitmix64 — high-quality 1D PRNG для генерации diverse per-thread seed'ов.
// Avalanche лучше golden-ratio xor.
[[nodiscard]] uint64_t splitmix64(uint64_t x) {
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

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

} // namespace

PMSEPIBTX_LNS4::PMSEPIBTX_LNS4(Robots &robots_arg, TimePoint end_time_arg,
                               const std::vector<uint32_t> &operations,
                               uint32_t min_plan_steps_arg)
    : robots(robots_arg),
      end_time(end_time_arg),
      min_plan_steps(min_plan_steps_arg),
      initial_desires(operations),
      best_action_horizon(robots_arg.size(), std::vector<ActionType>(min_plan_steps_arg, ActionType::WAIT)),
      best_desires(operations) {
}

void PMSEPIBTX_LNS4::solve(uint64_t seed) {
    const uint32_t threads_count = std::max<uint32_t>(1, get_config().threads);

    std::vector<ThreadResult> results(threads_count);

    launch_threads(threads_count, [&](uint32_t thr) {
        Robots local_robots(static_cast<uint32_t>(robots.size()));
        for (uint32_t ri = 0; ri < robots.size(); ri++) {
            local_robots[ri] = robots[ri];
        }

        const uint64_t thread_seed =
                splitmix64(seed + 0x9E3779B97F4A7C15ull * (static_cast<uint64_t>(thr) + 1ull));

        MSEPIBTX_LNS3 solver(local_robots, end_time, initial_desires, min_plan_steps);
        solver.set_neighborhood_size(pick_k_for_thread(thr));
        solver.solve(thread_seed);

        ThreadResult &out = results[thr];
        out.score = solver.get_score();
        out.action_horizon = solver.get_action_horizon();
        out.desires = solver.get_desires();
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

std::vector<uint32_t> PMSEPIBTX_LNS4::get_desires() const {
    return best_desires;
}

std::vector<std::vector<ActionType>> PMSEPIBTX_LNS4::get_action_horizon() const {
    return best_action_horizon;
}

} // namespace straple
