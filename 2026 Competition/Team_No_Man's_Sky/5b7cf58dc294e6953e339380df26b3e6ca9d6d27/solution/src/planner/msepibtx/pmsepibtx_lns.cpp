#include <planner/msepibtx/pmsepibtx_lns.hpp>

#include <planner/msepibtx/msepibtx_lns.hpp>
#include <utils/config.hpp>
#include <utils/tools.hpp>

#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <vector>


namespace straple {

namespace {

struct ThreadResult {
    double score = -std::numeric_limits<double>::infinity();
    std::vector<std::vector<ActionType>> action_horizon;
    std::vector<uint32_t> desires;
    bool finished = false;
};

} // namespace

PMSEPIBTX_LNS::PMSEPIBTX_LNS(Robots &robots_arg, TimePoint end_time_arg,
                             const std::vector<uint32_t> &operations,
                             uint32_t min_plan_steps_arg)
    : robots(robots_arg),
      end_time(end_time_arg),
      min_plan_steps(min_plan_steps_arg),
      initial_desires(operations),
      best_action_horizon(robots_arg.size(), std::vector<ActionType>(min_plan_steps_arg, ActionType::WAIT)),
      best_desires(operations) {
}

void PMSEPIBTX_LNS::solve(uint64_t seed) {
    const uint32_t threads_count = std::max<uint32_t>(1, get_config().threads);

    std::vector<ThreadResult> results(threads_count);

    launch_threads(threads_count, [&](uint32_t thr) {
        Robots local_robots(static_cast<uint32_t>(robots.size()));
        for (uint32_t ri = 0; ri < robots.size(); ri++) {
            local_robots[ri] = robots[ri];
        }

        const uint64_t thread_seed = seed * (static_cast<uint64_t>(thr) + 1ull) + 426136423ull;

        MSEPIBTX_LNS solver(local_robots, end_time, initial_desires, min_plan_steps);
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

std::vector<uint32_t> PMSEPIBTX_LNS::get_desires() const {
    return best_desires;
}

std::vector<std::vector<ActionType>> PMSEPIBTX_LNS::get_action_horizon() const {
    return best_action_horizon;
}

} // namespace straple
