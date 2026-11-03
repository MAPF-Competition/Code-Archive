#include <planner/msepibtx/pmsepibtx_lns6.hpp>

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
    std::vector<uint32_t> desires;// desired_op[r][0] для каждого r
    bool finished = false;
};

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

[[nodiscard]] uint64_t derive_seed(uint64_t base, uint32_t thr, uint32_t phase) {
    uint64_t x = base;
    x ^= static_cast<uint64_t>(thr) * 0x9E3779B97F4A7C15ull;
    x ^= static_cast<uint64_t>(phase) * 0xBF58476D1CE4E5B9ull;
    x += 426136423ull * (static_cast<uint64_t>(thr) + 1ull);
    x += static_cast<uint64_t>(phase) * 0x94D049BB133111EBull;
    return x;
}

void run_phase(uint32_t threads_count, const Robots &robots,
               const std::vector<uint32_t> &phase_initial_desires,
               TimePoint phase_end, uint32_t min_plan_steps,
               uint64_t seed, uint32_t phase_idx,
               std::vector<ThreadResult> &results) {
    launch_threads(threads_count, [&](uint32_t thr) {
        Robots local_robots(static_cast<uint32_t>(robots.size()));
        for (uint32_t ri = 0; ri < robots.size(); ri++) {
            local_robots[ri] = robots[ri];
        }

        const uint64_t thread_seed = derive_seed(seed, thr, phase_idx);
        const uint32_t k_value = pick_k_for_thread(thr);

        MSEPIBTX_LNS3 solver(local_robots, phase_end, phase_initial_desires, min_plan_steps);
        solver.set_neighborhood_size(k_value);
        solver.solve(thread_seed);

        ThreadResult &out = results[thr];
        out.score = solver.get_score();
        out.action_horizon = solver.get_action_horizon();
        out.desires = solver.get_desires();
        out.finished = true;
    });
}

[[nodiscard]] uint32_t pick_best_thread_idx(const std::vector<ThreadResult> &results) {
    double best_score = -std::numeric_limits<double>::infinity();
    uint32_t best_thr = 0;
    bool any_finished = false;
    for (uint32_t thr = 0; thr < results.size(); thr++) {
        const ThreadResult &res = results[thr];
        if (!res.finished) {
            continue;
        }
        if (!any_finished || res.score > best_score) {
            best_score = res.score;
            best_thr = thr;
            any_finished = true;
        }
    }
    return any_finished ? best_thr : static_cast<uint32_t>(-1);
}

} // namespace

PMSEPIBTX_LNS6::PMSEPIBTX_LNS6(Robots &robots_arg, TimePoint end_time_arg,
                               const std::vector<uint32_t> &operations,
                               uint32_t min_plan_steps_arg)
    : robots(robots_arg),
      end_time(end_time_arg),
      min_plan_steps(min_plan_steps_arg),
      initial_desires(operations),
      best_action_horizon(robots_arg.size(), std::vector<ActionType>(min_plan_steps_arg, ActionType::WAIT)),
      best_desires(operations) {
}

void PMSEPIBTX_LNS6::solve(uint64_t seed) {
    const uint32_t threads_count = std::max<uint32_t>(1, get_config().threads);

    const TimePoint now_at_start = std::chrono::steady_clock::now();
    const auto total_budget = end_time - now_at_start;
    if (total_budget.count() <= 0) {
        // budget исчерпан — single best-effort solve
        std::vector<ThreadResult> single(threads_count);
        run_phase(threads_count, robots, initial_desires, end_time, min_plan_steps,
                  seed, 0, single);
        const uint32_t winner = pick_best_thread_idx(single);
        if (winner != static_cast<uint32_t>(-1)) {
            best_action_horizon = single[winner].action_horizon;
            best_desires = single[winner].desires;
        }
        return;
    }

    // Phase 1: 40% бюджета
    const TimePoint phase1_end = now_at_start + total_budget * 4 / 10;
    std::vector<ThreadResult> phase1_results(threads_count);
    run_phase(threads_count, robots, initial_desires, phase1_end, min_plan_steps,
              seed, /*phase=*/0, phase1_results);

    const uint32_t phase1_winner = pick_best_thread_idx(phase1_results);
    if (phase1_winner == static_cast<uint32_t>(-1)) {
        // Все потоки упали — fallback на initial_desires
        return;
    }

    // Сохраняем phase1 best (на случай, если phase2 окажется хуже).
    double overall_best_score = phase1_results[phase1_winner].score;
    best_action_horizon = phase1_results[phase1_winner].action_horizon;
    best_desires = phase1_results[phase1_winner].desires;

    // Phase 2: оставшиеся 60% бюджета. initial_desires берём из winner phase1.
    const std::vector<uint32_t> phase2_initial = phase1_results[phase1_winner].desires;
    if (std::chrono::steady_clock::now() >= end_time) {
        return;// нет времени на phase2
    }

    std::vector<ThreadResult> phase2_results(threads_count);
    run_phase(threads_count, robots, phase2_initial, end_time, min_plan_steps,
              seed, /*phase=*/1, phase2_results);

    const uint32_t phase2_winner = pick_best_thread_idx(phase2_results);
    if (phase2_winner != static_cast<uint32_t>(-1)) {
        if (phase2_results[phase2_winner].score > overall_best_score) {
            overall_best_score = phase2_results[phase2_winner].score;
            best_action_horizon = phase2_results[phase2_winner].action_horizon;
            best_desires = phase2_results[phase2_winner].desires;
        }
    }
}

std::vector<uint32_t> PMSEPIBTX_LNS6::get_desires() const {
    return best_desires;
}

std::vector<std::vector<ActionType>> PMSEPIBTX_LNS6::get_action_horizon() const {
    return best_action_horizon;
}

} // namespace straple
