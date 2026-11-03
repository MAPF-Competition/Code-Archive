#include <planner/msepibtx/pmsepibtx_lns8.hpp>

#include <planner/msepibtx/msepibtx_lns3.hpp>
#include <utils/config.hpp>
#include <utils/tools.hpp>

#include <algorithm>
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

[[nodiscard]] uint64_t derive_seed(uint64_t base, uint32_t thr, uint32_t phase) {
    uint64_t x = base;
    x ^= static_cast<uint64_t>(thr) * 0x9E3779B97F4A7C15ull;
    x ^= static_cast<uint64_t>(phase) * 0xBF58476D1CE4E5B9ull;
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

template<typename InitialFn>
void run_phase(uint32_t threads_count, const Robots &robots,
               TimePoint phase_end, uint32_t min_plan_steps,
               uint64_t seed, uint32_t phase_idx,
               InitialFn initial_for_thread,
               std::vector<ThreadResult> &results) {
    launch_threads(threads_count, [&](uint32_t thr) {
        Robots local_robots(static_cast<uint32_t>(robots.size()));
        for (uint32_t ri = 0; ri < robots.size(); ri++) {
            local_robots[ri] = robots[ri];
        }

        const uint64_t thread_seed = derive_seed(seed, thr, phase_idx);
        const uint32_t k_value = pick_k_for_thread(thr);

        const std::vector<uint32_t> &my_initial = initial_for_thread(thr);
        MSEPIBTX_LNS3 solver(local_robots, phase_end, my_initial, min_plan_steps);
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

[[nodiscard]] std::vector<uint32_t> pick_top_k_indices(
        const std::vector<ThreadResult> &results, uint32_t k) {
    std::vector<std::pair<double, uint32_t>> pairs;
    pairs.reserve(results.size());
    for (uint32_t thr = 0; thr < results.size(); thr++) {
        if (!results[thr].finished) {
            continue;
        }
        pairs.emplace_back(results[thr].score, thr);
    }
    std::sort(pairs.begin(), pairs.end(),
              [](const auto &a, const auto &b) { return a.first > b.first; });
    std::vector<uint32_t> top_k;
    const uint32_t actual_k = std::min<uint32_t>(k, static_cast<uint32_t>(pairs.size()));
    top_k.reserve(actual_k);
    for (uint32_t i = 0; i < actual_k; i++) {
        top_k.push_back(pairs[i].second);
    }
    return top_k;
}

} // namespace

PMSEPIBTX_LNS8::PMSEPIBTX_LNS8(Robots &robots_arg, TimePoint end_time_arg,
                               const std::vector<uint32_t> &operations,
                               uint32_t min_plan_steps_arg)
    : robots(robots_arg),
      end_time(end_time_arg),
      min_plan_steps(min_plan_steps_arg),
      initial_desires(operations),
      best_action_horizon(robots_arg.size(), std::vector<ActionType>(min_plan_steps_arg, ActionType::WAIT)),
      best_desires(operations) {
}

void PMSEPIBTX_LNS8::solve(uint64_t seed) {
    const uint32_t threads_count = std::max<uint32_t>(1, get_config().threads);

    const TimePoint now_at_start = std::chrono::steady_clock::now();
    const auto total_budget = end_time - now_at_start;
    if (total_budget.count() <= 0) {
        std::vector<ThreadResult> single(threads_count);
        run_phase(threads_count, robots, end_time, min_plan_steps,
                  seed, 0, [&](uint32_t) -> const std::vector<uint32_t> & {
                      return initial_desires;
                  },
                  single);
        const uint32_t winner = pick_best_thread_idx(single);
        if (winner != static_cast<uint32_t>(-1)) {
            best_action_horizon = single[winner].action_horizon;
            best_desires = single[winner].desires;
        }
        return;
    }

    // Phase 1 (60% бюджета): все потоки параллельно с initial_desires baseline.
    const TimePoint phase1_end = now_at_start + total_budget * 6 / 10;
    std::vector<ThreadResult> phase1_results(threads_count);
    run_phase(threads_count, robots, phase1_end, min_plan_steps,
              seed, /*phase=*/0,
              [&](uint32_t) -> const std::vector<uint32_t> & {
                  return initial_desires;
              },
              phase1_results);

    const uint32_t phase1_winner = pick_best_thread_idx(phase1_results);
    if (phase1_winner == static_cast<uint32_t>(-1)) {
        return;
    }

    double overall_best_score = phase1_results[phase1_winner].score;
    best_action_horizon = phase1_results[phase1_winner].action_horizon;
    best_desires = phase1_results[phase1_winner].desires;

    if (std::chrono::steady_clock::now() >= end_time) {
        return;
    }

    // Elite pool: top-K=min(4, threads_count) лучших по score.
    const uint32_t elite_k = std::min<uint32_t>(4, threads_count);
    const std::vector<uint32_t> elite_indices = pick_top_k_indices(phase1_results, elite_k);
    if (elite_indices.empty()) {
        return;
    }

    // Phase 2 (40% бюджета): каждый поток t стартует с elite[t % elite_k].
    std::vector<ThreadResult> phase2_results(threads_count);
    run_phase(threads_count, robots, end_time, min_plan_steps,
              seed, /*phase=*/1,
              [&](uint32_t thr) -> const std::vector<uint32_t> & {
                  const uint32_t elite_thr = elite_indices[thr % elite_indices.size()];
                  return phase1_results[elite_thr].desires;
              },
              phase2_results);

    const uint32_t phase2_winner = pick_best_thread_idx(phase2_results);
    if (phase2_winner != static_cast<uint32_t>(-1)) {
        if (phase2_results[phase2_winner].score > overall_best_score) {
            overall_best_score = phase2_results[phase2_winner].score;
            best_action_horizon = phase2_results[phase2_winner].action_horizon;
            best_desires = phase2_results[phase2_winner].desires;
        }
    }
}

std::vector<uint32_t> PMSEPIBTX_LNS8::get_desires() const {
    return best_desires;
}

std::vector<std::vector<ActionType>> PMSEPIBTX_LNS8::get_action_horizon() const {
    return best_action_horizon;
}

} // namespace straple
