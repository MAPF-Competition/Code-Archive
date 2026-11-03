#include <planner/msepibtx/pmsepibtx_lns7.hpp>

#include <planner/msepibtx/msepibtx_lns.hpp>
#include <utils/config.hpp>
#include <utils/tools.hpp>

#include <cstdint>
#include <limits>
#include <memory>
#include <vector>


namespace straple {

namespace {

[[nodiscard]] uint64_t derive_thread_seed(uint64_t base, uint32_t thr) {
    // splitmix64 для хороших независимых thread-seed'ов.
    uint64_t x = base + (static_cast<uint64_t>(thr) + 1ull) * 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

} // namespace

PMSEPIBTX_LNS7::PMSEPIBTX_LNS7(Robots &robots_arg, TimePoint end_time_arg,
                               const std::vector<uint32_t> &operations,
                               uint32_t min_plan_steps_arg)
    : robots(robots_arg),
      end_time(end_time_arg),
      min_plan_steps(min_plan_steps_arg),
      initial_desires(operations),
      best_action_horizon(robots_arg.size(), std::vector<ActionType>(min_plan_steps_arg, ActionType::WAIT)),
      best_desires(operations) {
}

void PMSEPIBTX_LNS7::solve(uint64_t seed) {
    const uint32_t threads_count = std::max<uint32_t>(1, get_config().threads);

    // N клонов Robots — критично для read-only safety и для будущих
    // расширений, которые могут писать в Robots.
    std::vector<std::unique_ptr<Robots>> robots_clones(threads_count);
    std::vector<std::unique_ptr<MSEPIBTX_LNS>> solvers(threads_count);

    for (uint32_t thr = 0; thr < threads_count; thr++) {
        robots_clones[thr] = std::make_unique<Robots>(static_cast<uint32_t>(robots.size()));
        for (uint32_t r = 0; r < robots.size(); r++) {
            (*robots_clones[thr])[r] = robots[r];
        }
        solvers[thr] = std::make_unique<MSEPIBTX_LNS>(
                *robots_clones[thr], end_time, initial_desires, min_plan_steps);
        solvers[thr]->set_seed_for_lns(derive_thread_seed(seed, thr));
        solvers[thr]->reset_run_stats();
    }

    if (threads_count == 1) {
        // Fallback: один поток — стандартный solve без sync overhead.
        solvers[0]->solve(derive_thread_seed(seed, 0));
        best_action_horizon = solvers[0]->get_action_horizon();
        best_desires = solvers[0]->get_desires();
        return;
    }

    // Per-step master loop. Каждая итерация: prepare+build+lns parallel,
    // sync (clone best), tail parallel.
    for (uint32_t step = 0; step < min_plan_steps; step++) {
        // Phase 1: parallel prepare+build+LNS. Все потоки начинают с
        // identical state (sync'нулись на предыдущем step), prepare и
        // build deterministic → identical pre-LNS state. LNS phase
        // расходится через own rnd.
        bool any_timeout = false;
        launch_threads(threads_count, [&](uint32_t thr) {
            MSEPIBTX_LNS &s = *solvers[thr];
            s.prepare_step(step);
            if (!s.run_build_phase(step)) {
                // time-out внутри build — нечего делать, метим.
                any_timeout = true;
                return;
            }
            s.run_lns_phase(step);
        });

        // Phase 2: sync. Pick thread с лучшим cur_score, copy state
        // в остальные. ВНИМАНИЕ: visited_counter после prepare_step+build
        // гарантированно одинаков, но на всякий случай копируется в clone.
        uint32_t best_thr = 0;
        double best_score = solvers[0]->get_score();
        for (uint32_t thr = 1; thr < threads_count; thr++) {
            const double s = solvers[thr]->get_score();
            if (s > best_score) {
                best_score = s;
                best_thr = thr;
            }
        }
        for (uint32_t thr = 0; thr < threads_count; thr++) {
            if (thr != best_thr) {
                solvers[thr]->clone_state_from_lns(*solvers[best_thr]);
            }
        }

        if (any_timeout) {
            break;
        }
        if (get_now() >= end_time) {
            break;
        }
        if (step + 1 >= min_plan_steps) {
            break;
        }

        // Phase 3: parallel tail-phase. Все потоки имеют identical state
        // после sync, tail-phase deterministic → все пройдут к
        // identical post-tail state.
        launch_threads(threads_count, [&](uint32_t thr) {
            solvers[thr]->run_tail_phase(step);
        });
    }

    // После последнего step все states identical, можно брать любой.
    solvers[0]->finalize_run_stats();
    best_action_horizon = solvers[0]->get_action_horizon();
    best_desires = solvers[0]->get_desires();
}

std::vector<uint32_t> PMSEPIBTX_LNS7::get_desires() const {
    return best_desires;
}

std::vector<std::vector<ActionType>> PMSEPIBTX_LNS7::get_action_horizon() const {
    return best_action_horizon;
}

} // namespace straple
