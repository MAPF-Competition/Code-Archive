#include <planner/msepibtx/pmsepibtx_lns9.hpp>

#include <planner/msepibtx/msepibtx_lns_allsteps.hpp>
#include <utils/config.hpp>
#include <utils/tools.hpp>

#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>


namespace straple {

namespace {

[[nodiscard]] uint64_t derive_thread_seed(uint64_t base, uint32_t thr) {
    // splitmix64 для diverse per-thread seed'ов.
    uint64_t x = base + (static_cast<uint64_t>(thr) + 1ull) * 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

} // namespace

PMSEPIBTX_LNS9::PMSEPIBTX_LNS9(Robots &robots_arg, TimePoint end_time_arg,
                               const std::vector<uint32_t> &operations,
                               uint32_t min_plan_steps_arg)
    : robots(robots_arg),
      end_time(end_time_arg),
      min_plan_steps(min_plan_steps_arg),
      initial_desires(operations),
      best_action_horizon(robots_arg.size(), std::vector<ActionType>(min_plan_steps_arg, ActionType::WAIT)),
      best_desires(operations) {
}

void PMSEPIBTX_LNS9::solve(uint64_t seed) {
    const uint32_t threads_count = std::max<uint32_t>(1, get_config().threads);

    // N клонов Robots. Solver не модифицирует Robots (read-only), но
    // изоляция между потоками strictly safer.
    std::vector<std::unique_ptr<Robots>> robots_clones(threads_count);
    std::vector<std::unique_ptr<MSEPIBTX_LNS_ALLSTEPS>> solvers(threads_count);

    for (uint32_t thr = 0; thr < threads_count; thr++) {
        robots_clones[thr] = std::make_unique<Robots>(static_cast<uint32_t>(robots.size()));
        for (uint32_t r = 0; r < robots.size(); r++) {
            (*robots_clones[thr])[r] = robots[r];
        }
        solvers[thr] = std::make_unique<MSEPIBTX_LNS_ALLSTEPS>(
                *robots_clones[thr], end_time, initial_desires, min_plan_steps);
    }

    if (threads_count == 1) {
        // Single thread: full pipeline в одном потоке.
        solvers[0]->solve(derive_thread_seed(seed, 0));
        best_action_horizon = solvers[0]->get_action_horizon();
        best_desires = solvers[0]->get_desires();
        return;
    }

    // Phase 1: master (thr=0) делает полный base solve без LNS.
    // MSEPIBTX_LNS_ALLSTEPS наследует MSEPIBTX и НЕ override-ит
    // on_step_after_build, поэтому MSEPIBTX::solve() выдаст чистый base.
    solvers[0]->MSEPIBTX::solve();
    solvers[0]->init_cursor();

    if (std::chrono::steady_clock::now() >= end_time) {
        // Time-out на base solve — отдаём master state.
        best_action_horizon = solvers[0]->get_action_horizon();
        best_desires = solvers[0]->get_desires();
        return;
    }

    // Phase 2: clone master state в N-1 других солверов. clone_state_from
    // копирует все vector-fields кроме Robots&. После клона у всех
    // солверов идентичный post-base state.
    for (uint32_t thr = 1; thr < threads_count; thr++) {
        solvers[thr]->clone_state_from(*solvers[0]);
        solvers[thr]->init_cursor();
    }

    // Phase 3: parallel post-LNS. Каждый поток крутит run_post_lns(seed_thr)
    // — random step k, rewind/replay, destroy+repair, accept/reject.
    // В конце run_post_lns делает replay forward to last_step, чтобы
    // get_action_horizon() возвращал финальный horizon.
    launch_threads(threads_count, [&](uint32_t thr) {
        solvers[thr]->run_post_lns(derive_thread_seed(seed, thr));
    });

    // Phase 4: pick best by cur_score.
    uint32_t best_thr = 0;
    double best_score = solvers[0]->get_score();
    for (uint32_t thr = 1; thr < threads_count; thr++) {
        const double s = solvers[thr]->get_score();
        if (s > best_score) {
            best_score = s;
            best_thr = thr;
        }
    }

    best_action_horizon = solvers[best_thr]->get_action_horizon();
    best_desires = solvers[best_thr]->get_desires();
}

std::vector<uint32_t> PMSEPIBTX_LNS9::get_desires() const {
    return best_desires;
}

std::vector<std::vector<ActionType>> PMSEPIBTX_LNS9::get_action_horizon() const {
    return best_action_horizon;
}

} // namespace straple
