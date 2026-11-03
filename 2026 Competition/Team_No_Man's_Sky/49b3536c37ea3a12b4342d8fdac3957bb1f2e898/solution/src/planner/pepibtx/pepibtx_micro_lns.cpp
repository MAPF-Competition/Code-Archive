#include <planner/pepibtx/pepibtx_micro_lns.hpp>

#include <planner/epibtx_micro/epibtx_micro_lns.hpp>
#include <utils/config.hpp>
#include <utils/tools.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <tuple>


namespace straple {

namespace {

// Run portfolio: master sequentially делает init+EPIBTX::solve (baseline).
// Threads клонируют master's solved state и делают только parallel_solve LNS.
// Master result добавляется в pool как baseline-guarantee.
struct PortfolioResult {
    std::vector<ActionType> best_actions;
    std::vector<uint32_t> best_desires;
};

PortfolioResult run_portfolio(Robots &robots, TimePoint end_time,
                              const std::vector<uint32_t> &seed_desires,
                              uint64_t seed,
                              const std::vector<uint32_t> &inherited_desires,
                              const std::vector<int> &prev_loc,
                              const std::vector<int> &prev_ori) {
    // v5 strategy: master sequentially делает ctor + EPIBTX::solve (baseline)
    // на ~50% of total budget. Threads клонируют master's solved state и
    // делают только LNS на оставшиеся ~50%.
    //
    // v6 пытался добавить double-solve master (60%), но дал -6% (vs v5 -0.2%).
    // Single-solve master + 50% threads LNS — оптимум.
    //
    // Timing (per-tick 80ms budget):
    //   - Master sequential: ctor ~5ms + EPIBTX::solve до 35ms = ~40ms (50%).
    //   - Threads parallel: ctor ~3ms + clone_state_from ~1ms +
    //     parallel_solve LNS ~40ms wall (50%).
    //   - Total: ~80ms.
    //
    // Master result добавляется в results_pack[0] как baseline-guarantee:
    // best of N всегда ≥ baseline.
    const auto remaining = end_time - get_now();
    const auto master_budget_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(remaining).count() / 2;
    const TimePoint master_end = get_now() + std::chrono::milliseconds(master_budget_ms);
    // Master с inheritance если передано: post-init warm-up через
    // try_apply_inherited() даёт baseline + inheritance bias. Threads
    // унаследуют через clone_state_from.
    const bool has_inheritance =
            inherited_desires.size() == robots.size() &&
            prev_loc.size() == robots.size() &&
            prev_ori.size() == robots.size();
    auto build_master = [&]() -> EPIBTX_MICRO {
        if (has_inheritance) {
            return EPIBTX_MICRO(robots, master_end, seed_desires,
                                inherited_desires, prev_loc, prev_ori);
        }
        return EPIBTX_MICRO(robots, master_end, seed_desires);
    };
    EPIBTX_MICRO main_solver = build_master();
    main_solver.EPIBTX::solve();
    // v8: inheritance применяется ПОСЛЕ LNS в потоках (см. ниже), а не
    // до. Master НЕ apply'ит inherited_effective_ — threads клонируют
    // plain solved state, делают LNS exploration без inheritance bias,
    // а затем post-LNS polish через try_apply_inherited().
    //
    // Старый v5 (master apply'ит inheritance до клонирования) дал -11%:
    // inheritance менял master baseline → LNS exploration ловил
    // inheritance-state как локальный optimum → final result хуже.
    //
    // inherited_effective_ хранится в master state, передаётся в threads
    // через clone_state_from → threads имеют access для post-LNS apply.
    //
    // master result (= plain solve) добавляется в results_pack[0] как
    // baseline-guarantee; inheritance polish применяется только в
    // threads (master result для best-of сравнения нужен plain).

    const std::vector<std::vector<int64_t>> &shared_smart_dist_dp = main_solver.get_smart_dist_dp_ref();
    const std::vector<std::vector<uint32_t>> &shared_robot_desires = main_solver.get_robot_desires_ref();

    using ItemType = std::tuple<double, std::vector<ActionType>, std::vector<uint32_t>>;
    // results_pack[0] = master baseline; results_pack[thr+1] для thread thr.
    const uint32_t threads_count = std::max<uint32_t>(1, get_config().threads);
    std::vector<std::vector<ItemType>> results_pack(threads_count + 1);
    results_pack[0].emplace_back(main_solver.get_score(),
                                 main_solver.get_actions(),
                                 main_solver.get_desires());

    launch_threads(threads_count, [&](uint32_t thr) {
        Robots local_robots(static_cast<uint32_t>(robots.size()));
        for (uint32_t ri = 0; ri < robots.size(); ri++) {
            local_robots[ri] = robots[ri];
        }
        EPIBTX_MICRO_LNS solver(local_robots, end_time, seed_desires,
                                shared_smart_dist_dp, shared_robot_desires);
        // Clone master's solved state — thread starts с baseline solution.
        solver.clone_state_from(main_solver);
        const uint64_t thread_seed = seed * (thr + 1) + 997211ULL;
        // v5 strategy: все потоки делают plain parallel_solve (try_build LNS).
        // Diverse-strategy эксперимент (mod 4: parallel_solve + destroy_rebuild
        // K=10/15/20) дал mixed results: maze +10%, room -15-28%, rand split,
        // total -5.3% vs EPIBTX baseline → revert на plain parallel_solve.
        solver.parallel_solve(thread_seed);
        // v8: post-LNS inheritance polish. inherited_effective_ был
        // скопирован из master через clone_state_from. Если master не
        // получил inheritance ctor (no inheritance_valid), inherited_effective_
        // empty → no-op.
        if (has_inheritance) {
            solver.try_apply_inherited();
        }
        results_pack[thr + 1].emplace_back(solver.get_score(),
                                            solver.get_actions(),
                                            solver.get_desires());
    });

    PortfolioResult out;
    out.best_actions.assign(robots.size(), ActionType::WAIT);
    out.best_desires = seed_desires;
    if (out.best_desires.size() != robots.size()) {
        out.best_desires.assign(robots.size(), 0);
    }
    double best_score = -1e300;
    for (uint32_t thr = 0; thr < results_pack.size(); thr++) {
        for (auto &[score, actions, desires]: results_pack[thr]) {
            if (score > best_score) {
                best_score = score;
                out.best_actions = std::move(actions);
                out.best_desires = std::move(desires);
            }
        }
    }
    return out;
}

} // namespace

PEPIBTX_MICRO_LNS::PEPIBTX_MICRO_LNS(Robots &robots, TimePoint end_time,
                                     const std::vector<uint32_t> &operations)
    : robots(robots), end_time(end_time),
      best_actions(this->robots.size(), ActionType::WAIT),
      best_desires(operations) {
}

PEPIBTX_MICRO_LNS::PEPIBTX_MICRO_LNS(Robots &robots, TimePoint end_time,
                                     const std::vector<uint32_t> &operations,
                                     const std::vector<uint32_t> &inherited_desires,
                                     const std::vector<int> &prev_loc,
                                     const std::vector<int> &prev_ori)
    : robots(robots), end_time(end_time),
      best_actions(this->robots.size(), ActionType::WAIT),
      best_desires(operations),
      inherited_desires_(inherited_desires),
      prev_loc_(prev_loc),
      prev_ori_(prev_ori) {
}

void PEPIBTX_MICRO_LNS::solve(uint64_t seed) {
    PortfolioResult pr = run_portfolio(robots, end_time, best_desires, seed,
                                        inherited_desires_, prev_loc_, prev_ori_);
    best_actions = std::move(pr.best_actions);
    best_desires = std::move(pr.best_desires);
}

std::vector<uint32_t> PEPIBTX_MICRO_LNS::get_desires() const {
    return best_desires;
}

std::vector<ActionType> PEPIBTX_MICRO_LNS::get_actions() const {
    return best_actions;
}

std::vector<std::vector<ActionType>> PEPIBTX_MICRO_LNS::get_action_horizon() const {
    return expand_desires_to_action_horizon(best_desires);
}

} // namespace straple
