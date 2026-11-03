#pragma once

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// PMSEPIBTX_LNS9 — Parallel портфолио над MSEPIBTX_LNS_ALLSTEPS.
//
// Реализует pipeline по требованию пользователя: «сначала полностью
// построить решение БЕЗ LNS, затем LNS на ВСЕХ шагах через random
// destroy/repair одного робота».
//
// АРХИТЕКТУРА
//
// 1. Master thread (thr=0) делает один полный MSEPIBTX::solve() без LNS
//    hook'а. Это полностью детерминированный base — нет смысла гонять
//    его 8 раз в N потоках. После solve cursor_step = min_plan_steps-1.
//
// 2. clone_state_from копирует master state в N-1 других солверов (без
//    rnd — чтобы каждый поток имел свою random последовательность).
//    cursor_step тоже устанавливается через init_cursor() во всех
//    солверах.
//
// 3. Все N потоков параллельно запускают run_post_lns(seed_thr). Каждая
//    iter в потоке:
//      - random step k ∈ [0, min_plan_steps)
//      - rewind_to(k) (full reset + re-add) / replay_forward_to через
//        run_tail_phase к step k
//      - random K ∈ {1, 2, 3}
//      - random agent r с agent_active_step[r] == k
//      - destroy + try_build_at → consider() → accept/reject
//
// 4. После окончания каждого потока: replay forward to last_step для
//    получения финального horizon. Pick best of N по cur_score.
//
// КОРРЕКТНОСТЬ rewind:
//
// MSEPIBTX_LNS_ALLSTEPS::rewind_to — полный сброс reservation table + re-add
// всех активных агентов по `order` с их текущими desired_op (см. там же).
// replay_forward_to продвигает cursor вперёд через run_tail_phase. Инвариант
// reservation table'а сохраняется на каждом rewind/replay.
class PMSEPIBTX_LNS9 {

    Robots &robots;
    TimePoint end_time;
    uint32_t min_plan_steps;
    std::vector<uint32_t> initial_desires;
    std::vector<std::vector<ActionType>> best_action_horizon;
    std::vector<uint32_t> best_desires;

public:
    PMSEPIBTX_LNS9(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                   uint32_t min_plan_steps);

    void solve(uint64_t seed);

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;
};

} // namespace straple
