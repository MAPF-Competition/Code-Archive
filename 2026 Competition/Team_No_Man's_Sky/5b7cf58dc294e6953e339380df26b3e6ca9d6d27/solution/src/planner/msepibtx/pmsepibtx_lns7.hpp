#pragma once

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// PMSEPIBTX_LNS7 — главная новая идея: per-step parallel + sync.
//
// АРХИТЕКТУРА
//
// Вместо запуска N полных MSEPIBTX_LNS solve'ов параллельно (как в
// PMSEPIBTX_LNS), мы создаём N-кратную паралельность ВНУТРИ каждого
// step окна планирования:
//
//   N=8 потоков, каждый держит собственный MSEPIBTX_LNS solver
//   (отдельный Robots-клон, отдельный rnd).
//
//   for step in [0, min_plan_steps):
//     1. Все потоки одинаково делают prepare_step + run_build_phase
//        (детерминирован при идентичном state — обязательное требование).
//     2. Все потоки параллельно делают run_lns_phase(step) — расходимость
//        через свой rnd на shuffle/random-выборах LNS.
//     3. SYNC: выбираем поток с лучшим cur_score, копируем его state
//        во ВСЕ остальные потоки (clone_state_from_lns) — НЕ копируем rnd.
//     4. Все потоки одинаково делают run_tail_phase(step) → consensus state.
//
//   После последнего step state на всех потоках идентичен.
//
// ОТЛИЧИЕ ОТ PMSEPIBTX_LNS:
//   PMSEPIBTX_LNS — N независимых полных solve'ов, выбор лучшего В САМОМ
//   КОНЦЕ. Один поток мог бы быть на step k лучшим, но проиграть на step k+1
//   и быть отброшенным целиком.
//
//   PMSEPIBTX_LNS7 — лучшее на КАЖДОМ step, кумулятивный гарантированный
//   non-decreasing (по cur_score) трейс. Качество решения на ранних step
//   улучшает позиции для поздних step (concept_node + agent_horizon
//   проинициализированы лучшим вариантом).
//
// TRADE-OFF: на каждом step prepare+build+tail дублируется на всех
// потоках (избыточная CPU работа), но это компенсируется:
//   - тем, что эти фазы deterministic и быстрые,
//   - значительным выигрышем от чашевидной (per-step) выборки лучшего LNS.
//
// CROSS-THREAD COMMUNICATION: точка sync — единственная межпоточная
// связь. Реализован через barrier (launch_threads join + sequential
// pick + clone) — без atomics или mutex.
class PMSEPIBTX_LNS7 {

    Robots &robots;
    TimePoint end_time;
    uint32_t min_plan_steps;
    std::vector<uint32_t> initial_desires;
    std::vector<std::vector<ActionType>> best_action_horizon;
    std::vector<uint32_t> best_desires;

public:
    PMSEPIBTX_LNS7(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                   uint32_t min_plan_steps);

    void solve(uint64_t seed);

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;
};

} // namespace straple
