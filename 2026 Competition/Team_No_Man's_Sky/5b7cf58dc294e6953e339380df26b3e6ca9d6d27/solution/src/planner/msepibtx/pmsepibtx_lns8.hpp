#pragma once

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// PMSEPIBTX_LNS8 — elite-pool rotation. Идея sub-agent'а адаптирована:
// после первой фазы держим pool из топ-K лучших полных решений; во второй
// фазе каждый поток получает initial_desires от случайного elite. Так
// сохраняется diversity (разные потоки прыгают на разные elite-точки), и
// при этом каждый поток стартует от валидной (полностью консистентной)
// конфигурации.
//
// Phase 1 (60% бюджета): N=8 потоков → 8 результатов. Сохраняем top-K=4.
// Phase 2 (40% бюджета): для каждого потока t берём elite[t % K] как
//   initial_desires. Это валидная конфигурация (consistent reservations),
//   потому что она целиком пришла от одного solver'а.
//
// КОНТРАСТ С PMSEPIBTX_LNS6: LNS6 берёт ОДНОГО winner'а; LNS8 даёт каждому
// потоку РАЗНЫЙ elite. Это шире покрытие пространства решений во второй
// фазе.
//
// Originally crossover at op-id level was tried, но naive mixing разных
// решений на per-агент основе ломает reservation-table invariants
// (агенты из разных потоков выбраны в разных контекстах резерваций;
// объединить их без сборки нельзя). Elite-rotation — безопасная
// реализация той же идеи.
class PMSEPIBTX_LNS8 {

    Robots &robots;
    TimePoint end_time;
    uint32_t min_plan_steps;
    std::vector<uint32_t> initial_desires;
    std::vector<std::vector<ActionType>> best_action_horizon;
    std::vector<uint32_t> best_desires;

public:
    PMSEPIBTX_LNS8(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                   uint32_t min_plan_steps);

    void solve(uint64_t seed);

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;
};

} // namespace straple
