#pragma once

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// PMSEPIBTX_LNS3_PORT — heterogeneous portfolio: каждый поток запускает
// разный variant LNS. Класс назван _PORT (а не _LNS3), потому что имя
// MSEPIBTX_LNS3 уже занято под "per-step LNS + post-solve K=2".
//
// Распределение N=8 потоков:
//   thr % 4 == 0,1 → MSEPIBTX_LNS3 K=2  (per-step + post-solve, 4 потока)
//   thr % 4 == 2   → MSEPIBTX_LNS2 K=1  (post-solve single-agent, 2 потока)
//   thr % 4 == 3   → MSEPIBTX_LNS      (per-step only, 2 потока)
//
// Идея: разные алгоритмы исследуют разные регионы пространства решений.
// LNS3 — самый сильный balance (50%), LNS2 K=1 — деeper post-solve
// без per-step (25%), обычный LNS — быстрая итерация per-step (25%).
class PMSEPIBTX_LNS3_PORT {

    Robots &robots;
    TimePoint end_time;
    uint32_t min_plan_steps;
    std::vector<uint32_t> initial_desires;
    std::vector<std::vector<ActionType>> best_action_horizon;
    std::vector<uint32_t> best_desires;

public:
    PMSEPIBTX_LNS3_PORT(Robots &robots, TimePoint end_time,
                        const std::vector<uint32_t> &operations,
                        uint32_t min_plan_steps);

    void solve(uint64_t seed);

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;
};

} // namespace straple
