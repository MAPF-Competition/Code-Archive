#pragma once

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// PMSEPIBTX_LNS6 — two-stage cross-thread migration.
//
// Phase 1 (40% бюджета): N=8 потоков параллельно запускают MSEPIBTX_LNS3
//   с разными seed'ами. После Phase 1 синхронизируемся, выбираем поток
//   с лучшим cur_score — берём его desired_op[r][0] (т.е. seed-операция
//   на step=0) для каждого агента r.
//
// Phase 2 (60% бюджета): N=8 потоков снова параллельно запускают
//   MSEPIBTX_LNS3, но initial_desires[r] = winner's desired_op[r][0].
//   Каждый поток имеет другой seed → разные LNS trajectories из
//   одинакового starting point.
//
// Idea: лучший initial_desires из Phase 1 даёт всем потокам Phase 2
// «hot start» от хорошей точки. Diversity сохраняется через разные seeds.
class PMSEPIBTX_LNS6 {

    Robots &robots;
    TimePoint end_time;
    uint32_t min_plan_steps;
    std::vector<uint32_t> initial_desires;
    std::vector<std::vector<ActionType>> best_action_horizon;
    std::vector<uint32_t> best_desires;

public:
    PMSEPIBTX_LNS6(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                   uint32_t min_plan_steps);

    void solve(uint64_t seed);

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;
};

} // namespace straple
