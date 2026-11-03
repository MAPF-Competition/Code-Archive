#pragma once

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// PMSEPIBTX_LNS2 — drop-in замена PMSEPIBTX_LNS, в которой каждый поток
// запускает MSEPIBTX_LNS3 (per-step LNS + post-solve multi-agent destroy K=2)
// вместо обычного MSEPIBTX_LNS. Минимальное изменение архитектуры портфолио.
//
// Ожидаемый эффект: каждый поток делает строго больше работы за тот же
// time budget — после завершения per-step LNS добавляется фаза post-solve
// LNS с multi-agent destroy на last_step. Это ловит swap'ы, недостижимые
// single-agent destroy.
class PMSEPIBTX_LNS2 {

    Robots &robots;

    TimePoint end_time;

    uint32_t min_plan_steps;

    std::vector<uint32_t> initial_desires;

    std::vector<std::vector<ActionType>> best_action_horizon;

    std::vector<uint32_t> best_desires;

public:
    PMSEPIBTX_LNS2(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                   uint32_t min_plan_steps);

    void solve(uint64_t seed);

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;
};

} // namespace straple
