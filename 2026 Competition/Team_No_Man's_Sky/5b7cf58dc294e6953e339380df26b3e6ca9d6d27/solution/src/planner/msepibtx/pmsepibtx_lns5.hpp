#pragma once

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// PMSEPIBTX_LNS5 — iterated descent in-thread. Каждый поток делает 2
// последовательных solve'а (MSEPIBTX_LNS3) с под-бюджетом ≈ total/2,
// выбирает лучший локальный результат. Затем стандартный select-best
// между потоками.
//
// Idea: один solve может застрять в локальном оптимуме (per-step LNS
// фокусируется на one-by-one destroy). Свежий solve с другим seed —
// другие shuffle'ы и другая trajectory exploration.
//
// Trade-off: половинный budget на каждый под-solve может не дать LNS
// сойтись. На сценариях с большим plan_budget (>1s) это менее опасно;
// на rand-A (250ms) — рискованно. Sub-agent ругался — но идея проверится
// эмпирически.
class PMSEPIBTX_LNS5 {

    Robots &robots;
    TimePoint end_time;
    uint32_t min_plan_steps;
    std::vector<uint32_t> initial_desires;
    std::vector<std::vector<ActionType>> best_action_horizon;
    std::vector<uint32_t> best_desires;

public:
    PMSEPIBTX_LNS5(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                   uint32_t min_plan_steps);

    void solve(uint64_t seed);

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;
};

} // namespace straple
