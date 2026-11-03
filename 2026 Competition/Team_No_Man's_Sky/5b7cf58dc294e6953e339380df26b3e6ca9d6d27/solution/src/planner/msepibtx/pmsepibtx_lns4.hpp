#pragma once

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// PMSEPIBTX_LNS4 — все потоки запускают MSEPIBTX_LNS3, но с разным K
// (neighborhood size) для post-solve multi-agent destroy:
//   thr % 3 == 0 → K=2 (стандартный)
//   thr % 3 == 1 → K=3 (расширенный, ловит swap'ы недостижимые K=2)
//   thr % 3 == 2 → K=1 (single-agent, быстрая итерация)
//
// + улучшенный seed-mix через splitmix64 + golden ratio xor: дисперсия
// сидов хороша даже при seed=0xC0FFEEULL (предыдущая `seed * (thr+1)`
// при seed=0 давала thread_seed=const-only-for-thr).
//
// Использует set_neighborhood_size setter (а не env LORR_LNS3_K), поэтому
// K реально per-thread, не глобальный.
class PMSEPIBTX_LNS4 {

    Robots &robots;
    TimePoint end_time;
    uint32_t min_plan_steps;
    std::vector<uint32_t> initial_desires;
    std::vector<std::vector<ActionType>> best_action_horizon;
    std::vector<uint32_t> best_desires;

public:
    PMSEPIBTX_LNS4(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                   uint32_t min_plan_steps);

    void solve(uint64_t seed);

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;
};

} // namespace straple
