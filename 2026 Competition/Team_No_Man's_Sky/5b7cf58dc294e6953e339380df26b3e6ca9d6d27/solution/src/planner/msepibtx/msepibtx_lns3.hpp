#pragma once

#include <planner/msepibtx/msepibtx_lns.hpp>
#include <utils/randomizer.hpp>

#include <vector>


namespace straple {

// MSEPIBTX_LNS3 — гибрид MSEPIBTX_LNS (per-step LNS) + post-solve multi-agent
// destroy на last_step (как в MSEPIBTX_LNS2 K>=2).
//
// АРХИТЕКТУРА
//
// 1. solve(seed) запускает MSEPIBTX_LNS::solve(seed) — base делает per-step
//    LNS внутри основного скользящего окна (см. msepibtx_lns.hpp).
// 2. После завершения base solve() запускает дополнительный пост-цикл
//    multi-agent destroy/repair на last_step до end_time. Цель — найти
//    swap'ы которые недостижимы single-agent destroy и не покрываются
//    per-step LNS из-за scope (per-step LNS работает с одним агентом за
//    раз через try_build).
//
// Параметры:
//   LORR_LNS3_K (default 2) — размер neighborhood для post-solve фазы.
//   LORR_LNS3_PICK (default UNIFORM) — same как LNS2_PICK.
//   LORR_LNS3_SEED (default 0xC0FFEEULL).
//
// Multi-agent destroy логика идентична MSEPIBTX_LNS2 K>=2 (см. .cpp).
class MSEPIBTX_LNS3 : public MSEPIBTX_LNS {
public:
    enum class PickPolicy {
        UNIFORM,
        WORST,
    };

private:
    Randomizer post_rnd;

    PickPolicy pick_policy = PickPolicy::UNIFORM;
    uint32_t neighborhood_size = 2;

    uint32_t post_lns_iterations = 0;
    uint32_t post_lns_accepted = 0;

    std::vector<uint32_t> active_robot_indices;
    std::vector<uint8_t> recently_picked;
    uint32_t tabu_reset_period = 5;
    uint32_t iters_since_tabu_reset = 0;

    std::vector<uint8_t> in_current_iteration;

    double old_score_post = 0;

    struct MultiDestroyEntry {
        uint32_t robot_id;
        uint32_t old_desired;
    };
    std::vector<MultiDestroyEntry> destroy_entries;

    [[nodiscard]] uint32_t pick_agent_post();

    [[nodiscard]] bool consider_post() const;

    RetType try_build_post(uint32_t r, uint32_t step, uint32_t &counter);

    bool repair_multi_agents_post(uint32_t k);

public:
    MSEPIBTX_LNS3(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                  uint32_t min_plan_steps);

    void solve(uint64_t seed);

    // Программные сеттеры (overrides env defaults). Используются обёртками
    // PMSEPIBTX_LNS{4,5,...} для конфигурации per-thread без env-races.
    void set_neighborhood_size(uint32_t k) { neighborhood_size = k; }
};

} // namespace straple
