#pragma once

#include <planner/msepibtx/msepibtx_tick.hpp>
#include <utils/randomizer.hpp>


namespace straple {

// MSEPIBTX_TICK_LNS — Per-Step LNS обвязка над MSEPIBTX_TICK (per-tick
// reservation model). Архитектура идентична MSEPIBTX_LNS, но базовый класс
// — MSEPIBTX_TICK, который держит per-tick reservation таблицы.
//
// Цель: дать LNS возможность находить cheap re-arrangements благодаря
// per-tick реализации (которая разрешает «паровозиков» в плотных коридорах
// warehouse). На non-warehouse картах эффект ожидается нейтральным; реальный
// прирост — на fulfill-A/B/C где LNS итерации могут шифт'ать train-like
// потоки агентов.
class MSEPIBTX_TICK_LNS : public MSEPIBTX_TICK {

    uint32_t lns_step = 0;

    Randomizer rnd;

    double old_score = 0;

    TimePoint step_end_time = TimePoint();

    bool consider();

    RetType try_build(uint32_t r, uint32_t step, uint32_t &counter);

    void try_build(uint32_t r, uint32_t step);

protected:
    void on_step_after_build(uint32_t step) override;

public:
    MSEPIBTX_TICK_LNS(Robots &robots, TimePoint end_time,
                      const std::vector<uint32_t> &operations,
                      uint32_t min_plan_steps);

    void solve(uint64_t seed);

    void run_lns_phase(uint32_t step);
    void set_seed_for_lns(uint64_t seed);
};

} // namespace straple
