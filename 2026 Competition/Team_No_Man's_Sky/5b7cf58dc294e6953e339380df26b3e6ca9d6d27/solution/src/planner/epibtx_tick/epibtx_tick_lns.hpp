#pragma once

#include <planner/epibtx_tick/epibtx_tick.hpp>
#include <utils/randomizer.hpp>

namespace straple {

// EPIBTX_TICK + Large Neighborhood Search.
// LNS-надстройка над EPIBTX_TICK (per-tick reservation): после первичного
// build-pass в случайно перемешанном порядке заново строит каждого робота через
// try_build, принимая лишь те перестроения, которые не ухудшают cur_score
// (consider()). Цикл выполняется до истечения end_time. Паттерн зеркалит
// EPIBTX_LNS : public EPIBTX (см. solution/src/planner/epibtx_lns/epibtx_lns.hpp),
// но базовый класс — EPIBTX_TICK, поэтому LNS оптимизирует tick-резервацию.
//
// deadlock-override считается ОДИН раз, после LNS-свипов, на финальных desires
// (через унаследованный apply_deadlock_force_rotate()).
class EPIBTX_TICK_LNS : public EPIBTX_TICK {

    uint32_t lns_step = 0;

    // Число LNS-свипов (полных проходов try_build по всем агентам) за один
    // solve() — метрика «успел ли LNS покрутиться».
    uint64_t lns_sweeps_ = 0;

    Randomizer rnd;

    [[nodiscard]] bool consider() const;

    RetType try_build(uint32_t r, uint32_t &counter);

    void try_build(uint32_t r);

public:
    EPIBTX_TICK_LNS(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                    uint32_t wait_cap = 0);

    EPIBTX_TICK_LNS(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                    const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                    const std::vector<std::vector<uint32_t>> &shared_robot_desires);

    void solve(uint64_t seed);

    [[nodiscard]] uint32_t get_lns_steps() const { return lns_step; }

    [[nodiscard]] uint64_t get_lns_sweeps() const { return lns_sweeps_; }
};

} // namespace straple
