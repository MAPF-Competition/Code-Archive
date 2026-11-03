#pragma once

#include <planner/epibtx_tick/epibtx_tick.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// EPIBTX_TICK_MICRO — вариант EPIBTX_TICK для per-tick режима с inheritance
// of operations между тиками (warm-start). Тождественен EPIBTX_MICRO по
// структуре inheritance, но базируется на per-tick reservation модели
// EPIBTX_TICK вместо per-action EPIBTX.
//
// Идея inheritance такая же как в EPIBTX_MICRO:
//   - desires из прошлого тика — near-optimal seed.
//   - Если action завершился между тиками → shift через get_operation_next.
//   - Если desire невалидно → fallback на default seed=0.
//
// Класс — тонкая обёртка над EPIBTX_TICK: в конструкторе строит
// inherited_effective_ из inherited_desires (shift+validate), сохраняет
// для try_apply_inherited() — post-init warm-up который применяется
// после EPIBTX_TICK::solve().
class EPIBTX_TICK_MICRO : public EPIBTX_TICK {
protected:
    std::vector<uint32_t> inherited_effective_;

private:
    static std::vector<uint32_t> compute_effective_seed(
            const Robots &robots,
            const std::vector<uint32_t> &fallback_seed,
            const std::vector<uint32_t> &inherited_desires,
            const std::vector<int> &prev_loc,
            const std::vector<int> &prev_ori);

public:
    EPIBTX_TICK_MICRO(Robots &robots, TimePoint end_time,
                      const std::vector<uint32_t> &operations);

    EPIBTX_TICK_MICRO(Robots &robots, TimePoint end_time,
                      const std::vector<uint32_t> &operations,
                      const std::vector<uint32_t> &inherited_desires,
                      const std::vector<int> &prev_loc,
                      const std::vector<int> &prev_ori);

    EPIBTX_TICK_MICRO(Robots &robots, TimePoint end_time,
                      const std::vector<uint32_t> &operations,
                      const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                      const std::vector<std::vector<uint32_t>> &shared_robot_desires);

    void try_apply_inherited();
};

} // namespace straple
