#pragma once

#include <planner/epibtx_micro/epibtx_micro.hpp>
#include <utils/randomizer.hpp>


namespace straple {

// EPIBTX_MICRO_LNS — LNS-надстройка над EPIBTX_MICRO для per-tick режима.
// По структуре идентична EPIBTX_LNS (см. epibtx_lns.hpp), но с двумя
// отличиями:
//   1. Наследует от EPIBTX_MICRO (поддерживает inheritance constructor для
//      будущей интеграции warm-start).
//   2. parallel_solve / solve пропускают agents в skipped_init_ — иначе
//      remove_path падает на ASSERT 321 ("removing pos not owned by r"),
//      потому что skipped agents имеют partial reservation. EPIBTX_LNS не
//      имеет этой проверки (per-round main_planner mode не использует
//      skipped_init_), поэтому прямой переиспользовать EPIBTX_LNS в
//      per-tick невозможен (см. prompt: "EPIBTX_LNS для per-tick: crash
//      несовместим со skipped_init_").
class EPIBTX_MICRO_LNS : public EPIBTX_MICRO {

    uint32_t lns_step = 0;

    Randomizer rnd;

    bool consider();

    RetType try_build(uint32_t r, uint32_t &counter);

    void try_build(uint32_t r);

public:
    EPIBTX_MICRO_LNS(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations);

    EPIBTX_MICRO_LNS(Robots &robots, TimePoint end_time,
                     const std::vector<uint32_t> &operations,
                     const std::vector<uint32_t> &inherited_desires,
                     const std::vector<int> &prev_loc,
                     const std::vector<int> &prev_ori);

    // Shared-init для PEPIBTX_MICRO_LNS portfolio.
    EPIBTX_MICRO_LNS(Robots &robots, TimePoint end_time,
                     const std::vector<uint32_t> &operations,
                     const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                     const std::vector<std::vector<uint32_t>> &shared_robot_desires);

    void solve(uint64_t seed);

    void parallel_solve(uint64_t seed);

    [[nodiscard]] uint32_t get_lns_steps() const;
};

} // namespace straple
