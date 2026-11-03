#pragma once

// EPIBTX2_LNS = EPIBTX_LNS с взведённой моделью КОЛЛИЗИЙ (collide_enabled=true в
// базовом EPIBTX). LNS-цикл (try_build/consider, destroy/repair по cur_score)
// наследуется ПОД КОПИРКУ — он collision-agnostic: телескопический штраф коллизий
// (collide_penalty за пару на разрешённой глубине) уже сидит в cur_score, поэтому
// LNS, максимизируя cur_score, ЗАОДНО минимизирует коллизии, удерживая лишь те,
// что реально окупаются throughput'ом. Это и есть «оптимизация коллизий».
//
// Параметры — те же LORR_EPIBTX2_COLLIDE_* (читаются базой при collide_enabled):
// COLLIDE_FROM_DEPTH (глубина строгой коллизии), COLLIDE_PENALTY, COLLIDE_EDGES,
// COLLIDE_EMIT_SAFE (эмит только строгого префикса [0,K) горизонта).
//
// Header-only — без правок CMake (логика в уже-собираемых epibtx/*.cpp и
// epibtx_lns/*.cpp). Запуск: LORR_PLANNER=EPIBTX2_LNS. Флагман EPIBTX_LNS не
// трогает (там collide_enabled=false).

#include <planner/epibtx_lns/epibtx_lns.hpp>

#include <cstdint>
#include <vector>

namespace straple {

class EPIBTX2_LNS : public EPIBTX_LNS {
public:
    EPIBTX2_LNS(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &seed,
                uint32_t threads)
        : EPIBTX_LNS(robots, end_time, seed, threads, /*collide_enabled=*/true) {}
};

} // namespace straple
