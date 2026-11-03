#pragma once

#include <algorithm>
#include <cstdint>
#include <thread>

#define PRINT(...)

#define ENABLE_GG
#define ENABLE_PIBTS_ANNEALING
#define ENABLE_PIBTS_TRICK

inline uint32_t get_worker_threads() {
    const uint32_t hw = std::thread::hardware_concurrency();
    const uint32_t available = hw == 0 ? 4U : hw;
    return std::max<uint32_t>(1, std::min<uint32_t>(32, available));
}

inline constexpr int32_t PIBTS_STEPS = -1;
inline constexpr uint32_t INVALID_DIST = 0;
