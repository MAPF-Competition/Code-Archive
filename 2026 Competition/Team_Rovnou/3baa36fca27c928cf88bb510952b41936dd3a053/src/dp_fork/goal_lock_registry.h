#pragma once
// Shared per-goal hashed mutex registry.
//
// Extracted from parallel_guide.h (which serializes concurrent astar workers
// filling the SAME goal's heuristic table) so dist_oracle.h / goal_bfs_prefetch.h
// can serialize concurrent DistOracle table builds against the identical
// (goal & 1023) bucket -- ONE registry, so two independent producers racing on
// the same goal always contend on the same lock rather than each maintaining
// their own hashed-mutex array. dist_oracle.h cannot include parallel_guide.h
// directly (parallel_guide.h already includes dist_oracle.h), so this leaf
// header is the shared dependency both sides pull in instead.
#include <array>
#include <cstddef>
#include <mutex>

namespace DPFork {
namespace detail {
inline std::array<std::mutex, 1024>& goal_locks() {
    static std::array<std::mutex, 1024> m;
    return m;
}
}  // namespace detail
}  // namespace DPFork
