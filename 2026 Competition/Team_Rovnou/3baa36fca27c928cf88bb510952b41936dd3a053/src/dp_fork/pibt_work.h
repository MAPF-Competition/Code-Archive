#pragma once

// WORK-COUNTER bound for causalPIBT's priority-inheritance push recursion
// (docs/MAP_ROOT_STRATEGY.md orz P2; NMS-2024 mechanism, archive-audited:
// their PIBTS bounds pushes by TOTAL attempts per root build — abort at
// counter>1000, prune deep pushes earlier — and never stack-overflows at 6500
// agents; nobody in the 2024 field bounds by depth alone).
//
// Complements pibt_depth.h (hard depth backstop): the work counter bounds the
// TOTAL effort of one root causalPIBT call including re-tries across
// successors, which is what actually explodes on a saturated corridor fleet
// (a chain of length L can retry successors ~branch^L times).
//
// OPT-IN: LORR_PIBT_MAX_WORK, default 0 = unbounded = byte-identical to HEAD.
// Tiers (push_allowed): work <= limit/3 -> any depth; <= limit -> only shallow
// pushes (depth < kDeepDepth); > limit -> refused (push fails gracefully, the
// agent waits, exactly like the bottom-of-function push-fail semantics).
// Counter is thread_local (parallel restart rollouts race causalPIBT across
// worker threads) and reset at every root (depth==0) call.

#include <cstdlib>

namespace DPFork {
namespace PibtWork {

constexpr int kDeepDepth = 6;

// Pure parse (unit-testable with arbitrary strings).
inline long long parse_work_limit(const char* p) {
    if (p == nullptr || *p == '\0') return 0;
    const long long x = std::atoll(p);
    return x > 0 ? x : 0;
}

// CACHED: consulted on EVERY causalPIBT invocation; an uncached getenv here
// is a hot-path drag (see pibt_depth.h — the 2026-07-08 iron regression class).
inline long long limit() {
    static const long long v = parse_work_limit(std::getenv("LORR_PIBT_MAX_WORK"));
    return v;
}

inline long long& counter() {
    thread_local long long c = 0;
    return c;
}

inline void reset_root() { counter() = 0; }

inline bool push_allowed(long long work, int depth, long long lim) {
    if (lim <= 0) return true;
    if (work > lim) return false;
    if (work > lim / 3 && depth >= kDeepDepth) return false;
    return true;
}

}  // namespace PibtWork
}  // namespace DPFork
