#pragma once

// Recursion-depth cap for causalPIBT's priority-inheritance chain
// (docs/DEEP_ARCH_INVESTMENT.md candidate C).
//
// causalPIBT pushes a blocked lower-priority agent by RECURSING (pibt.cpp), so
// the recursion depth equals the push-chain length, which is bounded only by
// the active agent count. Each frame allocates neighbours/successors vectors.
// On a large fleet on a vast map (orz, 3600 agents) a long chain overflows the
// worker-thread stack -> crash (ASan-confirmed stack-overflow). This is why the
// planner cannot run a large active fleet, and a structural piece of the orz
// gap to teams that coordinate large fleets.
//
// This is an OPT-IN experimental safety valve. The DEFAULT is far above every
// realistic push chain (kUnbounded), so it NEVER fires on any shipped map =>
// byte-identical to HEAD. It fires only when LORR_PIBT_MAX_DEPTH is set low for
// the large-fleet (fraction-cap) experiments, where an over-deep push is failed
// gracefully (the agent waits, exactly like the bottom-of-function push-fail)
// instead of overflowing the worker-thread stack (~500-800 frames on the 512KB
// default std::thread stack -> crash, ASan-confirmed at orz 3600). A
// non-positive/empty override keeps the unbounded default.
//
// The BYTE-IDENTICAL SHIP fix (larger worker-thread stacks) is deferred until
// the fraction-cap thesis is confirmed; until then this valve unblocks the
// large-fleet measurement without touching shipped behavior.

#include <cstdlib>

namespace DPFork {

inline constexpr int kPibtDepthUnbounded = 1 << 30;  // effectively no cap

// Pure parse (unit-testable with arbitrary strings).
inline int parse_depth_limit(const char* p) {
    if (p != nullptr && *p != '\0') {
        const int v = std::atoi(p);
        if (v > 0) return v;
    }
    return kPibtDepthUnbounded;
}

// CACHED: causalPIBT consults this on EVERY invocation (millions/episode);
// an uncached getenv here is a hot-path drag that measurably starves the
// guide-path supply on 10k-agent maps (the 2026-07-08 iron regression class).
inline int pibt_chain_depth_limit() {
    static const int v = parse_depth_limit(std::getenv("LORR_PIBT_MAX_DEPTH"));
    return v;
}

}  // namespace DPFork
