#pragma once

// FWRB26 C0b: decompose the Frank-Wolfe per-window cost into A* node
// expansions and wall time. The C0a FW-regime probe showed FW reaches only
// ~100 of 1200 active agents per window on orz before its deadline, so the
// bottleneck is per-agent A* cost. This split attributes that cost to two
// independent factors -- expansions per search and microseconds per expansion
// -- so the repair (fewer expansions vs a cheaper inner loop) is decidable
// from the receipt rather than guessed. Framework-free arithmetic; the raw
// counters are gathered in flow.cpp around the FW loop.

#include <cstdint>

namespace DPFork {
namespace FwCost {

struct Decomposition {
    long long attempted = 0;    // FW update_traj() calls issued this window
    long long expansions = 0;   // A* node expansions across those calls
    long long wall_us = 0;      // wall time spent in the FW loop this window
};

inline double expansions_per_attempt(const Decomposition& d) {
    return d.attempted > 0
        ? static_cast<double>(d.expansions) / static_cast<double>(d.attempted)
        : 0.0;
}

inline double us_per_expansion(const Decomposition& d) {
    return d.expansions > 0
        ? static_cast<double>(d.wall_us) / static_cast<double>(d.expansions)
        : 0.0;
}

inline double us_per_attempt(const Decomposition& d) {
    return d.attempted > 0
        ? static_cast<double>(d.wall_us) / static_cast<double>(d.attempted)
        : 0.0;
}

}  // namespace FwCost
}  // namespace DPFork
