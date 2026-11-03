#pragma once

// S2: crisscross guidance graph — static directed edge-weight bias that
// organizes traffic into alternating one-way rows/columns.
//
// Research basis (2026-06-11 workflow): guidance is the dominant
// throughput multiplier on warehouse-class maps (WPPL warehouse-8000:
// 5.89 -> 31.34 tasks/step WITH a guidance graph; PIBT 10.37), and plain
// crisscross captures 85-88% of fully-optimized guidance value (GGO,
// arXiv:2402.01446) at zero offline compute. Our measured target:
// fulfill-B/C 3.2-3.4x gap to #1 and iron's congestion.
//
// Unit discipline (the I3 lesson: tick-unit penalties in cell-unit
// heuristics measured -23%): the bias adds to the A* edge cost g, whose
// unit is time steps per move. kAgainstPenalty is a SMALL integer in the
// same unit — going against the preferred direction reads as "slightly
// longer", enough to break ties toward one-way flow without forcing
// hundreds-of-cells detours.
//
// Enabled per map via MapConfig (corridor-warehouse class); LORR_GUIDE
// overrides: "on"/"1" forces on, "off"/"0" forces off.

#include <cstdlib>
#include <cstring>

#include "SharedEnv.h"

namespace DPFork {
namespace Guidance {

// 0=E(+1), 1=S(+cols), 2=W(-1), 3=N(-cols) — matches get_d/Action order.
// Against-flow penalty in time-step units. Runtime-tunable for sweeps:
// LORR_GUIDE_P=<int> (long single-width corridors likely need >>2 — a
// +2 deterrent is invisible next to a 50-cell corridor commitment).
inline int& penalty_ref() { static int p = 8; return p; }

// Effective penalty: MapConfig default, overridable via LORR_GUIDE_P.
inline int against_penalty() {
    static const int env_v = [] {
        const char* p = std::getenv("LORR_GUIDE_P");
        return p != nullptr ? std::atoi(p) : -1;
    }();
    return env_v >= 0 ? env_v : penalty_ref();
}

inline bool& active() { static bool a = false; return a; }

// -1 = forced off, +1 = forced on, 0 = follow MapConfig.
inline int env_override() {
    static const int v = [] {
        const char* p = std::getenv("LORR_GUIDE");
        if (p == nullptr) return 0;
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
        return 0;
    }();
    return v;
}

inline void set_active(bool map_default) {
    const int ov = env_override();
    active() = ov == 0 ? map_default : (ov > 0);
}

inline void set_penalty(int map_default) { penalty_ref() = map_default; }

// Crisscross: even rows prefer East, odd rows prefer West; even columns
// prefer South, odd columns prefer North. Moving against the preference
// pays kAgainstPenalty time-units; along it pays 0.
inline int edge_penalty(const SharedEnvironment* env, int from, int dir) {
    if (!active()) return 0;
    const int row = from / env->cols;
    const int col = from % env->cols;
    const int p = against_penalty();
    if (dir == 0) return (row & 1) ? p : 0;  // E on odd row
    if (dir == 2) return (row & 1) ? 0 : p;  // W on even row
    if (dir == 1) return (col & 1) ? p : 0;  // S on odd col
    if (dir == 3) return (col & 1) ? 0 : p;  // N on even col
    return 0;
}

}  // namespace Guidance
}  // namespace DPFork
