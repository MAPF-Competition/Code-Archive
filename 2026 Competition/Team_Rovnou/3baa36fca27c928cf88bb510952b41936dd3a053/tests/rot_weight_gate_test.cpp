// Gate test for LORR_ROT_W — the PIBT rot_rank rotation-penalty multiplier.
//
// Contract: rot_weight() is read once from the env. Unset (or <=0/garbage) => 1,
// which is IDENTITY (the shipped rot_rank term `min_heuristic += rot` is
// unchanged, src/dp_fork/pibt.cpp). A positive integer scales how hard PIBT
// de-prioritizes turning successors. Cached on first read, so the harness runs
// this binary once per env value with the expected weight as argv[1].
#include "delay_state.h"

#include <cstdio>
#include <cstdlib>

int main(int argc, char** argv) {
    const int expected = (argc > 1) ? std::atoi(argv[1]) : 1;  // unset => 1 (identity)
    const int w = DPFork::DelayState::rot_weight();
    if (w != expected) {
        std::fprintf(stderr, "LORR_ROT_W rot_weight()=%d, expected %d\n", w, expected);
        return 1;
    }
    return 0;
}
