// Gate test for LORR_TURN_W — the Stage-1 guide-A* turn penalty weight.
//
// Contract: weight() reads the env override once, while the per-map default is
// live. Unset env inherits map_default_w(); a positive integer overrides it; 0
// or off forces behavior-identity. Because the env state is cached on first
// read, the harness runs this binary once per env value and passes:
//   argv[1] expected effective weight
//   argv[2] optional per-map default to seed before weight()
#include "turn_penalty.h"

#include <cstdio>
#include <cstdlib>

int main(int argc, char** argv) {
    const int expected = (argc > 1) ? std::atoi(argv[1]) : 0;  // unset => 0 (OFF)
    const int map_default = (argc > 2) ? std::atoi(argv[2]) : 0;
    DPFork::TurnPenalty::map_default_w() = map_default;
    const int w = DPFork::TurnPenalty::weight();
    if (w != expected) {
        std::fprintf(stderr, "LORR_TURN_W weight()=%d, expected %d\n", w, expected);
        return 1;
    }
    return 0;
}
