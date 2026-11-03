// RED-first unit test for the causalPIBT recursion-depth cap
// (docs/DEEP_ARCH_INVESTMENT.md candidate C, C-1 crash fix). Pure helper; the
// guard wiring is in pibt.cpp and verified by the release orz-3600 no-crash
// integration check. Build -UNDEBUG so asserts are live.
#include <cassert>
#include <cstdlib>

#include "../src/dp_fork/pibt_depth.h"

using DPFork::pibt_chain_depth_limit;

int main() {
    // Pure parse (the runtime gate is a CACHED wrapper — hot-path safe; the
    // value logic is tested here via the parse fn with arbitrary strings).
    using DPFork::parse_depth_limit;
    assert(parse_depth_limit(nullptr) == DPFork::kPibtDepthUnbounded);
    assert(parse_depth_limit("") == DPFork::kPibtDepthUnbounded);
    assert(parse_depth_limit("400") == 400);   // crash-free at orz 3600
    assert(parse_depth_limit("0") == DPFork::kPibtDepthUnbounded);
    assert(parse_depth_limit("-5") == DPFork::kPibtDepthUnbounded);
    // cached default in THIS process (env unset): unbounded => the guard never
    // fires on any shipped map => byte-identical to HEAD.
    unsetenv("LORR_PIBT_MAX_DEPTH");
    assert(pibt_chain_depth_limit() == DPFork::kPibtDepthUnbounded);
    assert(pibt_chain_depth_limit() > 100000);

    return 0;
}
