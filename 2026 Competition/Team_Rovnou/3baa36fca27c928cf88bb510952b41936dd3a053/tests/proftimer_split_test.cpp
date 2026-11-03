// TIMER1 additive-enum contract: GuidePath split into GuideAstar (parallel) +
// FrankWolfe (serial). analyze_run.py keys phases by NAME, and the counter/phase
// arrays are int-indexed, so the new members MUST be appended before COUNT and
// every pre-existing name/position MUST be unchanged.
#include <cassert>
#include <cstdio>
#include <cstring>

#include "../inc/ProfTimer.h"

int main() {
    using LorrProf::Phase;
    using LorrProf::phase_name;
    // new members present with the exact names the amdahl_fit script parses
    assert(std::strcmp(phase_name(Phase::GuideAstar), "guide_astar") == 0);
    assert(std::strcmp(phase_name(Phase::FrankWolfe), "frank_wolfe") == 0);
    // pre-existing names unchanged (parent GuidePath + the PARENT_PHASES)
    assert(std::strcmp(phase_name(Phase::GuidePath), "guide_path") == 0);
    assert(std::strcmp(phase_name(Phase::Scheduler), "scheduler") == 0);
    assert(std::strcmp(phase_name(Phase::Planner), "planner") == 0);
    assert(std::strcmp(phase_name(Phase::Executor), "executor") == 0);
    // additive: new members appended before COUNT, after the last old member
    assert(static_cast<int>(Phase::Executor) < static_cast<int>(Phase::GuideAstar));
    assert(static_cast<int>(Phase::GuideAstar) < static_cast<int>(Phase::FrankWolfe));
    assert(static_cast<int>(Phase::FrankWolfe) < static_cast<int>(Phase::COUNT));
    std::printf("proftimer_split test passed\n");
    return 0;
}
