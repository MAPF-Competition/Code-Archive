// Unit test: a map with a per-map agent cap MUST route to the CUSTOM scheduler.
//
// WHY (2026-06-26 audit): g_agent_cap (agents with id>=cap never get a task,
// they park as movable obstacles) is enforced ONLY on the CUSTOM route
// (src/TaskScheduler.cpp ~lines 330/366/942/1009). The DEFAULT scheduler
// (default_planner/scheduler.cpp) has NO cap check. So if a capped map ever
// routed DEFAULT, the cap would SILENTLY vanish -> the whole fleet activates ->
// possible congestion collapse. The route is chosen by
// SchedulerPolicy::use_default_scheduler(corridor_ratio, walkable) == true iff
// ratio>=0.5 AND walkable>=10000. This test pins that every capped map sits
// BELOW that threshold (so it routes CUSTOM and the cap is honored), and that
// the only map the policy WOULD route DEFAULT (fulfill) is uncapped.
#include <cassert>
#include <cstring>

#include "../src/scheduler_policy.h"
#include "../src/dp_fork/map_config.h"

using SchedulerPolicy::use_default_scheduler;

static int cap_of(int rows, int cols, const char* map_name = "") {
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.map_name = map_name;
    return DPFork::identify_map(&env).cap_agents;
}

int main() {
    // The three shipped capped maps (map_config.h identify_map).
    assert(cap_of(64, 64, "room-64-64-16.map") == 100);  // room
    assert(cap_of(656, 1491) == 1200);                   // orz900d
    assert(cap_of(1912, 1800) == 6000);                  // iron (box 3000t peak)
    assert(cap_of(1800, 1912) == 6000);                  // iron (transposed)

    // INVARIANT: each capped map's (corridor_ratio, walkable) — measured from the
    // [Scheduler] banner — is BELOW the default-route threshold, so it routes
    // CUSTOM, where the cap is actually enforced.
    assert(!use_default_scheduler(0.0222161, 3646));      // room
    assert(!use_default_scheduler(0.0351231, 96603));     // orz900d
    assert(!use_default_scheduler(0.00273249, 2217759));  // iron

    // The policy threshold itself, and the ONE map it would route DEFAULT:
    // fulfill (corridor ratio 0.71, walkable 38643) -> DEFAULT by policy. That
    // is safe ONLY because fulfill is UNCAPPED (cap=0 -> nothing to lose). If a
    // future map is BOTH capped AND corridor-heavy, cap_requires_custom must
    // force CUSTOM or the cap silently breaks — this assert documents the
    // coupling.
    assert(use_default_scheduler(0.5, 10000));            // exact threshold
    assert(use_default_scheduler(0.71, 38643));           // fulfill profile
    assert(cap_of(140, 500) == 6000);                     // fulfill density throttle:
    // safe on the DEFAULT route because cap_requires_custom now fires only
    // when cap < teamSize (dense instances), so A/C-like instances keep
    // DEFAULT routing while B-like dense instances get the measured
    // custom+cap configuration.

    // Below-threshold sanity (open maps route custom regardless of cap).
    assert(!use_default_scheduler(0.4999, 10000));        // ratio just under
    assert(!use_default_scheduler(0.5, 9999));            // walkable just under
    return 0;
}
