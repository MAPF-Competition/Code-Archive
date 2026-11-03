// Unit test for the hybrid scheduler routing policy (src/scheduler_policy.h).
//
// Competition evidence (4 submissions, 2026-04, project memory): the default
// scheduler's full BFS-distance scan wins on corridor-heavy fulfillment maps
// (the Manhattan TOP-K pre-filter misses optimal tasks behind shelving walls),
// while the custom batch scheduler wins on open maps and tiny mazes.
// Pure logic — no framework dependencies; compiled standalone by
// `make test-standalone`.
#include <cassert>

#include "../src/scheduler_policy.h"

int main() {
    using SchedulerPolicy::use_default_scheduler;

    // Local fulfill profile (warehouse_long_corridor_large):
    // walkable=38643, corridor ratio=0.710 -> DEFAULT (full scan).
    assert(use_default_scheduler(0.710, 38643));

    // Random 64x64 (walkable=3687, open) -> CUSTOM.
    assert(!use_default_scheduler(0.15, 3687));

    // Maze: corridor-heavy but tiny (maze-32-32-2, ~700 walkable) -> CUSTOM;
    // with few cells the TOP-K pre-filter is near-exhaustive and competition
    // data favored the custom path on maze.
    assert(!use_default_scheduler(0.82, 700));

    // Open city/game maps (bos/orz scale) -> CUSTOM.
    assert(!use_default_scheduler(0.30, 47768));
    assert(!use_default_scheduler(0.25, 90000));

    // Sortation/warehouse class at scale -> DEFAULT.
    assert(use_default_scheduler(0.55, 30000));

    // The warehouse/sortation A/B probe must force only maps that the base
    // policy would route to DEFAULT through CUSTOM, leaving open/tiny maps alone.
    assert(SchedulerPolicy::warehouse_custom_probe_routes_custom(true, 0.55, 30000));
    assert(!SchedulerPolicy::warehouse_custom_probe_routes_custom(false, 0.55, 30000));
    assert(!SchedulerPolicy::warehouse_custom_probe_routes_custom(true, 0.15, 30000));
    assert(!SchedulerPolicy::warehouse_custom_probe_routes_custom(true, 0.82, 700));

    // Threshold boundaries: ratio >= 0.5 AND walkable >= 10000.
    assert(use_default_scheduler(0.5, 10000));
    assert(!use_default_scheduler(0.4999, 10000));
    assert(!use_default_scheduler(0.5, 9999));

    // ---- CAP-CONSISTENCY INVARIANT (latent footgun seal) ----
    // The per-map agent cap (room=100, orz=1200, iron=1750) is honored ONLY on
    // the CUSTOM route: DefaultPlanner::schedule_plan never reads g_agent_cap.
    // So a CAPPED map routed to the DEFAULT scheduler silently drops its cap
    // (the measured room +46.75 / orz +7.97% would vanish). cap_requires_custom
    // is the seal the scheduler ANDs into the route decision: capped => custom.
    using SchedulerPolicy::cap_requires_custom;
    assert(!cap_requires_custom(0, 400));      // uncapped: follow the corridor policy
    assert(cap_requires_custom(100, 150));     // room (cap bites)
    assert(cap_requires_custom(1200, 1800));   // orz (cap bites)
    assert(cap_requires_custom(6000, 10000));  // iron (cap bites at 10k)
    assert(!cap_requires_custom(6000, 2500));   // fulfill-A-like: cap inert => keep DEFAULT route

    // Final "route to default" = base corridor policy AND not capped. A capped
    // map must NEVER route to default, regardless of corridor_ratio/walkable —
    // the footgun is a future capped corridor map or a threshold/ratio drift.
    auto routes_default = [](double ratio, int walk, int cap) {
        return use_default_scheduler(ratio, walk) && !cap_requires_custom(cap, 10000);
    };
    // Hypothetical capped CORRIDOR map: base policy says DEFAULT, the seal
    // forces CUSTOM (without it the cap would be silently dropped).
    assert(!routes_default(0.71, 38643, 100));
    // The real capped maps already route custom; the seal keeps it so.
    assert(!routes_default(0.022, 3646, 100));    // room (walkable<10000)
    assert(!routes_default(0.035, 96603, 1200));  // orz (corridor_ratio<0.5)
    // Uncapped corridor map (fulfill) still routes DEFAULT — baseline unchanged.
    assert(routes_default(0.71, 38643, 0));

    using SchedulerPolicy::warmup_covers_all;

    // A HeuristicTable is an unordered_map<int,int> (~48B/entry), so a full
    // table costs walkable*48B and warming ALL roots costs walkable^2*48B.
    // Partial scan-order warm-up is useless (tasks query tables rooted at
    // errand cells, not scan-order cells) and OOM-killed the 8g bench
    // container twice — so warm-up is all-or-nothing: only when full
    // coverage fits the budget; otherwise stay fully lazy like v3.1.0.

    // fulfill local map: 38643 walkable -> ~71.7GB full cost -> lazy.
    assert(!warmup_covers_all(38643, 2048));

    // random 64x64: 3687 walkable -> ~622MB -> warm all (true O(1) lookups).
    assert(warmup_covers_all(3687, 2048));

    // maze/room scale: trivially warmable.
    assert(warmup_covers_all(700, 2048));

    // Cutover at 2048MB: walkable^2 * 48 <= 2GiB  <=>  walkable <= 6688.
    assert(warmup_covers_all(6688, 2048));
    assert(!warmup_covers_all(6689, 2048));

    // Degenerate inputs.
    assert(!warmup_covers_all(0, 2048));
    assert(!warmup_covers_all(3687, 0));

    return 0;
}
