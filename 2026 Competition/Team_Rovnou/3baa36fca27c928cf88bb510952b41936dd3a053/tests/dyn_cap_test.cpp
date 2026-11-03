// Unit test for DPFork::DynCap::select_capped (src/dp_fork/dyn_cap.h).
// Pins the dynamic cap-membership selection vs the static id<cap baseline:
// keep the `cap` agents nearest a free task (working agents forced in), park the
// rest -- deterministically.
#include <cassert>

#include "../src/dp_fork/dyn_cap.h"

using DPFork::DynCap::select_capped;

int main() {
    const long long FAR = 1000;

    // cap=0 (uncapped): nobody parked.
    {
        auto c = select_capped(4, 0, {5, 5, 5, 5}, {0, 0, 0, 0});
        for (int i = 0; i < 4; ++i) assert(c[i] == 0);
    }
    // cap>=n: everybody active.
    {
        auto c = select_capped(3, 3, {9, 9, 9}, {0, 0, 0});
        for (int i = 0; i < 3; ++i) assert(c[i] == 0);
    }

    // Core: 4 agents, cap=2. Distances pick the 2 nearest; the far 2 park.
    // STATIC id<cap would keep {0,1}; DYNAMIC keeps the nearest {2,3}.
    {
        // agent: 0 far(30), 1 far(40), 2 near(2), 3 near(5); none working.
        auto c = select_capped(4, 2, {30, 40, 2, 5}, {0, 0, 0, 0});
        assert(c[2] == 0 && c[3] == 0);     // near agents stay active
        assert(c[0] == 1 && c[1] == 1);     // far agents parked
    }

    // Working agents are FORCED active even if far (opened task can't drop).
    {
        // agent 0 working(dist 99), 1 near(1), 2 near(2), 3 far(50). cap=2.
        // working agent 0 must stay; then the single nearest non-working (1).
        auto c = select_capped(4, 2, {99, 1, 2, 50}, {1, 0, 0, 0});
        assert(c[0] == 0);                  // working -> active despite far
        assert(c[1] == 0);                  // nearest non-working -> active
        assert(c[2] == 1 && c[3] == 1);     // parked
    }

    // Determinism: equal distances break ties by id (stable).
    {
        auto c = select_capped(4, 2, {7, 7, 7, 7}, {0, 0, 0, 0});
        assert(c[0] == 0 && c[1] == 0);     // lowest ids kept
        assert(c[2] == 1 && c[3] == 1);
        // active count is exactly cap
        int active = 0;
        for (int i = 0; i < 4; ++i) active += (c[i] == 0);
        assert(active == 2);
    }

    // More working than cap: only the first `cap` (id order) stay; rest park
    // even though "working" -- a documented degenerate (shouldn't happen since
    // working count <= cap by construction, but the selection must not crash).
    {
        auto c = select_capped(4, 2, {FAR, FAR, FAR, FAR}, {1, 1, 1, 1});
        int active = 0;
        for (int i = 0; i < 4; ++i) active += (c[i] == 0);
        assert(active == 2);                // active count still capped
    }

    return 0;
}
