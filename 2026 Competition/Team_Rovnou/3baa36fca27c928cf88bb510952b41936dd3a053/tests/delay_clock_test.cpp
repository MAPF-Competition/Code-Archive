// Unit test for src/DelayClock.h — cross-thread freeze bookkeeping.
//
// Pure logic (atomics only, no framework headers); compiled standalone by
// `make test-standalone`.
#include <cassert>

#include "../src/DelayClock.h"

int main() {
    using namespace DelayClock;

    init(3);

    // Freeze streak accounting: consecutive inDelay ticks accumulate,
    // a non-delayed tick resets to zero.
    observe(0, true);
    observe(0, true);
    observe(0, true);
    observe(1, true);
    observe(1, false);
    assert(frozen_ticks(0) == 3);
    assert(frozen_ticks(1) == 0);
    assert(frozen_ticks(2) == 0);

    // Out-of-range queries are safe.
    assert(frozen_ticks(-1) == 0);
    assert(frozen_ticks(99) == 0);

    // long_frozen threshold: standard-profile micro-delays (1-8 ticks merged)
    // must NOT trip it; official high-magnitude freezes (50-200) must.
    for (int i = 0; i < kFrozenThresholdTicks - 3; ++i) observe(2, true);
    assert(!long_frozen(2));
    observe(2, true);
    observe(2, true);
    observe(2, true);
    assert(long_frozen(2));

    // expected_remaining for duration ~ U[dmin,dmax]:
    //   elapsed < dmin  -> mean total - elapsed
    //   elapsed >= dmin -> survivor is U[elapsed,dmax], remaining mean half
    assert(expected_remaining(0, 50, 200) == 125);
    assert(expected_remaining(30, 50, 200) == 95);
    assert(expected_remaining(50, 50, 200) == 75);
    assert(expected_remaining(150, 50, 200) == 25);
    assert(expected_remaining(200, 50, 200) == 1);   // floor at 1
    assert(expected_remaining(500, 50, 200) == 1);   // past max: floor
    assert(expected_remaining(0, -1, -1) == 1);      // unconfigured: floor

    // Re-init resets state.
    init(2);
    assert(frozen_ticks(0) == 0);

    return 0;
}
