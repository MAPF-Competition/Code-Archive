// RED-first unit test for the causalPIBT push WORK-COUNTER bound
// (docs/MAP_ROOT_STRATEGY.md orz P2, NMS-2024 mechanism: bound the push
// recursion by TOTAL work per root call with depth-tiered pruning, instead of
// depth alone). Pure helpers; wiring is in pibt.cpp. Build -UNDEBUG.
#include <cassert>
#include <cstdlib>

#include "../src/dp_fork/pibt_work.h"

using namespace DPFork::PibtWork;

int main() {
    // Pure parse (runtime limit() is a CACHED wrapper — hot-path safe).
    assert(parse_work_limit(nullptr) == 0);
    assert(parse_work_limit("") == 0);
    assert(parse_work_limit("1000") == 1000);
    assert(parse_work_limit("0") == 0);
    assert(parse_work_limit("-5") == 0);
    // cached default in THIS process (env unset): 0 = unbounded = byte-identical
    unsetenv("LORR_PIBT_MAX_WORK");
    assert(limit() == 0);

    // push_allowed(work, depth, limit) — NMS-style tiers:
    //  limit=0 -> always allowed (unbounded)
    //  work <= limit/3          -> allowed at any depth
    //  limit/3 < work <= limit  -> allowed only for shallow pushes (depth < 6)
    //  work > limit             -> refused
    assert(push_allowed(1000000, 50, 0));
    assert(push_allowed(300, 50, 1000));    // cheap so far: any depth
    assert(push_allowed(999, 5, 1000));     // pricey but shallow: ok
    assert(!push_allowed(999, 6, 1000));    // pricey and deep: pruned
    assert(!push_allowed(1001, 1, 1000));   // over budget: refused
    assert(!push_allowed(1001, 0, 1000));

    // per-root counter: reset + increment semantics
    counter() = 7;
    reset_root();
    assert(counter() == 0);
    ++counter();
    ++counter();
    assert(counter() == 2);

    return 0;
}
