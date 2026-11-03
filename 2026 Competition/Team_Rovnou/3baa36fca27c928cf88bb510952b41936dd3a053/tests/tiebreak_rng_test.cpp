// Unit test for src/dp_fork/tiebreak_rng.h — legacy rand() compatibility for
// ordinary rollouts plus deterministic, thread-safe tie-breaks for parallel
// restart workers. Framework-free; standalone:
//   g++ -std=c++17 -O2 tests/tiebreak_rng_test.cpp -o /tmp/tb && /tmp/tb
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <set>

#include "../src/dp_fork/tiebreak_rng.h"

using DPFork::tiebreak;
using DPFork::deterministic_tiebreak_source;
using DPFork::legacy_tiebreak_source;
using DPFork::next_tiebreak;

int main() {
    // (1) DETERMINISM: the same seed yields the same worker stream.
    std::uint64_t a = 0x123456789ULL, b = 0x123456789ULL;
    for (int i = 0; i < 200; i++) assert(tiebreak(a) == tiebreak(b));

    // (2) NON-NEGATIVE, matching rand()'s 0..INT_MAX domain (the PIBT_C field).
    std::uint64_t c = 999;
    for (int i = 0; i < 1000; i++) assert(tiebreak(c) >= 0);

    // (3) WELL-SPREAD: the stream advances and varies (a constant tie-break
    //     would collapse the candidate diversity the restart racing relies on).
    std::uint64_t d = 7;
    std::set<int> seen;
    for (int i = 0; i < 64; i++) seen.insert(tiebreak(d));
    assert(seen.size() > 60);  // ~all distinct

    // (4) SEED INDEPENDENCE: different seeds give different streams (so each
    //     restart's tie-break is genuinely distinct -> diverse rollouts).
    std::uint64_t e = 1, f = 2;
    int diff = 0;
    for (int i = 0; i < 64; i++)
        if (tiebreak(e) != tiebreak(f)) diff++;
    assert(diff > 60);

    // (5) PRODUCTION DEFAULT COMPATIBILITY: default rollout tie-break must
    //     keep the old rand() stream. The deterministic source is reserved for
    //     parallel restart workers, where rand() would be a data race.
    std::srand(1234);
    auto legacy = legacy_tiebreak_source();
    const int legacy_a = next_tiebreak(legacy);
    std::srand(1234);
    assert(legacy_a == std::rand());

    auto det_a = deterministic_tiebreak_source(42);
    auto det_b = deterministic_tiebreak_source(42);
    for (int i = 0; i < 100; i++) {
        assert(next_tiebreak(det_a) == next_tiebreak(det_b));
    }

    std::printf("tiebreak_rng_test: PASS\n");
    return 0;
}
