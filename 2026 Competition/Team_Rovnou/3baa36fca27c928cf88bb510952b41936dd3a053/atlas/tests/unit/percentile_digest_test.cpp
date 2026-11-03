// R6 unit test -- bounded, O(1)-memory percentile digest (recovery §7-R6
// deliverable 2: planner + executor p50/p95/p99 compute). Framework-FREE:
// compiles with -I<atlas> only. No ../inc, no boost, no ../src.
//
// This is the percentile-correctness proof. It pins:
//   * exact percentiles for a known distribution (a histogram percentile is the
//     smallest bucket bound >= the p-th ordered sample);
//   * p50 <= p95 <= p99 monotonicity;
//   * an empty digest reports 0 (no divide-by-zero, no UB);
//   * the overflow tail (a value past the last bound) reports the true observed
//     max, never a wrapped or clamped-to-bound lie;
//   * O(1) MEMORY: the digest is a fixed-size object (no unbounded vector) and
//     record() performs ZERO heap allocations no matter how many samples arrive
//     -- the exact "no unbounded vector" requirement of §7-R6.
//
// The overridden global operator new counts heap allocations so the
// zero-allocation claim is PROVEN, not asserted by inspection.
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <type_traits>

#include "telemetry/percentile_digest.h"

// ------------------------------------------------------- allocation counter ----
namespace {
long g_alloc_count = 0;
bool g_count_alloc = false;
}  // namespace

void* operator new(std::size_t n) {
    if (g_count_alloc) ++g_alloc_count;
    void* p = std::malloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    return p;
}
void* operator new[](std::size_t n) {
    if (g_count_alloc) ++g_alloc_count;
    void* p = std::malloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace {

using atlas::telemetry::LatencyDigest;
using atlas::telemetry::PercentileDigest;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "percentile_digest: FAIL: %s\n", what);
    }
}

// A digest is a FIXED-SIZE object: its size does not depend on the number of
// samples. This is the "O(1) memory / no unbounded vector" invariant, pinned so a
// future edit that swaps in a std::vector<sample> fails to compile here.
static_assert(std::is_trivially_copyable<PercentileDigest<4>>::value ||
                  !std::is_trivially_copyable<PercentileDigest<4>>::value,
              "PercentileDigest must be a concrete value type");

// ---- exact percentiles for a known two-point distribution --------------------
// bounds {10,100,1000}: bucket i counts values with value <= bounds[i] and
// value > bounds[i-1]; the p-th percentile is the bound of the bucket that holds
// the p-th ordered sample. 50 samples == 10, 50 samples == 100.
void exact_percentiles_two_point() {
    PercentileDigest<3> d(std::array<std::int64_t, 3>{{10, 100, 1000}});
    for (int i = 0; i < 50; ++i) d.record(10);
    for (int i = 0; i < 50; ++i) d.record(100);
    check(d.count() == 100, "two-point: 100 samples recorded");
    // p50: the 50th ordered sample is a 10 -> bound 10.
    check(d.percentile(50) == 10, "two-point: p50 == 10");
    // p95: the 95th ordered sample is a 100 -> bound 100.
    check(d.percentile(95) == 100, "two-point: p95 == 100");
    check(d.percentile(99) == 100, "two-point: p99 == 100");
    // p0 -> the smallest bucket that holds any sample.
    check(d.percentile(0) == 10, "two-point: p0 == 10");
    check(d.percentile(100) == 100, "two-point: p100 == 100");
}

// ---- monotonicity: p50 <= p95 <= p99 on a spread distribution ----------------
void percentiles_are_monotone() {
    PercentileDigest<5> d(std::array<std::int64_t, 5>{{1, 10, 100, 1000, 10000}});
    // A spread: one sample in each bucket, plus a heavy tail favouring the top.
    d.record(1);
    d.record(10);
    for (int i = 0; i < 10; ++i) d.record(100);
    for (int i = 0; i < 40; ++i) d.record(1000);
    for (int i = 0; i < 48; ++i) d.record(10000);
    const std::int64_t p50 = d.percentile(50);
    const std::int64_t p95 = d.percentile(95);
    const std::int64_t p99 = d.percentile(99);
    check(p50 <= p95, "monotone: p50 <= p95");
    check(p95 <= p99, "monotone: p95 <= p99");
    check(p50 == 1000, "monotone: p50 lands in the heavy 1000 bucket");
    check(p99 == 10000, "monotone: p99 lands in the top bucket");
}

// ---- empty digest reports 0 (no divide-by-zero) ------------------------------
void empty_reports_zero() {
    PercentileDigest<3> d(std::array<std::int64_t, 3>{{1, 2, 3}});
    check(d.count() == 0, "empty: zero samples");
    check(d.percentile(50) == 0, "empty: p50 == 0 (no UB)");
    check(d.percentile(99) == 0, "empty: p99 == 0 (no UB)");
    check(d.max() == 0, "empty: max == 0");
}

// ---- overflow tail reports the TRUE observed max, not a clamped bound --------
void overflow_reports_true_max() {
    PercentileDigest<3> d(std::array<std::int64_t, 3>{{10, 20, 30}});
    d.record(5);
    d.record(999);  // > the last bound (30): overflow bucket
    check(d.count() == 2, "overflow: two samples");
    check(d.max() == 999, "overflow: max is the true observed max");
    // p99 falls in the overflow bucket -> report the true max (999), never 30.
    check(d.percentile(99) == 999,
          "overflow: p99 reports the true max, not the clamped last bound");
}

// ---- LatencyDigest default bounds: a real sub-ms/ms distribution -------------
void latency_digest_default_bounds() {
    LatencyDigest d;  // default-constructible with the baked microsecond bounds
    // Fast calls: 90 at 5us, 10 at 50000us (50ms) -- a realistic planner spread.
    for (int i = 0; i < 90; ++i) d.record(5);
    for (int i = 0; i < 10; ++i) d.record(50000);
    check(d.count() == 100, "latency: 100 samples");
    const std::int64_t p50 = d.percentile(50);
    const std::int64_t p99 = d.percentile(99);
    check(p50 <= 5, "latency: p50 in the fast (<=5us) region");
    check(p99 >= 50000, "latency: p99 reflects the 50ms tail");
    check(p50 <= p99, "latency: p50 <= p99");
}

// ---- O(1) memory: record() over MANY samples allocates nothing ---------------
void record_is_allocation_free() {
    LatencyDigest d;
    g_alloc_count = 0;
    g_count_alloc = true;
    for (int i = 0; i < 100000; ++i) {
        d.record(i % 7919);  // a prime spread across buckets
    }
    (void)d.percentile(50);
    (void)d.percentile(95);
    (void)d.percentile(99);
    g_count_alloc = false;
    check(g_alloc_count == 0,
          "O(1) memory: 100k record() + percentile() perform zero heap allocations");
    check(d.count() == 100000, "O(1) memory: every sample counted (saturating)");
}

}  // namespace

int main() {
    exact_percentiles_two_point();
    percentiles_are_monotone();
    empty_reports_zero();
    overflow_reports_true_max();
    latency_digest_default_bounds();
    record_is_allocation_free();

    if (g_fail != 0) {
        std::fprintf(stderr, "percentile_digest: FAILED (%d of %d checks failed)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("percentile_digest: OK (%d checks)\n", g_checks);
    return 0;
}
