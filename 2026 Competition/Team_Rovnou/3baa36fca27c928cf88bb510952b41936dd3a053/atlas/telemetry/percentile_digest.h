#pragma once
// C2 telemetry -- a bounded, O(1)-MEMORY streaming percentile digest (recovery
// §6.1 "wall-clock latency", §7-R6 deliverable 2: planner + executor p50/p95/p99).
// Framework-FREE: C++ standard library + atlas headers only.
//
// WHY this type exists. R6 must report planner (controller_plan) and executor
// (controller_next_command) per-call wall-time percentiles. A per-call vector of
// samples would grow without bound over a long run (the exact anti-pattern §7-R6
// forbids: "no unbounded vector"). Instead this digest is a FIXED-BUCKET histogram
// with fixed storage: record() is O(1) time and allocates nothing, and the whole
// object is a fixed-size value regardless of how many samples arrive.
//
// PERCENTILE SEMANTICS. Bucket i (0 <= i < N) counts samples with
// bounds[i-1] < value <= bounds[i]; the overflow bucket N counts value > bounds[N-1]
// and also tracks the true observed maximum. percentile(p) returns the bound of the
// bucket that holds the p-th ordered sample -- the smallest bucket upper-bound that
// is >= the p-th sample. This is a CONSERVATIVE (never-under-reporting) percentile:
// the true p-th sample is <= the returned bound, and for the overflow tail the true
// observed max is returned rather than a clamped last bound (never a wrapped lie).
//
// Counts saturate at INT64_MAX rather than wrap, mirroring FixedHistogram: a wrapped
// count would corrupt every downstream percentile.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#include "telemetry/counters.h"  // saturating_add

namespace atlas::telemetry {

// A fixed-bucket streaming percentile digest. N ascending bounds => N+1 buckets
// (N "<= bounds[i]" buckets plus one ">bounds[N-1]" overflow tail). O(1) memory:
// exactly N bounds + (N+1) counts + two scalars, no dynamic storage ever.
template <std::size_t N>
class PercentileDigest {
public:
    explicit PercentileDigest(const std::array<std::int64_t, N>& ascending_bounds)
        : bounds_(ascending_bounds) {
        counts_.fill(0);
    }

    // Record one sample. O(log N) over FIXED storage (a binary search on the
    // bounds), zero heap allocation. lower_bound gives the first bound >= value, so
    // a value exactly equal to a bound lands in that bound's bucket.
    void record(std::int64_t value) {
        const std::size_t bucket = static_cast<std::size_t>(
            std::lower_bound(bounds_.begin(), bounds_.end(), value) - bounds_.begin());
        counts_[bucket] = saturating_add(counts_[bucket], 1);
        total_ = saturating_add(total_, 1);
        if (value > max_) max_ = value;
    }

    std::int64_t count() const { return total_; }
    std::int64_t max() const { return total_ > 0 ? max_ : 0; }

    // The p-th percentile (p clamped to [0, 100]). Returns 0 for an empty digest
    // (no divide-by-zero). The threshold is the ceil of p% of the total, so p100 is
    // the top non-empty bucket and p0 is the first non-empty bucket. A percentile
    // that lands in the overflow tail returns the true observed max, never bounds_[N-1].
    std::int64_t percentile(int pct) const {
        if (total_ <= 0) return 0;
        if (pct < 0) pct = 0;
        if (pct > 100) pct = 100;
        // ceil(pct * total / 100), at least 1.
        std::int64_t threshold = (static_cast<std::int64_t>(pct) * total_ + 99) / 100;
        if (threshold < 1) threshold = 1;
        std::int64_t cum = 0;
        for (std::size_t i = 0; i < N; ++i) {
            cum += counts_[i];
            if (cum >= threshold) return bounds_[i];
        }
        // The overflow tail holds the p-th sample: report the true observed max.
        return max_;
    }

private:
    std::array<std::int64_t, N> bounds_;
    std::array<std::int64_t, N + 1> counts_;
    std::int64_t total_ = 0;
    std::int64_t max_ = 0;
};

// The default latency bucket bounds, in MICROSECONDS: fine resolution across the
// sub-microsecond..1-second range that spans a fast executor tick and a slow
// planner window. A 1-2-5 decade ladder keeps every bucket a small multiple of its
// neighbour so a reported percentile is never off by more than ~2.5x from the true
// value. Fixed at 19 bounds => 20 buckets (the last is the >1s overflow tail).
inline constexpr std::size_t kLatencyBucketCount = 19;
inline std::array<std::int64_t, kLatencyBucketCount> latency_bucket_bounds() {
    return std::array<std::int64_t, kLatencyBucketCount>{
        {1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000, 50000,
         100000, 200000, 500000, 1000000}};
}

// A default-constructible latency digest with the microsecond bounds baked in, so
// a caller (the bridge BridgeState) can hold one by value with no constructor
// argument. Delegates every operation to the fixed-bucket PercentileDigest.
class LatencyDigest {
public:
    LatencyDigest() : digest_(latency_bucket_bounds()) {}
    void record(std::int64_t micros) { digest_.record(micros); }
    std::int64_t count() const { return digest_.count(); }
    std::int64_t max() const { return digest_.max(); }
    std::int64_t percentile(int pct) const { return digest_.percentile(pct); }

private:
    PercentileDigest<kLatencyBucketCount> digest_;
};

}  // namespace atlas::telemetry
