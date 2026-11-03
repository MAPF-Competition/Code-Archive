#pragma once
// C2 telemetry core -- numeric machinery (A0 section 6 "C2"; IMPLEMENTATION_PLAN
// section 8; OFFLINE_RUNTIME sections 10.1-10.4). Framework-FREE: C++ stdlib and
// other atlas/ headers only.
//
// This header owns the COUNTING primitives:
//   * overflow-guarded 64-bit accumulation (checked throws, saturating clamps) --
//     a wrapped conservation counter would read as a violation or spurious
//     conservation, so overflow is caught, never silently wrapped;
//   * strong UNIT types (VisitCount vs RobotTicks) that have NO cross-unit
//     comparison operator, because one spatial visit needs d successful ticks and
//     a monotone inequality across the two units is meaningless -- this project
//     once shipped a gate counter that compared the wrong boundary and moved
//     opposite the result;
//   * the fixed CounterKey vocabulary and worker-local Shards with a
//     DETERMINISTIC, fixed-key-order reduction;
//   * fixed-bucket histograms with fixed storage (no unbounded growth).
//
// The conservation LEDGERS that use these units live in telemetry/schema.h.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace atlas::telemetry {

// ------------------------------------------- overflow-guarded accumulation -----

// Thrown when a counter add would leave the signed 64-bit range. Overflow is a
// telemetry defect (a miscounted stream), not a value to wrap around.
struct CounterOverflow : std::overflow_error {
    CounterOverflow() : std::overflow_error("atlas telemetry: counter overflow") {}
};

// cur + delta with a hard overflow guard. Counters only ever count up, so a
// negative delta is a caller logic error and is rejected, not silently allowed.
inline std::int64_t checked_add(std::int64_t cur, std::int64_t delta) {
    if (delta < 0) {
        throw std::invalid_argument("atlas telemetry: negative counter delta");
    }
    if (cur > INT64_MAX - delta) {
        throw CounterOverflow();
    }
    return cur + delta;
}

// The other 'not wrapped' answer: clamp at INT64_MAX. Used by the deterministic
// shard reduction, where two legitimately large shards must merge to the max
// rather than abort a whole-episode aggregation mid-merge.
inline std::int64_t saturating_add(std::int64_t cur, std::int64_t delta) {
    if (delta <= 0) return cur;
    if (cur > INT64_MAX - delta) return INT64_MAX;
    return cur + delta;
}

// A single named 64-bit counter with a checked increment.
class Counter64 {
public:
    Counter64() : value_(0) {}
    explicit Counter64(std::int64_t initial) : value_(initial) {}
    std::int64_t value() const { return value_; }
    // Increment with an overflow guard; throws CounterOverflow rather than wrap.
    void add(std::int64_t delta) { value_ = checked_add(value_, delta); }

private:
    std::int64_t value_;
};

// --------------------------------------------------------- strong unit types ---

// Two DIFFERENT physical units. A monotone inequality between them is a category
// error: `Quantity<A>` and `Quantity<B>` share no comparison operator, so
// `visits >= ticks` does not compile. Same-unit comparisons are provided.
template <class Tag>
class Quantity {
public:
    constexpr Quantity() : raw_(0) {}
    explicit constexpr Quantity(std::int64_t v) : raw_(v) {}
    constexpr std::int64_t raw() const { return raw_; }

    // Same-unit comparisons ONLY. There is deliberately no template that would
    // let a different Tag participate.
    friend constexpr bool operator==(Quantity a, Quantity b) { return a.raw_ == b.raw_; }
    friend constexpr bool operator!=(Quantity a, Quantity b) { return a.raw_ != b.raw_; }
    friend constexpr bool operator<(Quantity a, Quantity b) { return a.raw_ < b.raw_; }
    friend constexpr bool operator>(Quantity a, Quantity b) { return a.raw_ > b.raw_; }
    friend constexpr bool operator<=(Quantity a, Quantity b) { return a.raw_ <= b.raw_; }
    friend constexpr bool operator>=(Quantity a, Quantity b) { return a.raw_ >= b.raw_; }

private:
    std::int64_t raw_;
};

// The two distinct unit tags. VisitTag counts spatial route VISITS; TickTag
// counts execution ROBOT-TICKS. They are never interchangeable.
struct VisitTag {};
struct TickTag {};
using VisitCount = Quantity<VisitTag>;
using RobotTicks = Quantity<TickTag>;

// --------------------------------------------------- fixed counter vocabulary --

// The complete, FIXED set of aggregate counters (OFFLINE_RUNTIME section 10.3
// outcome + both conservation ledgers, plus the two explicit cohort attribution
// counters from A0 section 7.1). A fixed enum backs a fixed-size array: shard
// storage cannot grow unboundedly and reduction iterates a fixed key order.
enum class CounterKey : std::size_t {
    // outcome ledger
    tasks_completed = 0,
    errands_completed,
    productive_action_ticks,
    delay_blocked_ticks,
    empty_queue_ticks,
    order_blocked_ticks,
    certificate_blocked_ticks,
    protected_forced_wait_ticks,
    planner_overtime_ticks,
    executor_overtime_ticks,
    // spatial-visit cohort ledger
    route_visits_generated,
    candidate_visits_selected,
    plan_visits_adopted,
    new_visits_staged,
    residual_visits_restaged,
    trimmed_visits,
    staged_cohort_visits_completed,
    // execution robot-tick ledger
    staged_front_robot_ticks,
    candidate_go_robot_ticks,
    certified_go_robot_ticks,
    observed_progress_robot_ticks,
    known_delay_override_ticks,
    new_delay_override_ticks,
    unexplained_model_mismatch_ticks,
    // sentinel -- not a real counter, only the array size
    _count
};

inline constexpr std::size_t kCounterKeyCount = static_cast<std::size_t>(CounterKey::_count);

// Stable presentation/serialization name for a counter key. inline so a unit
// test (which links a single translation unit) is self-contained; telemetry/
// counters.cpp re-includes this header for the standalone library archive.
inline const char* counter_key_name(CounterKey key) {
    switch (key) {
        case CounterKey::tasks_completed: return "tasks_completed";
        case CounterKey::errands_completed: return "errands_completed";
        case CounterKey::productive_action_ticks: return "productive_action_ticks";
        case CounterKey::delay_blocked_ticks: return "delay_blocked_ticks";
        case CounterKey::empty_queue_ticks: return "empty_queue_ticks";
        case CounterKey::order_blocked_ticks: return "order_blocked_ticks";
        case CounterKey::certificate_blocked_ticks: return "certificate_blocked_ticks";
        case CounterKey::protected_forced_wait_ticks: return "protected_forced_wait_ticks";
        case CounterKey::planner_overtime_ticks: return "planner_overtime_ticks";
        case CounterKey::executor_overtime_ticks: return "executor_overtime_ticks";
        case CounterKey::route_visits_generated: return "route_visits_generated";
        case CounterKey::candidate_visits_selected: return "candidate_visits_selected";
        case CounterKey::plan_visits_adopted: return "plan_visits_adopted";
        case CounterKey::new_visits_staged: return "new_visits_staged";
        case CounterKey::residual_visits_restaged: return "residual_visits_restaged";
        case CounterKey::trimmed_visits: return "trimmed_visits";
        case CounterKey::staged_cohort_visits_completed: return "staged_cohort_visits_completed";
        case CounterKey::staged_front_robot_ticks: return "staged_front_robot_ticks";
        case CounterKey::candidate_go_robot_ticks: return "candidate_go_robot_ticks";
        case CounterKey::certified_go_robot_ticks: return "certified_go_robot_ticks";
        case CounterKey::observed_progress_robot_ticks: return "observed_progress_robot_ticks";
        case CounterKey::known_delay_override_ticks: return "known_delay_override_ticks";
        case CounterKey::new_delay_override_ticks: return "new_delay_override_ticks";
        case CounterKey::unexplained_model_mismatch_ticks: return "unexplained_model_mismatch_ticks";
        case CounterKey::_count: break;  // not a real counter
    }
    return "?";
}

using CounterArray = std::array<std::int64_t, kCounterKeyCount>;

// A worker-local shard: a fixed-size bag of counters. Workers bump their own
// shard with no shared state; the shards are reduced once at a phase boundary.
class Shard {
public:
    Shard() { values_.fill(0); }

    // Add to one key with an overflow guard. Worker-local, so no locking.
    void bump(CounterKey key, std::int64_t delta) {
        std::int64_t& slot = values_[static_cast<std::size_t>(key)];
        slot = checked_add(slot, delta);
    }
    std::int64_t get(CounterKey key) const {
        return values_[static_cast<std::size_t>(key)];
    }
    const CounterArray& values() const { return values_; }

private:
    CounterArray values_;
};

// Deterministic reduction: sum every shard key-by-key with saturating addition.
// Summation order over shards does not change the result, and the returned array
// is indexed by the fixed CounterKey order, so serialize() is byte-identical
// regardless of the shards' arrival order.
inline CounterArray reduce(const std::vector<Shard>& shards) {
    CounterArray out;
    out.fill(0);
    // Fixed key order (outer loop) over shards (inner loop): a saturating sum
    // that does not depend on the shards' arrival order.
    for (std::size_t k = 0; k < kCounterKeyCount; ++k) {
        for (const Shard& shard : shards) {
            out[k] = saturating_add(out[k], shard.values()[k]);
        }
    }
    return out;
}

// Canonical, fixed-key-order serialization of a reduced counter array. This is
// what the determinism test compares byte-for-byte.
inline std::string serialize(const CounterArray& reduced) {
    std::string out;
    for (std::size_t k = 0; k < kCounterKeyCount; ++k) {
        out += counter_key_name(static_cast<CounterKey>(k));
        out += '=';
        out += std::to_string(reduced[k]);
        out += '\n';
    }
    return out;
}

// --------------------------------------------------------- fixed histogram -----

// A fixed-bucket histogram. Bucket boundaries are supplied once at construction;
// storage is exactly N+1 counts (N boundaries plus an overflow bucket) and never
// grows. Bucket i counts values in [bounds[i-1], bounds[i]); the last bucket is
// the >= bounds[N-1] overflow tail. Counts saturate rather than wrap.
template <std::size_t N>
class FixedHistogram {
public:
    explicit FixedHistogram(const std::array<std::int64_t, N>& ascending_bounds)
        : bounds_(ascending_bounds) {
        counts_.fill(0);
    }

    void add(std::int64_t value) {
        // upper_bound over fixed storage: the first boundary strictly greater
        // than value is the bucket index (N means the overflow tail).
        const std::size_t bucket = static_cast<std::size_t>(
            std::upper_bound(bounds_.begin(), bounds_.end(), value) - bounds_.begin());
        counts_[bucket] = saturating_add(counts_[bucket], 1);
    }

    std::int64_t count(std::size_t bucket) const { return counts_.at(bucket); }
    std::int64_t total() const {
        std::int64_t t = 0;
        for (std::int64_t c : counts_) t = saturating_add(t, c);
        return t;
    }
    static constexpr std::size_t bucket_count() { return N + 1; }

private:
    std::array<std::int64_t, N> bounds_;
    std::array<std::int64_t, N + 1> counts_;
};

}  // namespace atlas::telemetry
