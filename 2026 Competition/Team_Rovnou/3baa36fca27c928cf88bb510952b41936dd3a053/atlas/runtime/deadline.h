#pragma once
// atlas/runtime/deadline.h -- shared wall-clock budgets for the planning call and
// the executor calls (OFFLINE_RUNTIME 6; A0 section 3-B0/C1). Framework-FREE:
// standard library only, no ../inc, no boost.
//
// The controller's scheduler and planner are called sequentially by the
// framework with the SAME nominal time_limit. Atlas treats
// `plan_start + time_limit` as ONE shared hard deadline: unused scheduler time
// flows to the planner, and scheduler overuse cannot make the planner believe it
// still owns the full nominal limit. That property is not a policy inside the
// budget; it falls out of computing every phase's remaining time against the one
// shared deadline from an injected `now`.
//
// The clock is INJECTED: every budget method takes an explicit `now` time point,
// so tests are deterministic and never sleep. Production callers pass
// steady_now(). No budget ever reads a wall clock on its own.
//
// Alongside CallBudget/ExecutorCallBudget (which take an explicit `now` per call)
// this header also provides the D2 `Deadline` service (recovery 2.5/4.5). It owns
// an INJECTED monotone clock (a std::function<long long()> tick source) so the
// service reads time itself while staying deterministic under test, and it
// partitions the ONE usable budget across the five ordered return tiers of 4.5.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <functional>
#include <stdexcept>
#include <utility>

namespace atlas {

using AtlasClock = std::chrono::steady_clock;
using AtlasTimePoint = AtlasClock::time_point;
using AtlasDuration = std::chrono::milliseconds;

// The single production clock read. Tests inject explicit time points instead.
inline AtlasTimePoint steady_now() { return AtlasClock::now(); }

// A remaining time is never negative: an overrun reports zero, not a rollover.
inline AtlasDuration clamp_nonnegative(AtlasClock::duration d) {
    const auto as_ms = std::chrono::duration_cast<AtlasDuration>(d);
    return as_ms.count() < 0 ? AtlasDuration(0) : as_ms;
}

// One shared planning-call budget spanning scheduler then planner (6.1).
//
// All fields are const after construction. Construction goes through create(),
// which validates ranges with checked comparisons and throws std::invalid_argument
// on an inconsistent specification; the private constructor then trusts the
// already-validated values so the const members can be established in one shot.
class CallBudget {
public:
    static CallBudget create(AtlasTimePoint plan_start, AtlasDuration time_limit,
                             AtlasDuration safety_reserve,
                             AtlasDuration scheduler_soft_slice,
                             AtlasDuration mandatory_seed_slice,
                             AtlasDuration optional_refine_slice) {
        if (time_limit.count() <= 0) {
            throw std::invalid_argument("CallBudget: time_limit must be > 0");
        }
        if (safety_reserve.count() < 0 || safety_reserve > time_limit) {
            throw std::invalid_argument("CallBudget: safety_reserve out of [0, time_limit]");
        }
        const AtlasDuration usable = time_limit - safety_reserve;
        for (const AtlasDuration slice :
             {scheduler_soft_slice, mandatory_seed_slice, optional_refine_slice}) {
            if (slice.count() < 0 || slice > usable) {
                throw std::invalid_argument("CallBudget: a slice is negative or exceeds usable time");
            }
        }
        if (scheduler_soft_slice + mandatory_seed_slice > usable) {
            throw std::invalid_argument(
                "CallBudget: scheduler_soft + mandatory_seed exceeds usable time");
        }
        return CallBudget(plan_start, time_limit, safety_reserve, scheduler_soft_slice,
                          mandatory_seed_slice, optional_refine_slice);
    }

    // Raw fields.
    AtlasTimePoint plan_start() const { return plan_start_; }
    AtlasDuration time_limit() const { return time_limit_; }
    AtlasDuration safety_reserve() const { return safety_reserve_; }
    AtlasDuration scheduler_soft_slice() const { return scheduler_soft_slice_; }
    AtlasDuration mandatory_seed_slice() const { return mandatory_seed_slice_; }
    AtlasDuration optional_refine_slice() const { return optional_refine_slice_; }

    // The single hard deadline the framework imposes on the whole call.
    AtlasTimePoint hard_deadline() const { return plan_start_ + time_limit_; }
    // Real work must finish here; the reserve is kept for return/conversion.
    AtlasTimePoint safe_deadline() const { return hard_deadline() - safety_reserve_; }

    // When the scheduler SHOULD hand off. It is soft: overrunning it eats into the
    // shared remaining time rather than granting the planner a fresh limit.
    AtlasTimePoint scheduler_soft_deadline() const { return plan_start_ + scheduler_soft_slice_; }
    // The nominal point a valid seed must exist by, had the scheduler been on
    // time. Clamped so it never sits past the safe deadline.
    AtlasTimePoint seed_deadline() const {
        return std::min(safe_deadline(), scheduler_soft_deadline() + mandatory_seed_slice_);
    }
    // Optional refinement runs up to the safe deadline.
    AtlasTimePoint refine_deadline() const { return safe_deadline(); }

    // Time left against the ONE shared deadline, read from an injected `now`.
    // Whatever the scheduler consumed has already advanced `now`, so the planner
    // reads exactly the residue -- flow-through and overrun both fall out here.
    AtlasDuration remaining(AtlasTimePoint now) const {
        return clamp_nonnegative(safe_deadline() - now);
    }
    bool expired(AtlasTimePoint now) const { return now >= safe_deadline(); }

private:
    CallBudget(AtlasTimePoint plan_start, AtlasDuration time_limit, AtlasDuration safety_reserve,
               AtlasDuration scheduler_soft_slice, AtlasDuration mandatory_seed_slice,
               AtlasDuration optional_refine_slice)
        : plan_start_(plan_start),
          time_limit_(time_limit),
          safety_reserve_(safety_reserve),
          scheduler_soft_slice_(scheduler_soft_slice),
          mandatory_seed_slice_(mandatory_seed_slice),
          optional_refine_slice_(optional_refine_slice) {}

    const AtlasTimePoint plan_start_;
    const AtlasDuration time_limit_;
    const AtlasDuration safety_reserve_;
    const AtlasDuration scheduler_soft_slice_;
    const AtlasDuration mandatory_seed_slice_;
    const AtlasDuration optional_refine_slice_;
};

// A simpler, independent budget for one executor call (6.2). process_new_plan and
// next_command each construct their OWN instance with their own start and limit;
// they are not slices of one another. Each reserves a conversion/return margin.
// (next_command additionally keeps a preallocated all-STOP result; that lives in
// the executor, not here.)
class ExecutorCallBudget {
public:
    static ExecutorCallBudget create(AtlasTimePoint call_start, AtlasDuration limit,
                                     AtlasDuration return_margin) {
        if (limit.count() <= 0) {
            throw std::invalid_argument("ExecutorCallBudget: limit must be > 0");
        }
        if (return_margin.count() < 0 || return_margin > limit) {
            throw std::invalid_argument("ExecutorCallBudget: return_margin out of [0, limit]");
        }
        return ExecutorCallBudget(call_start, limit, return_margin);
    }

    AtlasTimePoint call_start() const { return call_start_; }
    AtlasDuration limit() const { return limit_; }
    AtlasDuration return_margin() const { return return_margin_; }

    AtlasTimePoint hard_deadline() const { return call_start_ + limit_; }
    AtlasTimePoint safe_deadline() const { return hard_deadline() - return_margin_; }
    AtlasDuration remaining(AtlasTimePoint now) const {
        return clamp_nonnegative(safe_deadline() - now);
    }
    bool expired(AtlasTimePoint now) const { return now >= safe_deadline(); }

private:
    ExecutorCallBudget(AtlasTimePoint call_start, AtlasDuration limit, AtlasDuration return_margin)
        : call_start_(call_start), limit_(limit), return_margin_(return_margin) {}

    const AtlasTimePoint call_start_;
    const AtlasDuration limit_;
    const AtlasDuration return_margin_;
};

// =============================================================================
// D2 Deadline service (recovery 2.5 "Time is score", 4.5 "Deadline service
// levels"). One absolute deadline, an injected monotone clock, and a
// deterministic phase-budget partition across the five ordered return tiers.
// =============================================================================

// A monotone tick source in MILLISECONDS. INJECTED into the Deadline so the tested
// logic never reads a wall clock on its own: production wraps steady_clock via
// default_steady_clock(); a test passes a lambda over a counter it advances by
// hand. Returning a plain tick count (not a chrono time_point) keeps the injection
// a trivial std::function the test fully controls.
using ClockFn = std::function<long long()>;

// The five ordered return tiers of 4.5, in PRIORITY order. The enum's integer
// value is BOTH its execution order and its index into the phase plan: Tier0
// (Preserve) is the mandatory floor and runs first; Tier4 (Improve) is the
// optional improvement search and runs last within whatever time remains.
enum class Tier : int {
    Preserve = 0,       // Tier0: preserve the last reconciled safe spatial suffix
    RefreshHeads = 1,   // Tier1: refresh route heads for invalid/empty suffixes
    ExtendHorizon = 2,  // Tier2: extend rolling horizons + temporal dependencies
    Repair = 3,         // Tier3: repair conflicted components
    Improve = 4,        // Tier4: optional improvement search
};
inline constexpr int kTierCount = 5;

// The production clock: steady_clock in whole milliseconds since its epoch. It is
// referenced ONLY by production callers via default_steady_clock(); no tested
// Deadline method ever names it, so the arithmetic stays deterministic under test.
inline long long steady_clock_millis() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               AtlasClock::now().time_since_epoch())
        .count();
}
inline ClockFn default_steady_clock() { return ClockFn(&steady_clock_millis); }

// Deterministic integer weights partitioning the USABLE budget across the tiers.
// Integer arithmetic only -- NO floating point -- so the partition is bit-exact
// and reproducible run to run. Weights are RELATIVE (a shape, not absolute times);
// Deadline pins the last tier's cumulative cutoff to the full usable budget so the
// safe deadline is hit exactly regardless of rounding. Const array => immutable
// after construction (copy-constructible for publication, not assignable).
class PhaseWeights {
public:
    // A balanced default shape: the mandatory Preserve floor is cheap; the useful
    // RefreshHeads/ExtendHorizon work gets the bulk; Repair a slice; Improve the
    // remaining tail. Callers may override per node.
    // The array type is spelled out because GCC 11 (the evaluation toolchain)
    // rejects PhaseWeights({{...}}) as ambiguous against the copy constructor.
    static PhaseWeights defaults() {
        return PhaseWeights(std::array<long long, kTierCount>{{1, 3, 3, 2, 3}});
    }
    static PhaseWeights of(long long preserve, long long refresh_heads,
                           long long extend_horizon, long long repair,
                           long long improve) {
        return PhaseWeights(std::array<long long, kTierCount>{
            {preserve, refresh_heads, extend_horizon, repair, improve}});
    }

    long long weight(Tier t) const { return w_[index(t)]; }
    // Sum of the weights of tiers 0..t inclusive (the cumulative share up to `t`).
    long long cumulative(Tier t) const {
        long long c = 0;
        for (int i = 0; i <= static_cast<int>(t); ++i) c += w_[static_cast<std::size_t>(i)];
        return c;
    }
    long long total() const {
        long long s = 0;
        for (long long w : w_) s += w;
        return s;
    }
    bool any_negative() const {
        for (long long w : w_)
            if (w < 0) return true;
        return false;
    }

private:
    static std::size_t index(Tier t) { return static_cast<std::size_t>(static_cast<int>(t)); }
    explicit PhaseWeights(std::array<long long, kTierCount> w) : w_(w) {}
    const std::array<long long, kTierCount> w_;
};

// One planning invocation's absolute deadline plus its deterministic tier
// partition. All fields are const after construction; create() validates and the
// private constructor trusts the validated values. Copy-constructible (the clock
// is a std::function) so it can be passed by value; not assignable.
//
// Time model (all ticks are milliseconds from the injected clock):
//   hard_deadline = start + budget            -- the framework's true limit
//   safe_deadline = hard_deadline - margin    -- real WORK must finish here; the
//                                                 margin [safe, hard) is reserved
//                                                 for publication / framework handoff
//   usable        = budget - margin           -- the span partitioned across tiers
//
// The phase partition derives every tier cutoff from the ONE safe deadline (NOT an
// independent per-tier stopwatch): cutoff(t) = start + usable * cumulative(t)/total,
// with the last tier pinned to start + usable. Cutoffs are therefore monotone in
// tier order and never exceed the safe deadline, so no tier can run into the
// publication margin -- a completed lower tier's result is always still
// publishable ("no tier may invalidate a completed lower tier").
class Deadline {
public:
    static Deadline create(long long start_tick, long long budget_ms,
                           long long safety_margin_ms, ClockFn clock,
                           PhaseWeights weights = PhaseWeights::defaults()) {
        if (budget_ms <= 0) {
            throw std::invalid_argument("Deadline: budget_ms must be > 0");
        }
        // margin must leave a strictly positive usable budget to partition.
        if (safety_margin_ms < 0 || safety_margin_ms >= budget_ms) {
            throw std::invalid_argument("Deadline: safety_margin_ms out of [0, budget_ms)");
        }
        if (!clock) {
            throw std::invalid_argument("Deadline: clock must be a callable ClockFn");
        }
        if (weights.any_negative()) {
            throw std::invalid_argument("Deadline: a tier weight is negative");
        }
        if (weights.total() <= 0) {
            throw std::invalid_argument("Deadline: tier weights must sum to > 0");
        }
        return Deadline(start_tick, budget_ms, safety_margin_ms, std::move(clock), weights);
    }

    // A Deadline that never expires: a huge budget with a clock pinned at the start,
    // so remaining_ms() is always positive and may_start()/expired() never trip. Used
    // where no wall-clock bound applies -- unit tests and any caller with no budget.
    static Deadline unlimited() {
        constexpr long long kHuge = 1LL << 50;  // ~3.5e4 years in ms; never reached
        return create(0, kHuge, 0, ClockFn([] { return 0LL; }));
    }

    // Raw fields.
    long long start_tick() const { return start_; }
    long long budget_ms() const { return budget_; }
    long long safety_margin_ms() const { return margin_; }
    long long usable_ms() const { return budget_ - margin_; }

    // The single hard deadline the framework imposes, and the safe deadline real
    // work must finish by (the margin between them covers publication/handoff).
    long long hard_deadline_tick() const { return start_ + budget_; }
    long long safe_deadline_tick() const { return hard_deadline_tick() - margin_; }

    // Injected-clock reads. remaining_ms is the WORK budget (against the safe
    // deadline); remaining_hard_ms is the total (against the hard deadline). Both
    // clamp to zero -- an overrun reports zero, never a negative rollover.
    long long now() const { return clock_(); }
    // The INJECTED clock itself, so a component that must poll a deadline from INSIDE its own inner
    // loop can do so without reaching for a wall clock (which is a flake generator in a test) and
    // without the caller having to thread a time through every call.
    ClockFn clock() const { return clock_; }
    long long remaining_ms() const { return nonneg(safe_deadline_tick() - clock_()); }
    long long remaining_hard_ms() const { return nonneg(hard_deadline_tick() - clock_()); }

    // Over the safety margin: real work must stop, but the hard deadline has NOT
    // yet passed, so the committed result can still be published within the margin.
    bool expired() const { return clock_() >= safe_deadline_tick(); }
    bool hard_expired() const { return clock_() >= hard_deadline_tick(); }

    // Cumulative cutoff tick for `tier`: the point by which this tier should hand
    // off to the next. Derived from the ONE safe deadline via an integer partition
    // of the usable budget -- monotone in tier order; the last tier is pinned
    // exactly to the safe deadline so the whole usable budget is accounted for.
    long long tier_deadline_tick(Tier tier) const {
        const long long usable = usable_ms();       // > 0 by construction
        if (static_cast<int>(tier) == kTierCount - 1) {
            return start_ + usable;                 // pin the last tier to safe deadline
        }
        const long long span = (usable * weights_.cumulative(tier)) / weights_.total();
        return start_ + span;
    }

    // This tier's own slice width = its cutoff minus the previous tier's cutoff
    // (Tier0's previous boundary is the start). Non-negative; the slices sum to the
    // usable budget.
    long long tier_slice_ms(Tier tier) const {
        const long long lo =
            (static_cast<int>(tier) == 0)
                ? start_
                : tier_deadline_tick(static_cast<Tier>(static_cast<int>(tier) - 1));
        return nonneg(tier_deadline_tick(tier) - lo);
    }

    // Remaining time inside this tier's window, read from the injected clock.
    long long remaining_for_tier(Tier tier) const {
        return nonneg(tier_deadline_tick(tier) - clock_());
    }

    // The 4.5 gate: check the deadline BEFORE beginning a tier's work unit. A tier
    // may start only while the clock is still before that tier's cumulative cutoff.
    // If an earlier tier overran and consumed this tier's window the clock is
    // already past the cutoff, so the tier is skipped -- the OVERRUN squeezes the
    // lower-priority tier, never the deadline. Because every cutoff is <= the safe
    // deadline, once the clock reaches exhaustion (the safe deadline) may_start is
    // false for EVERY tier, and no work can begin inside the publication margin.
    bool may_start(Tier tier) const { return clock_() < tier_deadline_tick(tier); }

private:
    Deadline(long long start_tick, long long budget_ms, long long safety_margin_ms,
             ClockFn clock, PhaseWeights weights)
        : start_(start_tick),
          budget_(budget_ms),
          margin_(safety_margin_ms),
          clock_(std::move(clock)),
          weights_(weights) {}

    static long long nonneg(long long v) { return v < 0 ? 0 : v; }

    const long long start_;
    const long long budget_;
    const long long margin_;
    const ClockFn clock_;
    const PhaseWeights weights_;
};

}  // namespace atlas
