// R2-DEADLINE unit guard -- the injectable-clock Deadline service (A0 defect D2;
// recovery A4_A5_CORRECTNESS_RECOVERY.md 2.5 "Time is score" + 4.5 "Deadline
// service levels"). Framework-FREE: -I<atlas> only. No ../inc, no boost.
//
// The clock is INJECTED as a std::function<long long()> monotone tick source, so
// this suite is fully deterministic and never sleeps on a wall clock: the fake
// clock returns a tick the test sets by hand before each assertion. steady_clock
// is NEVER read inside any tested method -- only the injected clock is.
//
// It pins the D2 contract:
//   * ONE absolute deadline derived from a start tick + budget (ms); hard vs safe
//     deadline arithmetic (the safety margin sits between them);
//   * remaining()/expired() transitions read from the injected clock, remaining
//     never goes negative, and expired() is monotone;
//   * the safety margin trips (expired()) strictly BEFORE real expiry
//     (hard_expired()) -- a call is "over margin" while the hard deadline still has
//     room to publish/hand off the committed result;
//   * the phase-budget partition across the five ordered tiers is DETERMINISTIC
//     (integer arithmetic, identical across constructions) and MONOTONE
//     (cutoffs non-decreasing in tier priority order), with the last tier's cutoff
//     pinned exactly to the safe deadline;
//   * no tier's cutoff ever runs into the publication margin, so a completed lower
//     tier's result is always still publishable (no tier may invalidate a completed
//     lower tier);
//   * may_start(tier) forbids beginning any tier's work after exhaustion (past the
//     safe deadline) and squeezes the lower-priority tiers when an earlier tier
//     overran its window;
//   * construction validates ranges (fail loud on a bad budget/margin/clock/weights).
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include "runtime/deadline.h"

namespace {

using atlas::ClockFn;
using atlas::Deadline;
using atlas::PhaseWeights;
using atlas::Tier;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "deadline_service: FAIL: %s\n", what);
    }
}

// A deterministic, injectable clock: it returns whatever `tick` the test sets. No
// wall-clock read anywhere in this suite. The lambda captures `this`, so the owning
// FakeClock must outlive every Deadline built from it (all local to one test fn).
struct FakeClock {
    long long tick = 0;
    ClockFn fn() { return [this]() { return tick; }; }
};

// ------------------------------------------- one absolute deadline --------------

void construction_and_absolute_deadline() {
    FakeClock clk;
    // start=1000, budget=500, margin=50 -> hard=1500, safe=1450, usable=450.
    const Deadline d =
        Deadline::create(1000, 500, 50, clk.fn(), PhaseWeights::defaults());
    check(d.start_tick() == 1000, "start tick field");
    check(d.budget_ms() == 500, "budget field");
    check(d.safety_margin_ms() == 50, "safety margin field");
    check(d.hard_deadline_tick() == 1500, "hard deadline = start + budget");
    check(d.safe_deadline_tick() == 1450, "safe deadline = hard - margin");
    check(d.usable_ms() == 450, "usable = budget - margin");
}

// -------------------------------- remaining / expired transitions ---------------

void remaining_and_expired_transitions() {
    FakeClock clk;
    const Deadline d =
        Deadline::create(1000, 500, 50, clk.fn(), PhaseWeights::defaults());
    // safe=1450, hard=1500.

    clk.tick = 1000;
    check(d.remaining_ms() == 450, "remaining at start = usable");
    check(d.remaining_hard_ms() == 500, "remaining-to-hard at start = budget");
    check(!d.expired(), "not expired at start");
    check(!d.hard_expired(), "hard not expired at start");

    clk.tick = 1449;
    check(d.remaining_ms() == 1, "remaining one ms before safe deadline");
    check(!d.expired(), "not expired one ms before safe deadline");

    clk.tick = 1450;  // exactly the safe deadline
    check(d.remaining_ms() == 0, "remaining at safe deadline is zero");
    check(d.expired(), "expired at the safe deadline");
    check(!d.hard_expired(), "hard not expired at the safe deadline");

    clk.tick = 1500;  // exactly the hard deadline
    check(d.remaining_ms() == 0, "remaining stays zero past safe deadline");
    check(d.remaining_hard_ms() == 0, "remaining-to-hard zero at hard deadline");
    check(d.hard_expired(), "hard expired at the hard deadline");

    clk.tick = 9999;  // far past
    check(d.remaining_ms() == 0, "remaining never negative (safe)");
    check(d.remaining_hard_ms() == 0, "remaining never negative (hard)");

    // expired() is monotone: once true for some now, true for every later now.
    bool seen = false;
    for (long long t = 1400; t <= 1500; t += 5) {
        clk.tick = t;
        const bool e = d.expired();
        if (seen) check(e, "expired() is monotone non-decreasing");
        if (e) seen = true;
    }
    check(seen, "expired() eventually becomes true");
}

// ------------------------- safety margin trips before real expiry ---------------

void safety_margin_trips_before_real_expiry() {
    FakeClock clk;
    const Deadline d =
        Deadline::create(0, 1000, 100, clk.fn(), PhaseWeights::defaults());
    // safe=900, hard=1000. The [900,1000) window is over-margin but not truly over.

    clk.tick = 899;
    check(!d.expired() && !d.hard_expired(), "before margin: neither trips");

    clk.tick = 900;  // margin starts here
    check(d.expired(), "over margin: expired() trips at the safe deadline");
    check(!d.hard_expired(), "over margin: real expiry has NOT tripped yet");
    check(d.remaining_hard_ms() == 100, "over margin: the full margin remains to publish");

    // Every instant in the margin window is over-margin but publishable.
    bool window_ok = true;
    for (long long t = 900; t < 1000; ++t) {
        clk.tick = t;
        if (!(d.expired() && !d.hard_expired())) window_ok = false;
    }
    check(window_ok, "the whole margin window is over-margin yet still publishable");

    clk.tick = 1000;
    check(d.expired() && d.hard_expired(), "at the hard deadline both have tripped");
}

// -------------------- phase-budget partition: deterministic + monotone ----------

void phase_partition_deterministic_and_monotone() {
    FakeClock clk;
    // start=0, budget=1300, margin=100 -> usable=1200; weights {1,3,3,2,3} total 12
    // => one weight unit = 100ms. Cumulative cutoffs land on round numbers.
    const PhaseWeights w = PhaseWeights::of(1, 3, 3, 2, 3);
    const Deadline d = Deadline::create(0, 1300, 100, clk.fn(), w);
    check(d.safe_deadline_tick() == 1200, "partition fixture: safe deadline 1200");

    // Exact, deterministic integer partition of the usable 1200ms.
    check(d.tier_deadline_tick(Tier::Preserve) == 100, "cutoff Preserve = 100");
    check(d.tier_deadline_tick(Tier::RefreshHeads) == 400, "cutoff RefreshHeads = 400");
    check(d.tier_deadline_tick(Tier::ExtendHorizon) == 700, "cutoff ExtendHorizon = 700");
    check(d.tier_deadline_tick(Tier::Repair) == 900, "cutoff Repair = 900");
    check(d.tier_deadline_tick(Tier::Improve) == 1200, "cutoff Improve = safe deadline");

    // Monotone non-decreasing in tier priority order.
    long long prev = d.start_tick();
    bool monotone = true;
    const Tier order[] = {Tier::Preserve, Tier::RefreshHeads, Tier::ExtendHorizon,
                          Tier::Repair, Tier::Improve};
    for (Tier t : order) {
        const long long c = d.tier_deadline_tick(t);
        if (c < prev) monotone = false;
        prev = c;
    }
    check(monotone, "tier cutoffs are monotone non-decreasing");

    // The last tier's cutoff is pinned exactly to the safe deadline.
    check(d.tier_deadline_tick(Tier::Improve) == d.safe_deadline_tick(),
          "last tier cutoff == safe deadline (full usable budget partitioned)");

    // Per-tier slices sum to the usable budget.
    const long long sum = d.tier_slice_ms(Tier::Preserve) +
                          d.tier_slice_ms(Tier::RefreshHeads) +
                          d.tier_slice_ms(Tier::ExtendHorizon) +
                          d.tier_slice_ms(Tier::Repair) +
                          d.tier_slice_ms(Tier::Improve);
    check(sum == d.usable_ms(), "tier slices sum to the usable budget");
    check(d.tier_slice_ms(Tier::Preserve) == 100, "Preserve slice = 100");
    check(d.tier_slice_ms(Tier::RefreshHeads) == 300, "RefreshHeads slice = 300");

    // Deterministic: an identically-parameterized Deadline yields identical cutoffs.
    const Deadline d2 = Deadline::create(0, 1300, 100, clk.fn(), PhaseWeights::of(1, 3, 3, 2, 3));
    bool identical = true;
    for (Tier t : order) {
        if (d.tier_deadline_tick(t) != d2.tier_deadline_tick(t)) identical = false;
    }
    check(identical, "partition is deterministic across constructions");
}

// ------------------- no tier may invalidate a completed lower tier --------------

void no_tier_invalidates_completed_lower_tier() {
    FakeClock clk;
    const Deadline d =
        Deadline::create(0, 1300, 100, clk.fn(), PhaseWeights::of(1, 3, 3, 2, 3));
    // The structural guarantee: NO tier's cutoff runs into the publication margin.
    // safe < hard, and every tier cutoff <= safe, so the margin [safe, hard) is
    // always reserved -- a completed lower tier's result is always still publishable
    // no matter which higher tier ran. That is exactly "no tier may invalidate a
    // completed lower tier".
    const Tier order[] = {Tier::Preserve, Tier::RefreshHeads, Tier::ExtendHorizon,
                          Tier::Repair, Tier::Improve};
    check(d.safe_deadline_tick() < d.hard_deadline_tick(),
          "publication margin exists (safe < hard)");
    bool none_in_margin = true;
    for (Tier t : order) {
        if (d.tier_deadline_tick(t) > d.safe_deadline_tick()) none_in_margin = false;
    }
    check(none_in_margin, "no tier cutoff runs into the publication margin");
}

// ------------------ may_start gates + exhaustion + squeeze ----------------------

void may_start_gates_and_exhaustion() {
    FakeClock clk;
    const Deadline d =
        Deadline::create(0, 1300, 100, clk.fn(), PhaseWeights::of(1, 3, 3, 2, 3));
    // cutoffs: Preserve 100, RefreshHeads 400, ExtendHorizon 700, Repair 900,
    // Improve 1200 (== safe deadline).
    const Tier order[] = {Tier::Preserve, Tier::RefreshHeads, Tier::ExtendHorizon,
                          Tier::Repair, Tier::Improve};

    // At the very start every tier may begin.
    clk.tick = 0;
    bool all_start = true;
    for (Tier t : order)
        if (!d.may_start(t)) all_start = false;
    check(all_start, "at start every tier may begin");

    // Mid-run: earlier tiers whose window has passed are squeezed; later ones open.
    clk.tick = 800;  // past Preserve/RefreshHeads/ExtendHorizon cutoffs, before Repair.
    check(!d.may_start(Tier::Preserve), "squeeze: Preserve window passed");
    check(!d.may_start(Tier::RefreshHeads), "squeeze: RefreshHeads window passed");
    check(!d.may_start(Tier::ExtendHorizon), "squeeze: ExtendHorizon window passed");
    check(d.may_start(Tier::Repair), "squeeze: Repair still open at 800");
    check(d.may_start(Tier::Improve), "squeeze: Improve still open at 800");

    // Exactly at exhaustion (safe deadline): NO tier -- not even the mandatory
    // Preserve floor -- may begin. No work is permitted to start past exhaustion.
    clk.tick = 1200;
    bool none_start = false;
    for (Tier t : order)
        if (d.may_start(t)) none_start = true;
    check(!none_start, "may_start is false for every tier at exhaustion");

    clk.tick = 1201;
    bool none_after = false;
    for (Tier t : order)
        if (d.may_start(t)) none_after = true;
    check(!none_after, "may_start is false for every tier after the deadline");

    // Deep into the margin window (over-margin, before hard) may_start is still
    // false: real work may not begin, only publication of an already-committed tier.
    clk.tick = 1250;
    bool none_margin = false;
    for (Tier t : order)
        if (d.may_start(t)) none_margin = true;
    check(!none_margin, "no work may begin inside the publication margin");
}

// --------------------------------- construction validation ----------------------

void construction_validation() {
    FakeClock clk;
    bool threw;

    threw = false;
    try { Deadline::create(0, 0, 0, clk.fn(), PhaseWeights::defaults()); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "non-positive budget rejected");

    threw = false;
    try { Deadline::create(0, 100, -1, clk.fn(), PhaseWeights::defaults()); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "negative safety margin rejected");

    threw = false;
    // margin == budget leaves zero usable time -> rejected.
    try { Deadline::create(0, 100, 100, clk.fn(), PhaseWeights::defaults()); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "margin >= budget (zero usable) rejected");

    threw = false;
    try { Deadline::create(0, 1000, 100, ClockFn(), PhaseWeights::defaults()); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "empty (null) clock rejected");

    threw = false;
    try { Deadline::create(0, 1000, 100, clk.fn(), PhaseWeights::of(1, -3, 3, 2, 3)); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "negative tier weight rejected");

    threw = false;
    try { Deadline::create(0, 1000, 100, clk.fn(), PhaseWeights::of(0, 0, 0, 0, 0)); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "zero-sum tier weights rejected");
}

// ------------------------------- production clock is callable -------------------

void production_clock_is_callable() {
    // The production clock is a separate helper; the tested Deadline logic never
    // reads it. Assert it is a usable ClockFn (non-null) without sleeping.
    const ClockFn c = atlas::default_steady_clock();
    check(static_cast<bool>(c), "production steady clock is a usable ClockFn");
    const long long a = c();
    const long long b = c();
    check(b >= a, "production steady clock is monotone non-decreasing");
}

}  // namespace

int main() {
    construction_and_absolute_deadline();
    remaining_and_expired_transitions();
    safety_margin_trips_before_real_expiry();
    phase_partition_deterministic_and_monotone();
    no_tier_invalidates_completed_lower_tier();
    may_start_gates_and_exhaustion();
    construction_validation();
    production_clock_is_callable();

    if (g_fail != 0) {
        std::fprintf(stderr, "deadline_service: FAILED (%d of %d checks failed)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("deadline_service: OK (%d checks)\n", g_checks);
    return 0;
}
