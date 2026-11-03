// C1 unit guard -- shared wall-clock budgets (A0 section 6 "C1";
// OFFLINE_RUNTIME 6.1/6.2). Framework-FREE: -I<atlas> only.
//
// The clock is injected as explicit time points -- every `now` handed to a
// budget is a value the test constructs, so the suite is fully deterministic and
// never sleeps on a wall clock. The base time point is a default-constructed
// steady_clock::time_point; only durations are added to it.
//
// It pins:
//   * slice arithmetic from ONE shared hard deadline (safety reserve, scheduler
//     soft slice, mandatory seed slice, optional refinement slice);
//   * the flow-through invariant: unused scheduler time increases the planner's
//     remaining budget, and scheduler OVERRUN strictly decreases it -- the
//     planner can never believe it still owns the full nominal limit;
//   * remaining() never goes negative and expired() is monotone;
//   * process_new_plan and next_command are independent budgets, each reserving
//     a conversion/return margin;
//   * construction validates ranges (checked arithmetic, fail loud).
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include "runtime/deadline.h"

namespace {

using atlas::AtlasDuration;
using atlas::AtlasTimePoint;
using atlas::CallBudget;
using atlas::ExecutorCallBudget;

int g_checks = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "deadline: FAILED: %s\n", what);
        std::abort();
    }
    ++g_checks;
}

AtlasDuration ms(long long v) { return AtlasDuration(v); }
long long count(AtlasDuration d) { return d.count(); }

// A fixed, injected base instant. No wall-clock read anywhere in this suite.
const AtlasTimePoint kT0{};
AtlasTimePoint at(long long offset_ms) { return kT0 + ms(offset_ms); }

// time_limit=1000, safety=100 => usable=900; sched_soft=300, seed=400, refine=200.
CallBudget nominal_budget() {
    return CallBudget::create(kT0, ms(1000), ms(100), ms(300), ms(400), ms(200));
}

// -------------------------------------------------- slice arithmetic -----------

void slice_arithmetic_from_one_deadline() {
    const CallBudget b = nominal_budget();
    check(b.hard_deadline() == at(1000), "hard deadline = plan_start + time_limit");
    check(b.safe_deadline() == at(900), "safe deadline = hard - safety reserve");
    check(count(b.remaining(kT0)) == 900, "remaining at start = usable");
    check(b.scheduler_soft_deadline() == at(300), "scheduler soft deadline");
    // seed deadline is the nominal point a seed must exist by if the scheduler
    // was on time: min(safe, soft + mandatory_seed) = min(900, 700) = 700.
    check(b.seed_deadline() == at(700), "seed deadline = min(safe, soft + seed slice)");
    check(b.refine_deadline() == at(900), "optional refinement ends at safe deadline");
    check(count(b.safety_reserve()) == 100, "safety reserve field");
    check(count(b.scheduler_soft_slice()) == 300, "scheduler soft slice field");
    check(count(b.mandatory_seed_slice()) == 400, "mandatory seed slice field");
    check(count(b.optional_refine_slice()) == 200, "optional refine slice field");
}

// ------------------------------- scheduler time flows to the planner -----------

void scheduler_time_flows_to_planner() {
    const CallBudget b = nominal_budget();
    // Nominal planner budget = usable - scheduler_soft_slice = 900 - 300 = 600.
    const long long nominal_planner = 600;

    // Scheduler hands off exactly on its soft deadline: planner owns nominal.
    check(count(b.remaining(at(300))) == nominal_planner, "on-time handoff => nominal planner budget");

    // Scheduler finishes 50ms EARLY: the unused scheduler time flows to planner.
    check(count(b.remaining(at(250))) == nominal_planner + 50, "early handoff grows planner budget");
    check(count(b.remaining(at(250))) > nominal_planner, "flow-through is a strict gain");

    // Scheduler OVERRUNS its soft slice by 150ms: planner budget strictly shrinks
    // and can never be the full nominal limit again.
    const long long overrun_budget = count(b.remaining(at(450)));
    check(overrun_budget == nominal_planner - 150, "overrun shrinks planner budget");
    check(overrun_budget < nominal_planner, "overrun does not restore nominal");
    check(overrun_budget < 900, "planner never believes it owns full usable time");
    check(overrun_budget < 1000, "planner never believes it owns the full nominal limit");
}

// ------------------------------ remaining >= 0 and expired monotone ------------

void remaining_never_negative_expired_monotone() {
    const CallBudget b = nominal_budget();
    check(count(b.remaining(at(900))) == 0, "remaining at safe deadline is zero");
    check(count(b.remaining(at(1500))) == 0, "remaining past deadline clamps to zero");
    check(count(b.remaining(at(100000))) == 0, "remaining stays clamped, never negative");

    check(!b.expired(at(899)), "not expired one ms before safe deadline");
    check(b.expired(at(900)), "expired at the safe deadline");
    check(b.expired(at(901)), "expired after the safe deadline");
    // Monotone: once expired for some now, expired for every later now.
    bool seen_expired = false;
    for (long long t = 850; t <= 1000; t += 5) {
        const bool e = b.expired(at(t));
        if (seen_expired) check(e, "expired() is monotone non-decreasing");
        if (e) seen_expired = true;
    }
    check(seen_expired, "expired() eventually becomes true");
}

// ---------------------- independent executor budgets with margins --------------

void executor_budgets_are_independent() {
    // process_new_plan: start T0, 200ms, 20ms return margin.
    const ExecutorCallBudget pnp = ExecutorCallBudget::create(kT0, ms(200), ms(20));
    check(pnp.hard_deadline() == at(200), "pnp hard deadline");
    check(pnp.safe_deadline() == at(180), "pnp reserves its return margin");
    check(count(pnp.remaining(kT0)) == 180, "pnp remaining");
    check(pnp.expired(at(180)), "pnp expired at safe deadline");
    check(count(pnp.remaining(at(500))) == 0, "pnp remaining clamps");

    // next_command: a DIFFERENT start and limit -- independent, not a slice of pnp.
    const AtlasTimePoint t1 = at(50);
    const ExecutorCallBudget nc = ExecutorCallBudget::create(t1, ms(100), ms(10));
    check(nc.hard_deadline() == at(150), "nc hard deadline is independent of pnp");
    check(nc.safe_deadline() == at(140), "nc reserves its own return margin");
    check(count(nc.remaining(t1)) == 90, "nc remaining from its own start");
    check(nc.safe_deadline() != pnp.safe_deadline(), "the two executor budgets are independent");
}

// --------------------------------- construction validation ---------------------

void construction_validates_ranges() {
    bool threw;

    threw = false;
    try { CallBudget::create(kT0, ms(0), ms(0), ms(0), ms(0), ms(0)); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "non-positive time_limit rejected");

    threw = false;
    try { CallBudget::create(kT0, ms(1000), ms(1200), ms(0), ms(0), ms(0)); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "safety reserve larger than time_limit rejected");

    threw = false;
    try { CallBudget::create(kT0, ms(1000), ms(100), ms(-5), ms(0), ms(0)); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "negative slice rejected");

    threw = false;
    // scheduler_soft + mandatory_seed = 800 > usable(500) with safety=500.
    try { CallBudget::create(kT0, ms(1000), ms(500), ms(400), ms(400), ms(0)); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "scheduler soft + mandatory seed exceeding usable rejected");

    threw = false;
    try { ExecutorCallBudget::create(kT0, ms(0), ms(0)); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "non-positive executor limit rejected");

    threw = false;
    try { ExecutorCallBudget::create(kT0, ms(100), ms(200)); }
    catch (const std::invalid_argument&) { threw = true; }
    check(threw, "executor return margin larger than limit rejected");
}

}  // namespace

int main() {
    slice_arithmetic_from_one_deadline();
    scheduler_time_flows_to_planner();
    remaining_never_negative_expired_monotone();
    executor_budgets_are_independent();
    construction_validates_ranges();
    std::printf("deadline: OK (%d checks)\n", g_checks);
    return 0;
}
