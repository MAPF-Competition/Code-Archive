// THE BARRIER THAT WAS NOT A BARRIER. Framework-FREE: stdlib + atlas headers only.
//
// MEASURED, not assumed: `BaseSystem::simulate` has no join after its main loop. It launches a
// planner thread on its LAST iteration and returns with that thread still running, and
// `src/driver.cpp:237` then calls log_process_summary(), where Atlas emits its end-of-run summary.
//
// THIS FILE USED TO PIN A WAIT() THAT WAS UNSOUND, and pinning it is what let it ship. The wait
// spun on `in_flight() == 0` and the exit hook printed `quiesced=1` on the strength of it -- but
//
//     in_flight() == 0   <=>   "the planner has LEFT"   OR   "the planner has NOT YET ARRIVED"
//
// is ONE integer for TWO states, and the never-joined launch is always the second one. The old test
// only ever exercised the first: every case entered the scope BEFORE it waited, so the vacuous path
// -- the only path the exit hook actually takes -- was never tested. A green test that never entered
// the interleaving is this repository's signature failure, and this is it in miniature.
//
// TSan on the real lifelong binary: 33 / 33 / 31 races per run (maze / room / maze_ra), all of them
// the exit hook reading planner counters behind that `quiesced=1`, with MAIN's access the "Previous"
// one in 97 of 97 reports -- main read first, the planner wrote after.
//
// WHAT IS PINNED NOW:
//   1. THE REFUSAL IS STRUCTURAL: Quiesce exposes no wait() and no quiesced(). A future author who
//      re-adds either FAILS TO COMPILE here, with the reason attached.
//   2. THE TOCTOU ITSELF: a Quiesce a planner has not yet entered is INDISTINGUISHABLE, on
//      in_flight() alone, from one it entered and left. arrivals() is what tells them apart, and
//      Atlas cannot compare arrivals() to anything, because the framework never tells it how many
//      calls it launched.
//   3. arrivals/departures/in_flight account for every controller call, under real concurrency.
//   4. the scope guard survives an exception, or every in_flight printed after it is a lie.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <vector>

#include "telemetry/quiesce.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::Quiesce;
using atlas::QuiesceScope;

// ---- 1. THE REFUSAL, AT COMPILE TIME ----------------------------------------------------------
// A deleted method cannot be checked at run time, so it is checked in the type system. These
// detectors are false for the current Quiesce; re-adding either member turns the static_assert red
// and the message says why the member cannot exist.
template <class T, class = void>
struct has_wait : std::false_type {};
template <class T>
struct has_wait<T, std::void_t<decltype(std::declval<T&>().wait(std::chrono::milliseconds(1)))>>
    : std::true_type {};

template <class T, class = void>
struct has_quiesced : std::false_type {};
template <class T>
struct has_quiesced<T, std::void_t<decltype(std::declval<const T&>().quiesced())>>
    : std::true_type {};

static_assert(!has_wait<Quiesce>::value,
              "Quiesce must NOT offer wait(): in_flight()==0 is satisfied identically by 'the "
              "planner has left' and by 'the planner has not yet arrived', and the framework's "
              "never-joined last launch is always the second. A barrier that cannot see an arrival "
              "it has not had yet is not a barrier -- get the edge from a real join or from an "
              "immutable snapshot the planner published itself.");
static_assert(!has_quiesced<Quiesce>::value,
              "Quiesce must NOT offer quiesced(): it printed quiesced=1 through 97 measured data "
              "races. There is nothing here that can prove quiescence, so nothing here may claim "
              "it.");

// ---- 2. THE TOCTOU, DEMONSTRATED ---------------------------------------------------------------
// This is the exit hook's actual interleaving: the framework has launched a planner thread that has
// NOT yet reached controller_plan. The old wait() returned true here -- instantly, having waited for
// nothing -- and the summary then read the counters that thread was about to write.
void test_not_yet_arrived_is_indistinguishable_from_departed() {
    // (a) the planner has ARRIVED AND LEFT.
    Quiesce left;
    {
        QuiesceScope guard(left);
    }

    // (b) the planner has NOT YET ARRIVED. A thread exists (the framework launched it); it has not
    //     performed its first atomic operation yet.
    Quiesce not_yet;
    std::atomic<bool> release{false};
    std::atomic<bool> entered{false};
    std::thread late_planner([&] {
        while (!release.load(std::memory_order_acquire)) std::this_thread::yield();
        QuiesceScope guard(not_yet);
        entered.store(true, std::memory_order_release);
    });

    // THE INSTANT THE EXIT HOOK RUNS. Both counters read zero.
    check(left.in_flight() == 0 && not_yet.in_flight() == 0,
          "in_flight()==0 in BOTH states -- 'left' and 'not yet arrived' are the same integer, and "
          "this is exactly the read the deleted wait() spun on");

    // AND HERE IS THE ONLY THING THAT TELLS THEM APART. Atlas can PRINT it; Atlas cannot ACT on it,
    // because the framework never says how many planner calls it launched (launched = consumed +
    // outstanding, and `outstanding` is the unknown). So the exit hook prints arrivals beside
    // in_flight and reads NOTHING of the planner's.
    check(left.arrivals() == 1 && left.departures() == 1,
          "the departed planner is recorded as one arrival and one departure");
    check(not_yet.arrivals() == 0 && not_yet.departures() == 0,
          "the not-yet-arrived planner is recorded as NOTHING -- which is why in_flight()==0 proves "
          "nothing about it");

    release.store(true, std::memory_order_release);
    late_planner.join();
    check(entered.load(std::memory_order_acquire) && not_yet.arrivals() == 1,
          "and it DID arrive afterwards -- the write the old barrier let main race against");
}

// ---- 3. THE ACCOUNT CLOSES UNDER REAL CONCURRENCY ----------------------------------------------
void test_arrivals_and_departures_account_for_every_call() {
    Quiesce q;
    constexpr int kThreads = 4;
    constexpr int kCalls = 500;
    std::vector<std::thread> threads;
    threads.reserve(kThreads);
    for (int t = 0; t < kThreads; ++t) {
        threads.emplace_back([&] {
            for (int c = 0; c < kCalls; ++c) {
                QuiesceScope guard(q);
                check(q.in_flight() >= 1, "a call in flight is counted while it is inside");
            }
        });
    }
    for (std::thread& t : threads) t.join();

    check(q.arrivals() == static_cast<long long>(kThreads) * kCalls,
          "every controller call was counted as an arrival");
    check(q.departures() == q.arrivals(), "and every one of them left");
    check(q.in_flight() == 0, "so nothing is in flight after the join -- and the JOIN is the edge");
}

// ---- 4. AN EXCEPTION MUST NOT CORRUPT THE COUNT -------------------------------------------------
void test_the_scope_guard_survives_an_exception() {
    Quiesce q;
    try {
        QuiesceScope guard(q);
        check(q.in_flight() == 1, "armed inside the call");
        throw std::runtime_error("a controller call threw");
    } catch (const std::exception&) {
        // swallowed, exactly as the bridge's own catch does
    }
    check(q.in_flight() == 0,
          "a throw out of a controller call must not leave the count armed -- every in_flight the "
          "summary printed from then on would be a lie of a different kind");
    check(q.arrivals() == 1 && q.departures() == 1,
          "and the throwing call is still ONE arrival and ONE departure");
}

}  // namespace

int main() {
    test_not_yet_arrived_is_indistinguishable_from_departed();
    test_arrivals_and_departures_account_for_every_call();
    test_the_scope_guard_survives_an_exception();

    if (failures != 0) {
        std::printf("quiesce_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("quiesce_test: OK\n");
    return 0;
}
