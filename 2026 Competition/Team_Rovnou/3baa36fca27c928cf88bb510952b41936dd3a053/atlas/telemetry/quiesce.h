#pragma once
// QUIESCE -- A COUNTER OF ARRIVALS AND DEPARTURES. IT CANNOT PROVE QUIESCENCE, AND IT NO LONGER
// OFFERS TO. Framework-FREE: stdlib only.
//
// THE RACE, MEASURED RATHER THAN ASSUMED. `BaseSystem::simulate` (src/CompetitionSystem.cpp) has
// NO join after its main loop. On the last iteration it may launch a new planner thread and then
// exit on the tick condition -- so it RETURNS with that thread still running. `src/driver.cpp:237`
// then calls LorrProf::log_process_summary(), which is where Atlas emits its end-of-run summary,
// and the planner thread may still be inside controller_plan writing to BridgeState.
//
//     framework "planner returns" (i.e. joined)   30
//     [ATLAS:PLAN] cycles at the final summary    30     <- the 31st call had not landed YET
//
// WHAT THIS FILE USED TO DO, AND WHY IT WAS WORSE THAN DOING NOTHING. It offered
// `bool wait(budget)`, spinning until `in_flight() == 0`, and the exit hook printed `quiesced=1` on
// the strength of it and then read the planner's counters. That is a TOCTOU:
//
//     in_flight() == 0   <=>   "the planner has LEFT"   OR   "the planner has NOT YET ARRIVED"
//
// and the two are the same integer. The never-joined planner thread has not reached QuiesceScope
// when the exit hook runs, so in_flight_ is 0 VACUOUSLY, wait() returns true immediately, and the
// summary claimed a barrier that never happened. ThreadSanitizer measured the consequence on the
// real lifelong binary: 33 / 33 / 31 data races per run on maze / room / maze_ra, every one of them
// the exit hook reading a planner-owned counter -- and in 97 of 97 reports MAIN's access is the
// "Previous" one: main read FIRST and the planner wrote AFTER, exactly as a vacuous in_flight==0
// predicts. A release/acquire pair on in_flight_ cannot create a happens-before edge with a thread
// that has not yet performed its FIRST atomic operation.
//
// AND IT CANNOT BE REPAIRED HERE. To tell "not yet arrived" from "left", a waiter needs the number
// of planner calls the FRAMEWORK LAUNCHED. Atlas never sees a launch. It sees an ARRIVAL
// (controller_plan) and a CONSUMPTION (controller_process_new_plan, which the framework calls only
// for a call it has already joined): launched = consumed + outstanding, and `outstanding` is exactly
// the unknown. src/CompetitionSystem.cpp is protected, so that count is not obtainable, so no
// barrier built on this counter can be sound. The honest move is to delete the claim rather than
// decorate it -- there is NO wait() and NO quiesced() here any more. A caller that needs a
// happens-before edge with the planner must get it from a REAL join, or from an immutable snapshot
// the planner published itself (runtime/exec_status.h is that pattern in the other direction).
//
// WHAT IT IS FOR NOW. Telemetry, and only telemetry. The exit hook PRINTS in_flight / arrivals /
// departures so a reader can SEE the framework's un-joined thread instead of taking it on trust --
// and so `in_flight=0` can never again be read as proof of anything, because `arrivals` is printed
// beside it. MAIN's final record needs no edge at all: main owns every counter on it, main wrote
// them on its own thread, and main is the thread reading them back.
#include <atomic>

namespace atlas {

class Quiesce {
public:
    // Called on the PLANNER thread, on entry to and exit from a controller call.
    void enter() {
        arrivals_.fetch_add(1, std::memory_order_relaxed);
        in_flight_.fetch_add(1, std::memory_order_relaxed);
    }
    void leave() {
        // RELEASE stays. It costs nothing, and IF a reader ever does establish (by a real join)
        // that this thread arrived and left, what the planner wrote before leaving is published
        // rather than torn. It does NOT turn a reader's acquire into a barrier: the reader still
        // cannot know from these counters that the thread ever arrived.
        departures_.fetch_add(1, std::memory_order_relaxed);
        in_flight_.fetch_sub(1, std::memory_order_release);
    }

    // ALL THREE ARE OBSERVATIONS, NOT VERDICTS. `in_flight()==0 && arrivals()==departures()` says
    // "no controller call is inside the bridge RIGHT NOW". It does not say "none will be", and the
    // framework's last, never-joined launch is exactly the call it cannot see.
    int in_flight() const { return in_flight_.load(std::memory_order_acquire); }
    long long arrivals() const { return arrivals_.load(std::memory_order_relaxed); }
    long long departures() const { return departures_.load(std::memory_order_relaxed); }

private:
    std::atomic<int> in_flight_{0};
    std::atomic<long long> arrivals_{0};
    std::atomic<long long> departures_{0};
};

// RAII, so an exception thrown out of a controller call cannot leave the count armed forever --
// which would make every in_flight printed from then on a lie of a different kind.
class QuiesceScope {
public:
    explicit QuiesceScope(Quiesce& q) : q_(q) { q_.enter(); }
    ~QuiesceScope() { q_.leave(); }
    QuiesceScope(const QuiesceScope&) = delete;
    QuiesceScope& operator=(const QuiesceScope&) = delete;

private:
    Quiesce& q_;
};

}  // namespace atlas
