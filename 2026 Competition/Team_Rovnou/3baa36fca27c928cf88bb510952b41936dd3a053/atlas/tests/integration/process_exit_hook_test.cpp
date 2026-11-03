// L0b -- THE LAST HEARTBEAT IS NOT THE END OF THE RUN.
//
// WHAT THIS TEST IS FOR. Every Atlas ledger line -- [ATLAS:M0], [ATLAS:CUT], [ATLAS:LEDGER],
// [ATLAS:FLEET], [ATLAS:PERF] -- is emitted from print_plan_summary, which fires on a bounded
// cadence: `(b.plan_cycles % 32) == 0` (framework_bridge_entry.cpp). A 3000-tick episode runs
// 300 planning windows, so THE LAST SNAPSHOT IS TAKEN AT WINDOW 288 and the final ~12 windows
// are never reported.
//
// MEASURED, on the committed six-map evidence (atlas/plans/evidence/m0cut_v2/):
//     [ATLAS:M0] ticks / agents == 2870 on ALL SIX MAPS -- 130 robot-ticks per robot short of
//     the 3000-tick episode, identically from a 40-robot maze to a 3600-robot orz.
// It is identical everywhere because the cadence counts PLANNING WINDOWS, not wall time. Nothing
// is lost inside the binary: the counters keep running to 3000. THE NUMBERS ARE SIMPLY NEVER
// PRINTED AGAIN, and `sweep.sh` files the window-288 snapshot as an episode total. Every M0 share
// in that evidence therefore describes 95.67% of the fleet-episode, and nothing said so.
//
// M0Ledger::exclusive() cannot see this and never could: it returns `sum(buckets) == total_`,
// where total_ is the number of add() calls. The conservation check is SELF-REFERENTIAL. It
// answers "did I file every tick I counted", never "did I count every tick of the episode".
//
// WHY A HOOK, AND WHY HERE. src/driver.cpp:241 terminates with POSIX `_exit(0)`, which skips
// std::atexit AND every static destructor -- which is exactly why all this telemetry is on a
// heartbeat in the first place (see the note above print_sched_summary). The one thing the driver
// still calls after simulate() and saveResults() is LorrProf::log_process_summary()
// (src/driver.cpp:237). That is the ONLY place an end-of-run summary can stand.
//
// AND IT MUST RUN WITH THE PROFILER OFF. log_process_summary() opens with `if (!enabled()) return;`
// and enabled() is `getenv("LORR_PROF")`. No evidence run sets it. A hook behind that gate would
// be a no-op in every run that matters -- the silent-inert failure mode this repository has
// already paid for once. So the hooks run BEFORE the gate, and this test is what says so.
//
// src/driver.cpp is a PROTECTED path and is not touched. inc/ProfTimer.h is not on the deny list.

#include <cstdlib>
#include <string>
#include <vector>

#include "ProfTimer.h"

#define CHECK(cond, msg)                                                     \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::fprintf(stderr, "FAIL %s:%d -- %s\n", __FILE__, __LINE__,   \
                         (msg));                                             \
            return 1;                                                        \
        }                                                                    \
    } while (0)

namespace {

std::vector<std::string> fired;

}  // namespace

int main() {
    // The state every evidence run is actually in: LORR_PROF is unset, so
    // LorrProf::enabled() is false and log_process_summary()'s own body is skipped.
    ::unsetenv("LORR_PROF");
    CHECK(!LorrProf::enabled(),
          "precondition: the profiler must be OFF, or this test proves nothing about the "
          "runs that produce evidence");

    LorrProf::on_process_exit([]() { fired.push_back("first"); });
    LorrProf::on_process_exit([]() { fired.push_back("second"); });

    CHECK(fired.empty(), "a registered hook must not run at registration time");

    // THE CONTRACT. This is the driver's last call before _exit(0).
    LorrProf::log_process_summary();

    CHECK(fired.size() == 2,
          "both exit hooks must run even though the profiler is disabled -- a summary behind "
          "the LORR_PROF gate is inert in every run that produces evidence");
    CHECK(fired[0] == "first" && fired[1] == "second",
          "hooks must run in registration order, so a controller's ledger lines keep a stable "
          "order in the log the evidence parsers read");

    // IDEMPOTENT. The driver calls log_process_summary() exactly once, but a duplicated final
    // block would make `grep ... | tail -1` read one arm's ledger twice and call it a total.
    // A double-printed total is worse than no total: it looks correct.
    LorrProf::log_process_summary();
    CHECK(fired.size() == 2, "exit hooks must run exactly once, however often the exit path runs");

    std::fprintf(stderr, "process_exit_hook_test: OK\n");
    return 0;
}
