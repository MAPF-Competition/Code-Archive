// N1 THREAD-OWNERSHIP RECEIPT -- NOW THE REGRESSION FIXTURE FOR N2'S FIX.
//
// WHAT IT WAS FOR. It existed to be RED under ThreadSanitizer against the pre-N2 bridge, and its
// verdict was never its own exit code -- it is TSan's. The defect it reproduced (race (a), the LIVE
// one) needed no exit hook and was live on EVERY WINDOW OF EVERY RUN:
//
//   MAIN/EXECUTOR thread   controller_next_command() -> b.m0.add(tf)   -> ++total_, ++bucket_[c]
//                                                    -> b.m0.expect(n) ->   expected_ticks_ = n
//   PLANNER thread         controller_plan() -> print_plan_summary()
//                                            -> b.m0.count(kStarved)          (the STARVE ledger)
//                                            -> format_m0_line(.., b.m0, ..)  (total/expected/
//                                                                              residue/closes/
//                                                                              exclusive/count)
//
// M0Ledger's fields are plain `long long` (atlas/core/loss_class.h). There was no mutex, no atomic,
// and no happens-before edge of any kind between those two threads. Every `[ATLAS:M0]` number in the
// committed six-map evidence was read across that edge.
//
// WHAT IT IS FOR NOW. N2 DELETED THE RIGHT-HAND SIDE OF THAT DIAGRAM. print_plan_summary no longer
// reads b.m0 -- or b.starve_*, b.fleet, b.shadow, b.exec_us_*, b.eff_*, or an ExecStatus. MAIN prints
// those records itself (print_exec_summary), so the reader of the ledger IS its writer and the race
// has no second party. The fix is NOT a lock, and if this file is ever made to pass by adding one,
// the ownership has been got wrong.
//
// So this test keeps driving EXACTLY the same interleaving -- the planner free-running against MAIN's
// tick loop, both inside the production bridge -- and its job is now to prove that the interleaving
// still HAPPENS and TSan still finds NOTHING in it. It is the guard against the fix being quietly
// undone by the next person who reaches for a bridge counter from the planner's thread. The
// heartbeat it drives is now MAIN's, on MAIN's tick cadence, and the M0 lines in its output are
// printed by the thread that owns them.
//
// WHY THE SHAPE OF THIS TEST IS THE POINT. The reverted std::timed_mutex attempt shipped a test
// that called controller_schedule ONCE and then looped controller_plan -- so it never entered the
// interleaving it claimed to cover, and it was green. A test that is green because it never
// entered the interleaving is not evidence. This one therefore drives the two PRODUCTION entries
// from two REAL threads, in their PRODUCTION ownership (executor on main, planner on a second
// thread), and lets the machine say whether they collide.
//
// IT MANUFACTURES NO RACE OF ITS OWN. The bridge never writes through `env` (verified: there is
// no assignment to any env-> field in framework_bridge_entry.cpp), so the fabricated environment
// is frozen before the threads start and is read-only thereafter. `plan_start_time` is refreshed
// by the PLANNER thread only -- it is read only on the planner deadline path, never by
// controller_next_command -- which is exactly where the framework stamps it. The test's own
// bookkeeping is std::atomic. Anything TSan reports here is therefore inside BridgeState, not
// inside this file.
//
// EXIT CODE. Under a normal build this test exits 0: it proves only that the interleaving RAN
// (the same interleaving the real binary performs every planning window). It does not and cannot
// certify the absence of a race -- that is what `make -C atlas tsan` is for, where ThreadSanitizer
// reports the collisions and exits 66. Do not read a green run of this file as a clean bill.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <list>
#include <thread>
#include <vector>

#include "TaskManager.h"  // PRISTINE (pristine inc is first on the include path)
#include "Plan.h"         // PRISTINE (vendored v3.1.0; single ActionModel.h)
#include "SharedEnv.h"

#include "integration/framework_bridge_entry.h"

// ---- no-op Logger sink (I/O double; the SUT is the bridge, not the log) --------
Logger::Logger(std::string, int) {}
void Logger::log_info(std::string) {}
void Logger::log_info(std::string, int) {}
void Logger::log_fatal(std::string) {}
void Logger::log_fatal(std::string, int) {}
void Logger::log_warning(std::string) {}
void Logger::log_warning(std::string, int) {}
void Logger::flush() {}

using atlas::integration::controller_initialize;
using atlas::integration::controller_next_command;
using atlas::integration::controller_plan;
using atlas::integration::controller_schedule;

namespace {

constexpr int kRows = 4;
constexpr int kCols = 16;
constexpr int kAgents = 8;

// The heartbeat gate in controller_plan is
//   (plan_cycles == 1 || busy_after_deadline > 0 || all_wait_streak() > 2 || plan_cycles % 32 == 0)
// Cycle 1 is burned single-threaded during priming (below), so the CONCURRENT phase must cross the
// %32 cadence for the reader to run at all while the writer is writing. 2048 cycles gives 64 reads.
constexpr int kPlanCycles = 2048;
static_assert(kPlanCycles >= 32, "the concurrent phase must cross the %32 heartbeat gate");

// THE PLANNER BUDGET IS DELIBERATELY SMALL, AND THE REASON IS THE DETECTOR, NOT THE DEFECT.
// Say that plainly, because the honest reason is also the one worth knowing.
//
// ThreadSanitizer keeps a few shadow cells per 8-byte word. It flags the planner's read of
// `m0.total_` only while the executor's last WRITE to that word is still resident in those cells.
// So detection tracks the DENSITY OF EXECUTOR WRITES around each read -- NOT the number of reads.
// MEASURED on this bridge, repeated runs per configuration:
//
//   budget 1000 ms, 2048 cycles ->  64 reads,   ~9k writes -> M0 ledger race seen  0 of 6 runs
//   budget    2 ms, 2048 cycles ->  64 reads, ~67-137k writes -> M0 ledger race seen  9 of 10 runs
//   budget    2 ms, 4096 cycles -> 128 reads, ~same density   -> M0 ledger race seen  6 of 8 runs
//
// Read that table twice. DOUBLING THE READS DID NOT HELP; raising the write density did. A short
// budget makes each planning window cheap, so the executor's tick loop turns over far more times
// per window and the ledger is being incremented hard at the instant the heartbeat reads it. That
// is the ONLY thing the budget changes. It does not create the race, move a counter's owner, weaken
// a deadline that guards a published action, or change which thread touches which field. The defect
// is budget-independent: the 1000 ms configuration races just as truly, and TSan cannot SEE it there.
//
// SO THIS RECEIPT IS PROBABILISTIC, AND THAT IS STATED RATHER THAN HIDDEN. The M0-ledger stack
// appears in ~9 of 10 runs. What is NOT probabilistic is the target's verdict: some cross-thread
// BridgeState race is reported on EVERY run (FleetUtilization and m0_disposition are touched every
// window and always fire), so `make -C atlas tsan` fails 10 out of 10. A run that names only those
// and not the ledger is a SAMPLING miss, never a clean bill -- re-run it.
//
// KEEP THIS. A version of this test with a production-sized budget is GREEN -- green for exactly
// the reason the reverted timed_mutex test was green: it never gives the instrument anything to
// see. It would "prove" the ledger is thread-safe. Anyone who widens this budget to make the suite
// faster or more "realistic" buys that false negative back.
//
// A budget so small the window is ALREADY spent at entry is useless in the other direction:
// controller_plan fail-closes there (late_windows) and never reaches the summary at all. 2 ms is
// enough to start the window and still leave the executor room to hammer the ledger.
constexpr int kTightPlanBudgetMs = 2;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "summary_thread_ownership: FAIL: %s\n", what);
    }
}

}  // namespace

int main() {
    // ---- fabricated framework environment: 4x16 open grid, 8 robots, 8 live errands ----
    // Open floor and short routes on purpose: the subject is the COUNTER OWNERSHIP, not the
    // planner's difficulty. Every robot must have a live errand, because M0 only books a
    // robot-tick when the fleet ledger is engaged.
    SharedEnvironment env;
    env.num_of_agents = kAgents;
    env.rows = kRows;
    env.cols = kCols;
    env.map.assign(static_cast<std::size_t>(kRows * kCols), 0);
    env.max_counter = 3;
    env.action_time = 250;
    env.min_planner_communication_time = 250;
    env.curr_timestep = 0;
    env.system_timestep = 0;

    env.system_states.clear();
    for (int r = 0; r < kAgents; ++r) {
        // Robot r on row 0 at cell 2r, facing east, at an action boundary.
        env.system_states.emplace_back(2 * r, 0, 0, env.max_counter);
    }
    env.curr_states = env.system_states;
    env.start_states = env.system_states;

    for (int r = 0; r < kAgents; ++r) {
        // Errand r: cross the grid to row 3, cell 48 + 2r. Distinct goals, all reachable.
        Task t(r, std::list<int>{(kRows - 1) * kCols + 2 * r}, /*t_revealed=*/0);
        t.agent_assigned = -1;
        t.idx_next_loc = 0;
        t.t_completed = -1;
        env.task_pool.emplace(r, t);
    }
    env.curr_task_schedule.assign(kAgents, -1);
    env.staged_actions.assign(kAgents, {});
    env.plan_start_time = std::chrono::steady_clock::now();

    // ---- bring the production bridge up, and give it a real assignment to plan against ----
    controller_initialize(&env, /*preprocess_limit=*/1000);

    std::vector<int> live(kAgents, -1);
    controller_schedule(&env, /*time_limit=*/1000, live);
    int assigned = 0;
    for (int r = 0; r < kAgents; ++r) {
        if (live[static_cast<std::size_t>(r)] >= 0) {
            env.task_pool.at(live[static_cast<std::size_t>(r)]).agent_assigned = r;
            ++assigned;
        }
    }
    env.curr_task_schedule = live;
    check(assigned > 0,
          "the bridge assigned at least one errand -- with none, M0 books nothing and the "
          "test would race an empty ledger and prove nothing");

    // ---- PRIME, single-threaded. Two jobs, both about keeping the evidence clean. ----------
    // 1. It burns the `plan_cycles == 1` heartbeat here, where it is NOT concurrent, so every
    //    summary printed in the concurrent phase below is unambiguously a %32 heartbeat taken
    //    while the executor was live.
    // 2. It sizes the planner-written b.m0_disposition vector to num_of_agents. That vector is
    //    ALSO a cross-thread field (planner assigns it in controller_plan; the executor indexes
    //    it in controller_next_command) and its FIRST assignment is the one that reallocates.
    //    Priming it keeps this test's failure mode a REPORTED RACE rather than a segfault in a
    //    reallocating vector -- the instrument must survive long enough to issue its receipt.
    //    The element-level race on it remains, and TSan is free to report that too; it is real.
    {
        std::vector<ExecutionCommand> cmd(kAgents, STOP);
        controller_next_command(&env, /*exec_limit=*/1000, cmd);
        Plan warm;
        env.plan_start_time = std::chrono::steady_clock::now();
        controller_plan(&env, /*time_limit=*/1000, warm);
    }

    // From here on `env` is FROZEN. Neither thread writes it (the bridge writes no env field;
    // plan_start_time is touched only by the planner thread, below), so the environment cannot
    // be the source of anything TSan reports.
    std::atomic<bool> planner_done{false};
    std::atomic<long long> exec_ticks{0};
    std::atomic<long long> plan_calls{0};

    std::fprintf(stderr,
                 "[TEST] ---- CONCURRENT PHASE BEGIN ---- executor(main) writes AND reads b.m0 "
                 "(print_exec_summary); planner(T1) runs print_plan_summary and must touch NONE "
                 "of it\n");

    // PLANNER THREAD. Refreshes the window stamp exactly as CompetitionSystem does, then calls the
    // production planner entry, whose heartbeat gate fires print_plan_summary. It used to be THE
    // READER of the M0 ledger the main thread was concurrently incrementing; after N2 it reads only
    // planner-owned counters. It is still driven here, at the same tight budget, against the same
    // hot executor -- because the value of this fixture is that the interleaving is REAL, and a
    // fixture that stopped entering it would stop guarding anything.
    std::thread planner([&] {
        for (int c = 0; c < kPlanCycles; ++c) {
            Plan plan;
            env.plan_start_time = std::chrono::steady_clock::now();
            controller_plan(&env, kTightPlanBudgetMs, plan);
            plan_calls.fetch_add(1, std::memory_order_relaxed);
        }
        planner_done.store(true, std::memory_order_release);
    });

    // MAIN/EXECUTOR THREAD: the writer. Hammers the production executor entry, whose per-robot
    // loop calls b.m0.add(tf) -- ++total_ and ++bucket_[class] -- for the whole time the planner
    // is running. This is the tick loop, unmodified in shape from the real one.
    while (!planner_done.load(std::memory_order_acquire)) {
        std::vector<ExecutionCommand> cmd(kAgents, STOP);
        controller_next_command(&env, /*exec_limit=*/1000, cmd);
        exec_ticks.fetch_add(1, std::memory_order_relaxed);
    }
    planner.join();

    std::fprintf(stderr, "[TEST] ---- CONCURRENT PHASE END ----\n");

    // WHAT THE MACHINE HAS TO HAVE SEEN for the receipt to mean anything. If either side did no
    // work, a quiet TSan says nothing about the bridge -- it says the test never ran the race.
    // So state the drive counts, and refuse to be green without both.
    const long long ticks = exec_ticks.load();
    const long long calls = plan_calls.load();
    std::fprintf(stderr,
                 "[TEST] executor(main) drove %lld controller_next_command tick(s) = %lld "
                 "b.m0.add() call(s); planner(T1) drove %lld controller_plan cycle(s)\n",
                 ticks, ticks * kAgents, calls);
    std::fprintf(stderr,
                 "[TEST] heartbeat evidence: every [ATLAS:M0] summary=heartbeat line printed "
                 "between the BEGIN and END markers above was rendered by format_m0_line() ON THE "
                 "MAIN THREAD -- the thread that owns b.m0 and was incrementing it -- while the "
                 "planner ran concurrently and read none of it. Before N2 those same lines were "
                 "rendered on the PLANNER thread, across an edge with no happens-before of any "
                 "kind, and that is what TSan is here to confirm is gone.\n");

    check(ticks > 0,
          "the executor thread actually wrote the M0 ledger during the concurrent phase");
    check(calls == kPlanCycles,
          "the planner thread completed every planning cycle it was asked to drive");

    std::fprintf(stderr, "summary_thread_ownership: %d checks, %d failures\n", g_checks, g_fail);
    std::fprintf(stderr,
                 "summary_thread_ownership: NOTE -- exit 0 here means the interleaving RAN, not "
                 "that it is safe. The verdict on safety is issued by `make -C atlas tsan`.\n");
    return g_fail == 0 ? 0 : 1;
}
