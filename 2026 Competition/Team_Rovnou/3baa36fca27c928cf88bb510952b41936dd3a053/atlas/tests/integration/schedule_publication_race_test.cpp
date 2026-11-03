// R1 integration test -- SchedulePatch publication against the REAL protected
// validator (recovery plan §4.4 / defect D1; T1 "schedule publication race").
//
// This is the differential proof that the D1 fix drives `scheduleErrors` to zero
// through the exact code path that recorded them. The System Under Test is the
// PRISTINE, unmodified protected TaskManager (atlas/tests/pristine/src/
// TaskManager.cpp): its `validate_task_assignment` / `set_task_assignment` /
// `check_finished_tasks` are the ground truth for a schedule error. The pristine
// headers come first on the include path (the Makefile `integration` recipe), so
// the locally CONTAMINATED inc/TaskManager.h (whose API was altered) is shadowed.
//
// The framework `Logger` is a pure I/O sink (it writes a boost log file); it is
// NOT the SUT. To avoid a boost::log link dependency the test provides no-op
// definitions of its methods. Every decision that a schedule error depends on is
// still the real pristine validator running over real Task/State values.
//
// The deterministic interleaving mirrors the async planning window:
//   1. reveal tasks 0,1,2 and accept the initial assignment robot0->0, robot2->2;
//   2. WHILE the (frozen) planner still sees that observation, the main thread
//      COMPLETES task 0 (robot 0 reaches its single errand) and OPENS task 2
//      (robot 2 reaches its first errand);
//   3a. OLD behaviour: publish the planner's stale FULL vector [0,1,2]. The
//       validator records "task already finished" for the erased task 0 -- the
//       exact R0 scheduleErrors. This arm proves the fixture actually races.
//   3b. NEW behaviour: publish a guarded SchedulePatch built from the frozen
//       observation onto the live vector. The finished task is never restored and
//       the free robot still gets valid work: zero schedule errors.
#include <cstdio>
#include <list>
#include <vector>

#include "TaskManager.h"  // PRISTINE (pristine inc is first on the include path)

#include "core/task.h"
#include "schedule/ownership_ledger.h"
#include "schedule/schedule_patch.h"

// ---- no-op Logger sink (I/O double; the SUT is the validator, not the log) -----
// These replace ../src/Logger.cpp so the test links without boost::log. The
// pristine validator only dereferences the logger on an error or a completion;
// discarding that output does not change any schedule-error decision.
Logger::Logger(std::string, int) {}
void Logger::log_info(std::string) {}
void Logger::log_info(std::string, int) {}
void Logger::log_fatal(std::string) {}
void Logger::log_fatal(std::string, int) {}
void Logger::log_warning(std::string) {}
void Logger::log_warning(std::string, int) {}
void Logger::flush() {}

namespace {

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "schedule_publication_race: FAIL: %s\n", what);
    }
}

// Drive a fresh TaskManager to the post-window state: task 0 completed (its slot
// cleared to -1), task 2 opened and still owned by robot 2. Returns the live
// proposed-schedule vector the main thread would hold at publication time.
std::vector<int> script_window(TaskManager& tm, Logger& lg) {
    tm.set_logger(&lg);
    tm.set_num_tasks_reveal(1.0f);  // num_tasks_reveal = 1.0 * 3 agents = 3
    tm.reveal_tasks(0);             // reveals task ids 0 {10}, 1 {11}, 2 {12,13}

    std::vector<int> init = {0, -1, 2};  // robot0->task0, robot2->task2
    tm.set_task_assignment(init, 0);

    // Async window: robot 0 reaches task 0's single errand (cell 10) -> task 0
    // FINISHES; robot 2 reaches task 2's first errand (cell 12) -> task 2 OPENS.
    std::vector<State> states = {State(10), State(0), State(12)};
    std::vector<int> live = {0, -1, 2};
    tm.update_tasks(states, live, 1);  // completes task0 (live[0]->-1), opens task2
    return live;                        // == [-1, -1, 2]
}

}  // namespace

int main() {
    // The task template outlives every TaskManager (which holds a reference to it).
    std::vector<std::list<int>> templ = {{10}, {11}, {12, 13}};

    // --- Arm 3a: OLD stale full-vector overwrite reintroduces the finished task.
    {
        Logger lg("/dev/null");
        TaskManager tm(templ, /*num_of_agents=*/3);
        const std::vector<int> live_after = script_window(tm, lg);
        check(live_after == (std::vector<int>{-1, -1, 2}),
              "window: task0 cleared, task2 kept (main-thread state)");

        std::vector<int> stale_full = {0, 1, 2};  // planner's frozen full vector
        tm.set_task_assignment(stale_full, 2);
        check(tm.get_number_errors() > 0,
              "OLD full-overwrite reintroduces finished task0 (fixture truly races)");
    }

    // --- Arm 3b: NEW guarded SchedulePatch publication -> zero schedule errors.
    {
        Logger lg("/dev/null");
        TaskManager tm(templ, /*num_of_agents=*/3);
        std::vector<int> live = script_window(tm, lg);  // == [-1,-1,2]

        // The FROZEN observation the planner reasoned over (window start): task 0
        // and task 2 both unopened+assigned; task 1 available.
        const std::vector<atlas::TaskSnapshot> snaps = {
            atlas::TaskSnapshot(0, /*reveal*/ 0, /*assigned*/ 0, /*next*/ 0, {10}),
            atlas::TaskSnapshot(1, /*reveal*/ 0, /*assigned*/ -1, /*next*/ 0, {11}),
            atlas::TaskSnapshot(2, /*reveal*/ 0, /*assigned*/ 2, /*next*/ 0, {12, 13}),
        };
        const std::vector<int> observed_current = {0, -1, 2};
        const atlas::OwnershipLedger ledger =
            atlas::OwnershipLedger::reconstruct(3, observed_current, snaps);

        // The planner's stale proposal (same as the old full vector).
        const std::vector<int> proposed = {0, 1, 2};
        const atlas::SchedulePatch patch = atlas::SchedulePatch::build(
            proposed, ledger, snaps, observed_current, /*generation=*/7);
        patch.apply(live);  // guarded publication onto the live vector

        check(live == (std::vector<int>{-1, 1, 2}),
              "patch published: robot0 stays -1, robot1 gets task1, robot2 lock kept");

        tm.set_task_assignment(live, 2);
        check(tm.get_number_errors() == 0,
              "NEW SchedulePatch publication: ZERO schedule errors (real validator)");
        check(live[0] == -1, "finished task0 not reintroduced at robot0");
        check(live[1] == 1, "free robot1 received valid task1");
    }

    std::fprintf(stderr, "schedule_publication_race: %d checks, %d failures\n",
                 g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
