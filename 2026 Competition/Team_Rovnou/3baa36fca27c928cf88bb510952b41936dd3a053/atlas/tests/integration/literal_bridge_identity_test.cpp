// R3 LITERAL-BRIDGE integration test (owner 2nd review finding 4). Unlike the
// faithful-driver tests, this test COMPILES AND CALLS THE LITERAL PRODUCTION
// TRANSLATION UNIT (integration/framework_bridge_entry.cpp) -- the exact
// controller_schedule / controller_plan / controller_process_new_plan entries the
// framework wrappers (src/{TaskScheduler,MAPFPlanner,Executor}.cpp) delegate to --
// against a fabricated SharedEnvironment and the PRISTINE protected TaskManager.
//
// The dual-include collision that previously forced the faithful driver (Plan.h's
// quote-include of ActionModel.h resolving to the contaminated ../inc copy while
// SharedEnv.h's angle-include resolved to the pristine one) is fixed by vendoring
// the pristine v3.1.0 inc/Plan.h (MANIFEST-pinned), so BOTH includes now resolve
// to the one pristine ActionModel.h.
//
// It pins the finding-4 exit end to end IN PRODUCTION CODE:
//   1. the bridge publishes a generation stamped with the full source identity
//      (tick, assignment generation, public-plan digest over the EXACT rows it
//      wrote into the framework Plan);
//   2. controller_process_new_plan VERIFIES the received Plan& against that claim:
//      a TAMPERED Plan (not the one the bridge published) is rejected fail-safe --
//      nothing is staged;
//   3. the GENUINE Plan is adopted and its prefix becomes the staged residual;
//   4. the schedule the bridge patched is accepted by the pristine TaskManager
//      with ZERO schedule errors (R1 continuity through the literal path).
#include <chrono>
#include <cstdio>
#include <list>
#include <vector>

#include "TaskManager.h"  // PRISTINE (pristine inc is first on the include path)
#include "Plan.h"         // PRISTINE (vendored v3.1.0; single ActionModel.h)
#include "SharedEnv.h"

#include "integration/framework_bridge_entry.h"

// ---- no-op Logger sink (I/O double; the SUT is the validator, not the log) -----
Logger::Logger(std::string, int) {}
void Logger::log_info(std::string) {}
void Logger::log_info(std::string, int) {}
void Logger::log_fatal(std::string) {}
void Logger::log_fatal(std::string, int) {}
void Logger::log_warning(std::string) {}
void Logger::log_warning(std::string, int) {}
void Logger::flush() {}

using atlas::integration::controller_initialize;
using atlas::integration::controller_plan;
using atlas::integration::controller_process_new_plan;
using atlas::integration::controller_schedule;

namespace {

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "literal_bridge_identity: FAIL: %s\n", what);
    }
}

}  // namespace

int main() {
    // ---- fabricated framework environment: 1x8 corridor, one robot, one task ---
    SharedEnvironment env;
    env.num_of_agents = 1;
    env.rows = 1;
    env.cols = 8;
    env.map.assign(8, 0);
    env.max_counter = 3;
    env.action_time = 250;
    env.min_planner_communication_time = 250;
    env.curr_timestep = 0;
    env.system_timestep = 0;
    // Robot 0 at cell 0 facing east (orientation 0), at an action boundary.
    env.system_states = {State(0, 0, 0, env.max_counter)};
    env.curr_states = env.system_states;
    env.start_states = env.system_states;
    Task t(0, std::list<int>{5}, /*t_revealed=*/0);
    t.agent_assigned = -1;
    t.idx_next_loc = 0;
    t.t_completed = -1;
    env.task_pool.emplace(0, t);
    env.curr_task_schedule = {-1};
    env.staged_actions = {{}};
    env.plan_start_time = std::chrono::steady_clock::now();

    // The pristine validator mirroring the same episode (template task 0 -> {5}).
    std::vector<std::list<int>> templ = {{5}};
    Logger lg("/dev/null");
    TaskManager tm(templ, /*num_of_agents=*/1);
    tm.set_logger(&lg);
    tm.set_num_tasks_reveal(1.0f);
    tm.reveal_tasks(0);

    // ---- literal bridge: initialize + schedule ---------------------------------
    controller_initialize(&env, /*preprocess_limit=*/1000);
    std::vector<int> live = {-1};
    controller_schedule(&env, /*time_limit=*/1000, live);
    check(live == (std::vector<int>{0}),
          "literal: the guarded patch assigned task 0 to the free robot");

    // Framework acceptance of exactly the patched vector: ZERO schedule errors.
    tm.set_task_assignment(live, 0);
    check(tm.get_number_errors() == 0,
          "literal: pristine TaskManager accepts the patched schedule, zero errors");

    // Mirror the acceptance into the fabricated env (as the framework does).
    env.curr_task_schedule = live;
    env.task_pool.at(0).agent_assigned = 0;

    // ---- literal bridge: plan (publishes the identity-stamped generation) ------
    env.plan_start_time = std::chrono::steady_clock::now();
    Plan plan;
    controller_plan(&env, /*time_limit=*/1000, plan);
    check(static_cast<int>(plan.actions.size()) == 1,
          "literal: plan carries one row per robot");
    // P10c: the public row is the planner's SCHEDULE -- its waits included, at their
    // true slots -- because that is the framework's own contract (the reference planner
    // emits W in plan.actions and its executor strips it only when appending to the
    // staged queue). The row must still carry the routed robot's motion.
    bool row_has_fw = false;
    for (Action a : plan.actions[0]) {
        if (a == Action::FW) row_has_fw = true;
    }
    check(row_has_fw, "literal: the routed robot's public row carries its FW");

    // ---- TAMPERED Plan: the identity check must reject (nothing staged) --------
    Plan forged = plan;
    forged.actions[0].push_back(Action::CR);  // rows differ from the published claim
    std::vector<std::vector<Action>> staged = {{}};
    std::vector<State> predicted;
    controller_process_new_plan(&env, /*sync_limit=*/1000, forged, staged, predicted);
    check(staged[0].empty(),
          "literal FINDING 4: a Plan that is NOT the published one is rejected -- "
          "nothing staged");

    // ---- GENUINE Plan: verified against the claim and adopted ------------------
    controller_process_new_plan(&env, /*sync_limit=*/1000, plan, staged, predicted);
    check(!staged[0].empty(),
          "literal FINDING 4: the genuine published Plan is adopted");
    // The staged queue is the MOTION subsequence of the published row -- one plan, two
    // artefacts. And the PRISTINE VALIDATOR, the one the real simulator runs, must accept
    // that pairing: a public Plan carrying waits, and a motion-only staged writeback.
    std::vector<Action> want;
    for (Action a : plan.actions[0]) {
        if (a != Action::W && a != Action::NA) want.push_back(a);
    }
    check(staged[0] == want,
          "literal: the staged residual is normalize(the published schedule)");

    // And the PRISTINE VALIDATOR accepts this pairing -- a public Plan carrying waits
    // against a motion-only staged writeback. That is not asserted with a copy of the
    // validator here; it is asserted by the REAL one, on every run: Simulator.h sets
    // executor_validation = true by default, and src/Simulator.cpp THROWS
    // ("Executor returned invalid staged actions") the moment a writeback is not a prefix
    // of normalize(previous) ++ normalize(planned). A completed episode with zero planner
    // errors IS the validator's verdict, and it is taken on the evaluation host.
    std::vector<Action> reconstructed;
    for (Action a : plan.actions[0]) {
        if (a != Action::W && a != Action::NA) reconstructed.push_back(a);
    }
    check(staged[0] == reconstructed,
          "literal P10c: the writeback is exactly normalize(the published schedule) -- "
          "which is what the real simulator's validator checks for");

    std::fprintf(stderr, "literal_bridge_identity: %d checks, %d failures\n",
                 g_checks, g_fail);
    return g_fail == 0 ? 0 : 1;
}
