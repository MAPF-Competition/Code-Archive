#include "CandidateConfig.h"
#include "CandidateScheduler.h"

#include <cassert>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {

void clear_candidate_env()
{
    unsetenv("LORR_CANDIDATE");
    unsetenv("LORR_SCHED_K");
    unsetenv("LORR_SCHED_MAX_MS");
    unsetenv("LORR_SCHED_ENABLE_SWAP");
    unsetenv("LORR_SCHED_MIN_IMPROVEMENT");
    unsetenv("LORR_TIME_BUDGET_MS");
    unsetenv("LORR_TIME_BUDGET_SCHED_MS");
    unsetenv("LORR_TIME_BUDGET_VARIANT");
    unsetenv("LORR_DOMAIN_GUARD_ENABLE");
    unsetenv("LORR_DOMAIN_GUARD_DISABLE");
    unsetenv("LORR_DOMAIN_GUARD_ALLOW_DOMAINS");
    unsetenv("LORR_DOMAIN_GUARD_MIN_AGENTS");
    unsetenv("LORR_DOMAIN_GUARD_MAX_AGENTS");
}

Task make_task(int task_id, int loc, int revealed = 0)
{
    Task task;
    task.task_id = task_id;
    task.t_revealed = revealed;
    task.t_completed = -1;
    task.agent_assigned = -1;
    task.idx_next_loc = 0;
    task.locations.push_back(loc);
    return task;
}

SharedEnvironment make_env()
{
    SharedEnvironment env;
    env.num_of_agents = 2;
    env.rows = 5;
    env.cols = 5;
    env.map_name = "maze-32-32-2-test";
    env.map.assign(25, 0);
    env.curr_timestep = 10;
    env.system_timestep = 10;
    env.max_counter = 5;
    env.min_planner_communication_time = 250;
    env.delay_event_distribution = "bernoulli";
    env.delay_time_distribution = "uniform";
    env.curr_states = {State(0, 10, 0, 5), State(20, 10, 0, 5)};
    env.system_states = env.curr_states;
    env.curr_task_schedule = {-1, -1};
    env.new_freeagents = {0, 1};
    env.plan_start_time = std::chrono::steady_clock::now();
    env.task_pool[0] = make_task(0, 24);
    env.task_pool[1] = make_task(1, 1);
    return env;
}

} // namespace

int main()
{
    using namespace lorr_candidate;

    clear_candidate_env();
    CandidateConfig base = load_candidate_config_from_env();
    assert(base.kind == CandidateKind::Baseline);
    assert(!base.scheduler_fast_v1());
    assert(!base.time_budget_v1());

    setenv("LORR_CANDIDATE", "scheduler_fast_v1", 1);
    setenv("LORR_SCHED_K", "7", 1);
    setenv("LORR_SCHED_MAX_MS", "11", 1);
    setenv("LORR_SCHED_ENABLE_SWAP", "1", 1);
    CandidateConfig sched = load_candidate_config_from_env();
    assert(sched.scheduler_fast_v1());
    assert(sched.sched_k == 7);
    assert(sched.sched_max_ms == 11);
    assert(sched.sched_enable_swap);
    assert(!sched.domain_guard_enabled);

    SharedEnvironment env = make_env();
    setenv("LORR_DOMAIN_GUARD_ENABLE", "1", 1);
    sched = load_candidate_config_from_env();
    DomainGuardDecision guard = domain_guard_v1(&env, sched);
    assert(!guard.candidate_enabled);
    assert(guard.reason == "domain_guard:low_evidence_bucket");

    setenv("LORR_DOMAIN_GUARD_ALLOW_DOMAINS", "maze", 1);
    sched = load_candidate_config_from_env();
    guard = domain_guard_v1(&env, sched);
    assert(guard.candidate_enabled);
    assert(guard.reason == "domain_guard:enabled:maze");

    env.map_name = "unrecognized-map";
    guard = domain_guard_v1(&env, sched);
    assert(!guard.candidate_enabled);
    assert(guard.reason == "domain_guard:unknown_domain");
    env.map_name = "maze-32-32-2-test";

    env.map_name = "Paris_1_256.map";
    setenv("LORR_DOMAIN_GUARD_ALLOW_DOMAINS", "city", 1);
    sched = load_candidate_config_from_env();
    guard = domain_guard_v1(&env, sched);
    assert(guard.candidate_enabled);
    assert(guard.domain == "city");
    env.map_name = "maze-32-32-2-test";
    setenv("LORR_DOMAIN_GUARD_ALLOW_DOMAINS", "maze", 1);
    sched = load_candidate_config_from_env();

    std::string reason;
    assert(scheduler_schedule_is_valid(&env, std::vector<int>{0, 1}, &reason));
    assert(!scheduler_schedule_is_valid(&env, std::vector<int>{0, 0}, &reason));
    assert(reason == "duplicate_task");

    env.task_pool[0].idx_next_loc = 1;
    env.task_pool[0].locations.push_back(24);
    env.task_pool[0].agent_assigned = 0;
    assert(!scheduler_schedule_is_valid(&env, std::vector<int>{-1, 0}, &reason));
    assert(reason == "opened_task_owner_mismatch");

    env = make_env();
    setenv("LORR_SCHED_MIN_IMPROVEMENT", "0", 1);
    sched = load_candidate_config_from_env();
    std::vector<int> candidate;
    SchedulerFastV1Result summary;
    bool used = scheduler_fast_v1_plan(sched, 100, &env, std::vector<int>{0, -1}, candidate, &summary);
    assert(used);
    assert(summary.used_candidate);
    assert(scheduler_schedule_is_valid(&env, candidate, &reason));
    assert(static_cast<int>(candidate.size()) == env.num_of_agents);
    assert(candidate[0] == 1 || candidate[1] == 1);

    clear_candidate_env();
    setenv("LORR_CANDIDATE", "time_budget_v1", 1);
    setenv("LORR_TIME_BUDGET_MS", "2", 1);
    CandidateConfig budget = load_candidate_config_from_env();
    assert(budget.time_budget_v1());
    assert(scheduler_time_limit_for_compute(50, budget) == 2);
    assert(scheduler_time_limit_for_compute(1, budget) == 1);

    clear_candidate_env();
    std::cout << "candidate_config_test passed\n";
    return 0;
}
