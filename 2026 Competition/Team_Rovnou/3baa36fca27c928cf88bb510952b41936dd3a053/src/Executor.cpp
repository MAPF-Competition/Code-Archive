#include "Executor.h"

#include <cstdlib>
#include <cstring>

// Atlas controller bridge (owner wiring). LORR_CONTROLLER=atlas selects the Atlas
// arm; unset/anything-else keeps the dp_fork arm untouched. Included after
// Executor.h so the framework value types are already visible to the bridge.
#include "integration/framework_bridge_entry.h"

#include "default_executor.h"
#include "DelayClock.h"
#include "SolverStats.h"
#include "TaskContext.h"
#include "TickDump.h"

// Combined-track fork of the default executor (delay-aware development
// line). Defaults ON; LORR_EXEC=default reverts to the organizer baseline.
// In the scheduler/executor tracks this file is replaced by the organizers,
// so the fork automatically deactivates there.
#include "dp_fork/default_executor.h"
#include "dp_fork/executor_stage_runtime.h"
#include "dp_fork/executor_stage_telemetry.h"
#include "dp_fork/exec_probe.h"
#include "atlas_tax_probe.h"

namespace {
bool use_fork_executor() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_EXEC");
        return !(p != nullptr && std::strcmp(p, "default") == 0);
    }();
    return v;
}

bool use_executor_stage_kernel() {
    static const bool enabled =
        DPFork::ExecutorStageRuntime::enabled_from_value(std::getenv(
            DPFork::ExecutorStageRuntime::kEnvironmentVariable));
    return enabled;
}
}  // namespace

void Executor::initialize(int preprocess_time_limit)
{
    if (atlas::integration::controller_is_atlas()) {
        atlas::integration::controller_initialize(env, preprocess_time_limit);
        return;
    }
    DelayClock::init(env->num_of_agents);
    if (use_fork_executor()) {
        DPFork::ExecutorStageTelemetry::initialize(
            use_executor_stage_kernel());
        DPFork::execute_initialize(preprocess_time_limit, env);
    } else {
        DefaultPlanner::execute_initialize(preprocess_time_limit, env);
    }
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    if (atlas::integration::controller_is_atlas()) {
        std::vector<State> predicted;
        atlas::integration::controller_process_new_plan(
            env, sync_time_limit, plan_struct, staged_actions, predicted);
        return predicted;
    }
    if (use_fork_executor()) {
        return DPFork::execute_process_new_plan(
            sync_time_limit, plan_struct, staged_actions, env,
            use_executor_stage_kernel());
    }
    return DefaultPlanner::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    if (atlas::integration::controller_is_atlas()) {
        atlas::integration::controller_next_command(env, exec_time_limit, agent_command);
        return;
    }
    // Freeze-streak bookkeeping: this is the only solver callback that runs
    // every tick with true states, so it feeds DelayClock for the
    // episode-granularity planner/scheduler threads.
    for (int i = 0; i < env->num_of_agents
            && i < static_cast<int>(env->system_states.size()); ++i) {
        DelayClock::observe(i, env->system_states[i].delay.inDelay);
    }

    if (use_fork_executor()) {
        DPFork::execute_next_command(exec_time_limit, agent_command, env);
    } else {
        DefaultPlanner::execute_next_command(exec_time_limit, agent_command, env);
    }

    // [ATLAS:TAX] P0.5 platoon-tax diagnostic (LORR_ATLAS_TAX, default OFF).
    // Measures the forwards the incumbent refuses that the official resolver
    // accepts. Reads `agent_command`, never writes it. OFF is one cached branch.
    if (AtlasTax::enabled()) AtlasTax::tick(env, agent_command);

    // [EXEC] per-tick GO/STOP + delay snapshot (LORR_EXEC_DUMP, default OFF):
    // rule-faithful executor visualization (tools/congest_viz.py --view executor).
    DPFork::ExecProbe::tick(env, agent_command);
    // [TRACE] microscope exec + ctx/blocker layers (LORR_TRACE_*, default OFF).
    DPFork::ExecProbe::trace_tick(env, agent_command);

#if ENABLE_TICK_DUMP
    const TaskContext::TickTaskContext task_ctx =
        TaskContext::build_tick_task_context(env);
    TickDump::emit(env->system_timestep, env->rows, env->cols,
                   env->system_states, agent_command, env->goal_locations,
                   env->curr_task_schedule, task_ctx.dist_to_goal,
                   task_ctx.t_revealed, task_ctx.task_queue_count,
                   task_ctx.task_assigned_count, task_ctx.task_dist_sum,
                   task_ctx.queued_goals, task_ctx.task_phase);
    SolverStats::emit(env->system_timestep, TickDump::stream());
#endif
}
