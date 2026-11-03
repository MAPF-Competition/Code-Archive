#include "Executor.h"
#include "SotaContext.h"
#include "SotaExecutor.h"
#include "Metrics.h"
#include "default_executor.h"
#include "lorr_online.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <string>

namespace {

bool env_flag_enabled(const char* name)
{
    const char* value = std::getenv(name);
    if (!value) return false;
    std::string v(value);
    std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c){ return static_cast<char>(std::tolower(c)); });
    return v == "1" || v == "true" || v == "yes" || v == "on";
}

bool sota_executor_enabled()
{
    if (env_flag_enabled("LORR_SOTA_DISABLE")) return false;
    if (env_flag_enabled("LORR_SOTA_EXECUTOR_DISABLE")) return false;
    return env_flag_enabled("LORR_SOTA_EXECUTOR_ENABLE");
}

} // namespace

void Executor::initialize(int preprocess_time_limit)
{
    lorr_metrics::ScopedTimer metrics_timer;
    const bool attempted_sillm = sillm::onlineEnabled();
    if (attempted_sillm && sillm::onlineExecutorInitialize(env, preprocess_time_limit))
    {
        lorr_metrics::record_runtime("executor", "initialize", env, metrics_timer.elapsed_us(), false, true, false, false);
        return;
    }
    if (attempted_sillm) lorr_metrics::record_fallback("executor", "sillm", "default_or_sota", env);

    const bool use_sota_executor = sota_executor_enabled();
    if (use_sota_executor)
    {
        sota::SotaExecutor sota_executor;
        sota_executor.initialize(preprocess_time_limit, env);
    }
    DefaultPlanner::execute_initialize(preprocess_time_limit, env);
    lorr_metrics::record_runtime("executor", "initialize", env, metrics_timer.elapsed_us(), true, false, use_sota_executor, attempted_sillm || use_sota_executor);
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    lorr_metrics::ScopedTimer metrics_timer;
    const bool attempted_sillm = sillm::onlineEnabled();
    if (attempted_sillm)
    {
        vector<State> predicted;
        if (sillm::onlineProcessNewPlan(env, sync_time_limit, plan_struct, staged_actions, predicted))
        {
            lorr_metrics::record_process_new_plan("executor", "process_new_plan", env, plan_struct, staged_actions, predicted.size());
            lorr_metrics::record_runtime("executor", "process_new_plan", env, metrics_timer.elapsed_us(), false, true, false, false);
            return predicted;
        }
        lorr_metrics::record_fallback("executor", "sillm", "default_or_sota", env);
    }

    sota::SotaExecutor sota_executor;
    vector<State> predicted;
    const bool use_sota_executor = sota_executor_enabled();
    if (use_sota_executor)
    {
        auto context = sota::SotaContext::for_environment(env);
        sota::ScopedTimer timer(context.get(), sota::SotaComponent::ProcessNewPlan);
        if (sota_executor.process_new_plan(sync_time_limit, plan_struct, staged_actions, predicted, env))
        {
            sota_executor.observe_processed_plan(predicted, env);
            lorr_metrics::record_process_new_plan("executor", "process_new_plan", env, plan_struct, staged_actions, predicted.size());
            lorr_metrics::record_runtime("executor", "process_new_plan", env, metrics_timer.elapsed_us(), false, false, true, false);
            return predicted;
        }
        lorr_metrics::record_fallback("executor", "sota", "default", env);
    }
    {
        predicted = DefaultPlanner::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
    }
    if (use_sota_executor) sota_executor.observe_processed_plan(predicted, env);
    lorr_metrics::record_process_new_plan("executor", "process_new_plan", env, plan_struct, staged_actions, predicted.size());
    lorr_metrics::record_runtime("executor", "process_new_plan", env, metrics_timer.elapsed_us(), true, false, false, attempted_sillm || use_sota_executor);
    return predicted;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    lorr_metrics::ScopedTimer metrics_timer;
    const bool attempted_sillm = sillm::onlineEnabled();
    if (attempted_sillm && sillm::onlineNextCommand(env, exec_time_limit, agent_command))
    {
        lorr_metrics::record_commands("executor", "next_command", env, agent_command);
        lorr_metrics::record_runtime("executor", "next_command", env, metrics_timer.elapsed_us(), false, true, false, false);
        return;
    }
    if (attempted_sillm) lorr_metrics::record_fallback("executor", "sillm", "default_or_sota", env);

    sota::SotaExecutor sota_executor;
    const bool use_sota_executor = sota_executor_enabled();
    if (use_sota_executor)
    {
        auto context = sota::SotaContext::for_environment(env);
        sota::ScopedTimer timer(context.get(), sota::SotaComponent::Executor);
        if (sota_executor.next_command(exec_time_limit, agent_command, env))
        {
            sota_executor.observe_commands(agent_command, env);
            lorr_metrics::record_commands("executor", "next_command", env, agent_command);
            lorr_metrics::record_runtime("executor", "next_command", env, metrics_timer.elapsed_us(), false, false, true, false);
            return;
        }
        lorr_metrics::record_fallback("executor", "sota", "default", env);
    }
    {
        DefaultPlanner::execute_next_command(exec_time_limit, agent_command, env);
    }
    if (use_sota_executor) sota_executor.observe_commands(agent_command, env);
    lorr_metrics::record_commands("executor", "next_command", env, agent_command);
    lorr_metrics::record_runtime("executor", "next_command", env, metrics_timer.elapsed_us(), true, false, false, attempted_sillm || use_sota_executor);
}
