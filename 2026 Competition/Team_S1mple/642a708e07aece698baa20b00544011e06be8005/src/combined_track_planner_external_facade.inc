#include "combined_track_planner_external_facade_proposal_build.inc"

#include "combined_track_planner_external_facade_repair_orchestration.inc"

#include "combined_track_planner_external_facade_terminal_bypass.inc"

ExternalPlannerProposal try_plan_external_facade(
    SharedEnvironment& env,
    int min_plan_steps,
    int planner_time_limit_ms)
{
    reset_external_planner_episode_diagnostics();
    PrimaryPlannerFrame frame = make_primary_planner_frame(env, min_plan_steps);

    ExternalPlannerProposal proposal;
    if (try_handle_external_facade_terminal_bypass(
            env,
            min_plan_steps,
            frame,
            proposal))
    {
        return proposal;
    }

    return run_external_facade_repair_orchestration(
        env,
        min_plan_steps,
        planner_time_limit_ms,
        frame,
        std::move(proposal));
}

void run_epibt_macro_shadow_diagnostic(
    SharedEnvironment& env,
    int min_plan_steps)
{
    if (!epibt_macro_diagnostics_enabled())
        return;

    PrimaryPlannerFrame frame = make_primary_planner_frame(env, min_plan_steps);
    if (!is_epibt_macro_diagnostic_policy(frame.policy, env))
        return;

    frame.build_result = {};
    frame.build_result.policy = frame.policy;
    frame.build_result.proposal.policy_name = frame.policy.name + "_shadow_diagnostic";
    frame.build_result.proposal.horizon = epibt_macro_diagnostics_max_depth();
    record_epibt_macro_diagnostic(env, frame.build_result);
}
