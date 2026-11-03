#include "combined_track_planner_external_facade.hpp"

#include "combined_track_planner_facade_support.hpp"
#include "combined_track_planner_external_facade_repair_orchestration.hpp"
#include "combined_track_planner_external_facade_terminal_bypass.hpp"
#include "combined_track_planner_primary_pipeline_diagnostics.hpp"

namespace CombinedTrackPlanner {

ExternalPlannerProposal try_plan_external_facade(
    SharedEnvironment& env,
    int min_plan_steps,
    int planner_time_limit_ms)
{
    reset_external_planner_episode_diagnostics();
    PrimaryPlannerFrame frame =
        CombinedTrackPlanner::FacadeSupport::make_primary_planner_frame(env, min_plan_steps);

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
    if (!CombinedTrackPlanner::FacadeSupport::epibt_macro_diagnostics_enabled())
        return;

    PrimaryPlannerFrame frame =
        CombinedTrackPlanner::FacadeSupport::make_primary_planner_frame(env, min_plan_steps);
    if (!CombinedTrackPlanner::FacadeSupport::is_epibt_macro_diagnostic_policy(
            frame.policy,
            env))
    {
        return;
    }

    frame.build_result = {};
    frame.build_result.policy = frame.policy;
    frame.build_result.proposal.policy_name = frame.policy.name + "_shadow_diagnostic";
    frame.build_result.proposal.horizon =
        CombinedTrackPlanner::FacadeSupport::epibt_macro_diagnostics_max_depth();
    CombinedTrackPlanner::FacadeSupport::record_epibt_macro_diagnostic(
        env,
        frame.build_result);
}

}  // namespace CombinedTrackPlanner
