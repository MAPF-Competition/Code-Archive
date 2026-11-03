#include "TaskScheduler.h"

#include "SotaContext.h"
#include "SotaScheduler.h"
#include "Metrics.h"
#include "CandidateConfig.h"
#include "CandidateScheduler.h"

#include "scheduler.h"
#include "const.h"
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

bool sota_scheduler_enabled()
{
    if (env_flag_enabled("LORR_SOTA_DISABLE")) return false;
    if (env_flag_enabled("LORR_SOTA_SCHEDULER_DISABLE")) return false;
    return env_flag_enabled("LORR_SOTA_SCHEDULER_ENABLE");
}

int default_scheduler_limit(int time_limit, const lorr_candidate::CandidateConfig& candidate_config)
{
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    if (limit < 0) limit = 0;
    return lorr_candidate::scheduler_time_limit_for_compute(limit, candidate_config);
}

} // namespace

void TaskScheduler::initialize(int preprocess_time_limit)
{
    lorr_metrics::ScopedTimer metrics_timer;
    const bool attempted_sillm = sillm::onlineEnabled();
    if (attempted_sillm && sillm::onlineSchedulerInitialize(env, preprocess_time_limit))
    {
        lorr_metrics::record_runtime("scheduler", "initialize", env, metrics_timer.elapsed_us(), false, true, false, false);
        return;
    }
    if (attempted_sillm) lorr_metrics::record_fallback("scheduler", "sillm", "default_or_sota", env);

    const bool use_sota_scheduler = sota_scheduler_enabled();
    if (use_sota_scheduler)
    {
        sota::SotaScheduler sota_scheduler;
        sota_scheduler.initialize(preprocess_time_limit, env);
    }

    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    if (limit < 0) limit = 0;
    DefaultPlanner::schedule_initialize(limit, env);
    lorr_metrics::record_runtime("scheduler", "initialize", env, metrics_timer.elapsed_us(), true, false, use_sota_scheduler, attempted_sillm || use_sota_scheduler);
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    lorr_metrics::ScopedTimer metrics_timer;
    const lorr_candidate::CandidateConfig candidate_config = lorr_candidate::load_candidate_config_from_env();
    const bool attempted_sillm = sillm::onlineEnabled();
    if (attempted_sillm && sillm::onlineSchedule(env, time_limit, proposed_schedule))
    {
        lorr_metrics::record_schedule("scheduler", "plan", env, proposed_schedule);
        lorr_metrics::record_runtime("scheduler", "plan", env, metrics_timer.elapsed_us(), false, true, false, false);
        return;
    }
    if (attempted_sillm) lorr_metrics::record_fallback("scheduler", "sillm", "default_or_sota", env);

    sota::SotaScheduler sota_scheduler;
    const bool use_sota_scheduler = sota_scheduler_enabled();

    if (candidate_config.scheduler_fast_v1() && !use_sota_scheduler && !attempted_sillm)
    {
        lorr_candidate::DomainGuardDecision guard;
        guard.candidate_enabled = true;
        guard.reason = "domain_guard:not_requested";
        if (candidate_config.domain_guard_enabled)
            guard = lorr_candidate::domain_guard_v1(env, candidate_config);

        if (candidate_config.domain_guard_enabled)
            lorr_metrics::record_fallback("scheduler", guard.reason.c_str(), guard.candidate_enabled ? "scheduler_fast_v1" : "default", env);

        if (!guard.candidate_enabled)
        {
            if (!candidate_config.domain_guard_enabled)
                lorr_metrics::record_fallback("scheduler", guard.reason.c_str(), "default", env);
        }
        else
        {
            // Baseline-first safety: compute the default scheduler result before
            // attempting the candidate. The candidate must beat this concrete
            // fallback by the configured margin, otherwise the default result is
            // returned unchanged.
            std::vector<int> fallback_schedule = proposed_schedule;
            DefaultPlanner::schedule_plan(default_scheduler_limit(time_limit, candidate_config), fallback_schedule, env);

            std::vector<int> candidate_schedule = fallback_schedule;
            lorr_candidate::SchedulerFastV1Result candidate_result;
            if (lorr_candidate::scheduler_fast_v1_plan(candidate_config, time_limit, env, fallback_schedule, candidate_schedule, &candidate_result))
            {
                proposed_schedule.swap(candidate_schedule);
                lorr_metrics::record_schedule("scheduler", "plan", env, proposed_schedule);
                lorr_metrics::record_runtime("scheduler", "plan_scheduler_fast_v1", env, metrics_timer.elapsed_us(), false, false, false, false);
                return;
            }

            proposed_schedule.swap(fallback_schedule);
            const std::string reason = std::string("scheduler_fast_v1:") + candidate_result.reason;
            lorr_metrics::record_fallback("scheduler", reason.c_str(), "default", env);
            lorr_metrics::record_schedule("scheduler", "plan", env, proposed_schedule);
            lorr_metrics::record_runtime("scheduler", "plan", env, metrics_timer.elapsed_us(), true, false, false, true);
            return;
        }
    }

    if (use_sota_scheduler)
    {
        auto context = sota::SotaContext::for_environment(env);
        sota::ScopedTimer timer(context.get(), sota::SotaComponent::Scheduler);
        if (sota_scheduler.plan(time_limit, proposed_schedule, env))
        {
            sota_scheduler.observe_schedule(proposed_schedule, env);
            lorr_metrics::record_schedule("scheduler", "plan", env, proposed_schedule);
            lorr_metrics::record_runtime("scheduler", "plan", env, metrics_timer.elapsed_us(), false, false, true, false);
            return;
        }
        lorr_metrics::record_fallback("scheduler", "sota", "default", env);
    }

    {
        const int limit = default_scheduler_limit(time_limit, candidate_config);
        DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
    }

    if (candidate_config.kind == lorr_candidate::CandidateKind::Unknown)
    {
        const std::string reason = std::string("unknown_candidate:") + candidate_config.raw_candidate;
        lorr_metrics::record_fallback("scheduler", reason.c_str(), "default", env);
    }

    if (use_sota_scheduler) sota_scheduler.observe_schedule(proposed_schedule, env);
    lorr_metrics::record_schedule("scheduler", "plan", env, proposed_schedule);
    lorr_metrics::record_runtime("scheduler", "plan", env, metrics_timer.elapsed_us(), true, false, false, attempted_sillm || use_sota_scheduler);
}
