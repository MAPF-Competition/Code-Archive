#include "Entry.h"
#include "Tasks.h"
#include "utils.h"
#include "heuristics.h"

// Strategy includes
#include "AlgoConfig.h"
#include "executors/IExecutorStrategy.h"
#include "executors/BaselineTPG.h"
#include "executors/BTPG.h"
#include "executors/ChainPushMCP.h"
#include "executors/PredictiveGO.h"
#include "executors/GuidedChainPush.h"
#include "schedulers/ISchedulerStrategy.h"
#include "schedulers/GreedyNearest.h"
#include "schedulers/BatchPriority.h"
#include "schedulers/SAScheduler.h"
#include "schedulers/FlowAware.h"
#include "planners/IPlannerStrategy.h"
#include "planners/DefaultPIBT.h"
#include "planners/GuidedPIBT.h"

static IExecutorStrategy* create_executor(const std::string& name) {
    if (name == "btpg") return new BTPG();
    if (name == "chainpush") return new ChainPushMCP();
    if (name == "predictive") return new PredictiveGO();
    if (name == "guided") return new GuidedChainPush();
    return new BaselineTPG();
}

static ISchedulerStrategy* create_scheduler(const std::string& name) {
    if (name == "batch") return new BatchPriority();
    if (name == "sa") return new SAScheduler();
    if (name == "flowaware") return new FlowAware();
    return new GreedyNearest();
}

static IPlannerStrategy* create_planner(const std::string& name) {
    if (name == "guided") return new GuidedPIBT();
    return new DefaultPIBT();
}

void Entry::initialize(int preprocess_time_limit)
{
    // Load algorithm config — use "auto" for per-map selection
    AlgoConfig cfg = AlgoConfig::load();
    if (cfg.executor == "auto" || cfg.scheduler == "auto" || cfg.planner == "auto")
    {
        cfg = AlgoConfig::auto_select(env);
    }

    // Create strategies
    executor_strategy = create_executor(cfg.executor);
    scheduler_strategy = create_scheduler(cfg.scheduler);
    planner_strategy = create_planner(cfg.planner);

    // Initialize scheduler strategy (uses half the time)
    scheduler_strategy->initialize(env, preprocess_time_limit);

    // Initialize planner strategy (uses remaining time)
    planner_strategy->initialize(env, preprocess_time_limit);

    // Initialize executor strategy
    executor_strategy->initialize(env, preprocess_time_limit);

    // Wire guidance graph from planner to executor if both are "guided"
    auto* guided_planner = dynamic_cast<GuidedPIBT*>(planner_strategy);
    auto* guided_executor = dynamic_cast<GuidedChainPush*>(executor_strategy);
    if (guided_planner && guided_executor)
    {
        guided_executor->set_guidance(&guided_planner->get_guidance());
    }
}

void Entry::compute(int time_limit, Plan & plan, std::vector<int> & proposed_schedule)
{
    // Use scheduler strategy
    scheduler_strategy->plan(env, time_limit, proposed_schedule);

    // Update goal locations
    update_goal_locations(proposed_schedule);

    // Use planner strategy
    planner_strategy->plan(env, time_limit, plan);
}

// Set the next goal locations for each agent based on the proposed schedule
void Entry::update_goal_locations(std::vector<int> & proposed_schedule)
{
    env->curr_task_schedule = proposed_schedule;

    for (size_t i = 0; i < proposed_schedule.size(); i++)
    {
        env->goal_locations[i].clear();
        int t_id = proposed_schedule[i];
        if (t_id == -1)
            continue;

        int i_loc = env->task_pool[t_id].idx_next_loc;
        env->goal_locations[i].push_back({env->task_pool[t_id].locations.at(i_loc), env->task_pool[t_id].t_revealed});
    }
}
