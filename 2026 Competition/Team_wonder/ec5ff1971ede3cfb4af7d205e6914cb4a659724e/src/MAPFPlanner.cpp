#include <chrono>
#include <random>

#include <Entry.h>

// Default planner headers
#include "planner.h"
#include "const.h"

// #include "MAPFPlanner.h"
// #include "MAPFPlannerWarehouse.h"
// #include "MAPFPlannerEPIBT.h"

using namespace std;

// namespace {

// bool use_warehouse_planner(const SharedEnvironment* env)
// {
//     return env != nullptr && !env->map_name.empty() && env->map_name[0] == 'w';
// }

// bool use_epibt_planner(const SharedEnvironment* env)
// {
//     return env != nullptr && !env->map_name.empty() && (env->map_name[0] == 'o');
// }

// } // namespace

MAPFPlanner::MAPFPlanner(SharedEnvironment* env): env(env)
{
}

MAPFPlanner::MAPFPlanner()
{
    env = new SharedEnvironment();
}

MAPFPlanner::~MAPFPlanner()
{
    // warehouse_planner.reset();
    // epibt_planner.reset();
    delete env;
}

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    // if (use_warehouse_planner(env)) {
    //     warehouse_planner = std::make_unique<MAPFPlannerWarehouse>(env);
    //     warehouse_planner->initialize(preprocess_time_limit);
    //     return;
    // }

    // if (use_epibt_planner(env)) {
    //     epibt_planner = std::make_unique<MAPFPlannerEPIBT>(env);
    //     epibt_planner->initialize(preprocess_time_limit);
    //     return;
    // }

    // warehouse_planner.reset();
    // epibt_planner.reset();
    int limit = preprocess_time_limit
                - std::chrono::duration_cast<milliseconds>(
                      std::chrono::steady_clock::now() - env->plan_start_time).count()
                - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::initialize(limit, env);
}

void MAPFPlanner::plan(int time_limit, Plan& plan)
{
    // if (use_warehouse_planner(env)) {
    //     if (warehouse_planner == nullptr) {
    //         warehouse_planner = std::make_unique<MAPFPlannerWarehouse>(env);
    //         warehouse_planner->initialize(time_limit);
    //     }
    //     warehouse_planner->plan(time_limit, plan);
    //     return;
    // }

    // if (use_epibt_planner(env)) {
    //     if (epibt_planner == nullptr) {
    //         epibt_planner = std::make_unique<MAPFPlannerEPIBT>(env);
    //         epibt_planner->initialize(time_limit);
    //     }
    //     epibt_planner->plan(time_limit, plan);
    //     return;
    // }

    int limit = time_limit
                - std::chrono::duration_cast<milliseconds>(
                      std::chrono::steady_clock::now() - env->plan_start_time).count()
                - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    int min_plan_steps = (int)(env->min_planner_communication_time / (env->action_time * env->max_counter)) + 1;
    DefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);
}
