#include <Entry.h>
#include <random>

// default planner includes
#include <AshUtils.hpp>

#include <ash/common/AshError.hpp>
#include <ash/common/PrintableCollection.hpp>
#include <ash/common/Types.hpp>
#include <ash/precomputation/ConnectedComponentsSearch.hpp>
#include <ash/thread_pool/ThreadPool.hpp>

#include "const.h"
#include "planner.h"

namespace {
void convertToLorrPlan(const ash::Plan& ashPlan, std::vector<::Action>& lorrPlan)
{
    lorrPlan.resize(ashPlan.size());
    for (size_t i = 0; i < ashPlan.size(); ++i)
    {
        switch (ashPlan[i])
        {
            case ash::Action::WAIT:
                lorrPlan[i] = ::Action::W;
                break;
            case ash::Action::MOVE_FORWARD:
                lorrPlan[i] = ::Action::FW;
                break;
            case ash::Action::ROTATE_LEFT:
                lorrPlan[i] = ::Action::CCR;
                break;
            case ash::Action::ROTATE_RIGHT:
                lorrPlan[i] = ::Action::CR;
                break;
            case ash::Action::MOVE_EAST:
            case ash::Action::MOVE_SOUTH:
            case ash::Action::MOVE_WEST:
            case ash::Action::MOVE_NORTH:
                ASH_TERMINATE_UNLESS(false, "Invalid action");
        }
    }
}
}

/**
 * Initialises the MAPF planner with a given time limit for preprocessing.
 *
 * This function call the planner initialize function with a time limit fore preprocessing.
 *
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 */
void MAPFPlanner::initialize(int preprocess_time_limit)
{
    if (env->map_name == "random-64-64-10.map")
    {
        // use the remaining entry time limit (after task scheduling) for path planning,
        // -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
        int limit = preprocess_time_limit
                  - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now()
                                                             - env->plan_start_time)
                        .count()
                  - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
        DefaultPlanner::initialize(limit, env);
    }
    else
    {
        ash::Initialization& initialization = ash::Initialization::instance(*env);
        _algorithm = std::make_unique<ash::traffic_planner::Algorithm>(*initialization.map,
                                                                       initialization.plannerConfig,
                                                                       *initialization.heuristic);
    }
}

/**
 * Plans a path using default planner
 *
 * This function performs path planning within the timelimit given, and call the plan function in
 * default planner. The planned actions are output to the provided actions vector.
 *
 * @param time_limit The time limit allocated for planning (in milliseconds).
 * @param actions A reference to a vector that will be populated with the planned actions (next
 * action for each agent).
 */
void MAPFPlanner::plan(int time_limit, Plan& plan)
{
    if (env->map_name == "random-64-64-10.map")
    {
        // use the remaining time after task schedule for path planning,
        // -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
        int limit = time_limit
                  - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now()
                                                             - env->plan_start_time)
                        .count()
                  - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

        int min_plan_steps =
            (int)(env->min_planner_communication_time / (env->action_time * env->max_counter)) + 1;
        DefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);
        return;
    }
    else
    {
        plan.actions.resize(env->num_of_agents);

        ash::State& state = ash::State::getUpdatedState(*env, ash::Caller::PATH_PLANNER);
        auto& agents = state.agents;

        _algorithm->schedule(agents);

        for (ash::AgentId agentId = 0; agentId < env->num_of_agents; ++agentId)
        {
            convertToLorrPlan(agents[agentId].currentPlan, plan.actions[agentId]);
        }

        std::cout << "Path planner: " << _algorithm->getElapsedSeconds() << " seconds" << std::endl;
    }
}
