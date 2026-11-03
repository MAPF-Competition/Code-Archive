#include "Executor.h"

#include "default_executor.h"
#include "maze/executor.hpp"
#include "maze/planner.hpp"
#include "room/executor.hpp"
#include "room/planner.hpp"
#include "warehouse/executor.hpp"
#include "warehouse/planner.hpp"
#include "iron/executor.hpp"
#include "iron/planner.hpp"
#include "game/executor.hpp"
#include "game/planner.hpp"
#include "random/executor.hpp"
#include "random/planner.hpp"
#include "city/executor.hpp"
#include "city/planner.hpp"

void Executor::initialize(int preprocess_time_limit)
{
    // window_size = (int)env->min_planner_communication_time / (env->action_time*env->max_counter) + 1; //calculate the window size based on the communication time limit and action execution time
    // previous_locations.resize(env->num_of_agents, -1);
    if (maze::handles(env)) { maze::execute_initialize(preprocess_time_limit, env); return; }
    if (room::handles(env)) { room::execute_initialize(preprocess_time_limit, env); return; }
    if (warehouse::handles(env)) { warehouse::execute_initialize(preprocess_time_limit, env); return; }
    if (iron::handles(env)) { iron::execute_initialize(preprocess_time_limit, env); return; }
    if (game::handles(env)) { game::execute_initialize(preprocess_time_limit, env); return; }
    if (random_map::handles(env)) { random_map::execute_initialize(preprocess_time_limit, env); return; }
    if (city_map::handles(env)) { city_map::execute_initialize(preprocess_time_limit, env); return; }
    DefaultPlanner::execute_initialize(preprocess_time_limit, env);
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    if (maze::handles(env))
        return maze::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
    if (room::handles(env))
        return room::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
    if (warehouse::handles(env))
        return warehouse::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
    if (iron::handles(env))
        return iron::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
    if (game::handles(env))
        return game::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
    if (random_map::handles(env))
        return random_map::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
    if (city_map::handles(env))
        return city_map::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
    return DefaultPlanner::execute_process_new_plan(sync_time_limit, plan_struct, staged_actions, env);
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    if (maze::handles(env)) { maze::execute_next_command(exec_time_limit, agent_command, env); return; }
    if (room::handles(env)) { room::execute_next_command(exec_time_limit, agent_command, env); return; }
    if (warehouse::handles(env)) { warehouse::execute_next_command(exec_time_limit, agent_command, env); return; }
    if (iron::handles(env)) { iron::execute_next_command(exec_time_limit, agent_command, env); return; }
    if (game::handles(env)) { game::execute_next_command(exec_time_limit, agent_command, env); return; }
    if (random_map::handles(env)) { random_map::execute_next_command(exec_time_limit, agent_command, env); return; }
    if (city_map::handles(env)) { city_map::execute_next_command(exec_time_limit, agent_command, env); return; }

    DefaultPlanner::execute_next_command(exec_time_limit, agent_command, env);
}
