#include <random>
#include <Entry.h>

//my default planner includes
// #include "my_planner.h"
// #include "my_const.h"
// #include "my_utils.h"

//default planner includes
#include "planner.h"
#include "const.h"

/**
 * Initialises the MAPF planner with a given time limit for preprocessing.
 * 
 * This function call the planner initialize function with a time limit fore preprocessing.
 * 
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 */
void MAPFPlanner::initialize(int preprocess_time_limit)
{
    cout << " Planner initialization starting at env->system_timestep " << env->system_timestep << endl;
    // use the remaining entry time limit (after task scheduling) for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;


    if (env->map_name == "Boston_0_256.map") {city = true;} 
    if (env->map_name == "maze-32-32-2.map") {maze = true;} 
    if (env->map_name == "orz900d.map") {game = true;} 
    if (env->map_name == "random-64-64-10.map") {random = true;} 
    if (env->map_name == "room-64-64-16.map") {room = true;} 
    if (env->map_name == "scene_mp_2p_01.map") {iron = true;} 
    if (env->map_name == "warehouse_long_corridor_large.map") {whLarge = true;} 


    int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    if (city || game || random || whLarge) { DefaultPlanner::initialize(limit, env); }

    // int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - MyPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    // MyPlanner::initialize(limit, env);

    if (maze || room || iron) { pibtSimu.initialize(limit); }
    cout << " Planner initialization done at env->system_timestep " << env->system_timestep << endl;
    return;
}

/**
 * Plans a path using default planner
 * 
 * This function performs path planning within the timelimit given, and call the plan function in default planner.
 * The planned actions are output to the provided actions vector.
 * 
 * @param time_limit The time limit allocated for planning (in milliseconds).
 * @param actions A reference to a vector that will be populated with the planned actions (next action for each agent).
 */
void MAPFPlanner::plan(int time_limit, Plan & plan) 
{
    auto start {std::chrono::steady_clock::now()};

    // use the remaining time after task schedule for path planning, -PLANNER_TIMELIMIT_TOLERANCE for timing error tolerance;
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    // int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - MyPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    int min_plan_steps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;

    if (city || game || random || whLarge) { DefaultPlanner::plan(limit, plan.actions, env,min_plan_steps); }
    // MyPlanner::plan(limit, plan.actions, env,min_plan_steps);
    if (maze || room || iron) { pibtSimu.nextStep(limit, plan.actions); }

    auto end {std::chrono::steady_clock::now()};
    auto duration {std::chrono::duration_cast<std::chrono::milliseconds>(end - start)};

    std::cout << "**---- Planning at timestep " << env->system_timestep << " took " << duration.count() << " ms -----**\n";
    // cout << " Planner finished at env->system_timestep " << env->system_timestep << endl;
    return;
}

void MAPFPlanner::setMaputils(MapUtils* schMaputils, MapUtils* ordMaputils, MapUtils* planMaputils) {
    pibtSimu.setMaputils(schMaputils, ordMaputils, planMaputils); 
    // MyPlanner::setMaputils(schMaputils, ordMaputils, planMaputils); 
    cout << " Planner setMaputils done at env->system_timestep " << env->system_timestep << endl;
} 

