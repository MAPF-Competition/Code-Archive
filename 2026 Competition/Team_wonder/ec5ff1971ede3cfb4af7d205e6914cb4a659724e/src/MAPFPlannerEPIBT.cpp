// #include "MAPFPlannerEPIBT.h"
// #include <Entry.h>
// #include "planner.h"
// #include "const.h"
// #include "utils.h"
// #include "heuristics.h"
// #include "flow.h"
// #include "search.h"
// #include "pibt.h"
// #include <chrono>
// #include <algorithm>
// #include <cstring>

// // ============================================================================
// // EPIBT: Enhanced Priority Inheritance with Backtracking
// //
// // Improvement over default PIBT: successor sorting considers turning cost.
// // Default PIBT sorts successors by h(loc, target), with tie-break on "prefer
// // moving forward". This ignores that some successors require turns (wasting
// // 1-2 timesteps), making them effectively worse than their h-value suggests.
// //
// // EPIBT adjusts the effective heuristic: h_eff = h + turn_penalty
// // where turn_penalty accounts for the time wasted turning before moving.
// // ============================================================================

// // Access DefaultPlanner's global variables (external linkage, defined in planner.cpp)
// namespace DefaultPlanner {
//     extern std::vector<int> decision; 
//     extern std::vector<int> prev_decision;
//     extern std::vector<double> p;
//     extern std::vector<State> prev_states;
//     extern std::vector<State> next_states;
//     extern std::vector<int> ids;
//     extern std::vector<double> p_copy;
//     extern std::vector<bool> occupied;
//     extern std::vector<DCR> decided;
//     extern std::vector<bool> checked;
//     extern std::vector<bool> require_guide_path;
//     extern std::vector<int> dummy_goals;
//     extern TrajLNS trajLNS;
//     extern std::mt19937 mt1;
// }

// namespace EPIBT {

// // ============================================================================
// // EPIBT v5: Turn-aware PIBT with arrival orientation cost
// // ============================================================================

// // Tunable parameters
// struct EPIBTParams {
//     int turn_cost_weight;   // multiplier for turn_cost at departure (1=original)
//     int wait_penalty;       // added to wait heuristic (1=original)
//     int arrival_turn_cost;  // penalty for needing to turn after arrival (0=off, 1=on)
// };

// // Room-150 params
// static EPIBTParams g_params = {
//     1,    // turn_cost_weight
//     2,    // wait_penalty
//     1     // arrival_turn_cost
// };

// // Get orientation needed to move from loc to next_loc. Returns -1 if not adjacent.
// inline int get_move_orientation(int loc, int next_loc, int cols) {
//     int diff = next_loc - loc;
//     if (diff == 1 && (loc % cols) + 1 < cols) return 0;   // east
//     if (diff == (int)cols) return 1;                        // south  
//     if (diff == -1 && (loc % cols) > 0) return 2;          // west
//     if (diff == -(int)cols) return 3;                       // north
//     return -1;
// }

// // Turning cost from current orientation to face a direction
// // Returns: 0 (already facing), 1 (90° turn), 2 (180° turn)
// inline int turn_cost(int curr_ori, int target_ori) {
//     if (curr_ori == target_ori) return 0;
//     int diff = (target_ori - curr_ori + 4) % 4;
//     return (diff <= 2) ? diff : 1;  // diff=3 is same as 1 turn (CCR instead of CR)
// }

// bool epibt_causal(int curr_id, int higher_id)
// {
//     using namespace DefaultPlanner;
    
//     assert(next_states[curr_id].location == -1);
//     int prev_loc = prev_states[curr_id].location;
//     int prev_ori = prev_states[curr_id].orientation;
//     int target = trajLNS.tasks.at(curr_id);
    
//     assert(prev_loc >= 0 && prev_loc < (int)trajLNS.env->map.size());
    
//     if (higher_id == -1) {
//         occupied[prev_loc] = true;
//     }
    
//     std::vector<int> neighbors;
//     getNeighborLocs(&(trajLNS.neighbors), neighbors, prev_loc);
    
//     struct EPIBT_C {
//         int location;
//         int effective_h;
//         bool is_forward;
//         int tie_breaker;
//     };
    
//     std::vector<EPIBT_C> successors;
//     successors.reserve(neighbors.size() + 1);
    
//     for (auto& neighbor : neighbors) {
//         assert(validateMove(prev_loc, neighbor, trajLNS.env));
        
//         int base_h = get_gp_h(trajLNS, curr_id, neighbor);
        
//         int move_ori = get_move_orientation(prev_loc, neighbor, trajLNS.env->cols);
//         int t_cost = 0;
//         bool is_forward = false;
//         if (move_ori != -1) {
//             t_cost = turn_cost(prev_ori, move_ori);
//             is_forward = (move_ori == prev_ori);
//         }
        
//         // Arrival orientation cost: after moving to neighbor facing move_ori,
//         // will we need to turn to continue toward the target?
//         int arrival_cost = 0;
//         if (g_params.arrival_turn_cost > 0 && neighbor != prev_loc && move_ori != -1) {
//             // Determine the best direction from neighbor toward target
//             int target = trajLNS.tasks.at(curr_id);
//             int target_dir = -1;
//             if (neighbor != target) {
//                 // Find which neighbor of `neighbor` has the lowest h toward target
//                 // This tells us the best direction to continue from neighbor
//                 std::vector<int> next_neighbors;
//                 getNeighborLocs(&(trajLNS.neighbors), next_neighbors, neighbor);
//                 int best_h = base_h; // h at neighbor
//                 int best_dir = -1;
//                 for (auto& nn : next_neighbors) {
//                     if (nn == prev_loc) continue; // don't go back
//                     int nn_h = get_gp_h(trajLNS, curr_id, nn);
//                     if (nn_h < best_h) {
//                         best_h = nn_h;
//                         best_dir = get_move_orientation(neighbor, nn, trajLNS.env->cols);
//                     }
//                 }
//                 if (best_dir != -1) {
//                     arrival_cost = turn_cost(move_ori, best_dir);
//                 }
//             }
//             // If neighbor == target, no arrival cost needed
//         }
        
//         // effective_h = base_h + departure turn_cost + arrival turn_cost
//         int effective_h = base_h + t_cost * g_params.turn_cost_weight 
//                          + arrival_cost * g_params.arrival_turn_cost;
        
//         successors.emplace_back(EPIBT_C{neighbor, effective_h, is_forward, rand()});
//     }
    
//     // Wait option with penalty
//     {
//         int wait_h = get_gp_h(trajLNS, curr_id, prev_loc);
//         successors.emplace_back(EPIBT_C{prev_loc, wait_h + g_params.wait_penalty, false, rand()});
//     }
    
//     // Sort by effective_h, tie-break on forward preference
//     std::sort(successors.begin(), successors.end(), 
//         [&](const EPIBT_C& a, const EPIBT_C& b) {
//             if (a.effective_h != b.effective_h) 
//                 return a.effective_h < b.effective_h;
//             if (a.is_forward && !b.is_forward) return true;
//             if (!a.is_forward && b.is_forward) return false;
//             return a.tie_breaker < b.tie_breaker;
//         });
    
//     for (auto& next : successors) {
//         if (occupied[next.location] && !(higher_id == -1 && prev_loc == next.location))
//             continue;
//         if (next.location == -1)
//             continue;
//         if (decision[next.location] != -1)
//             continue;
//         if (higher_id != -1 && prev_decision[next.location] == higher_id)
//             continue;
        
//         next_states.at(curr_id) = State(next.location, -1, -1);
//         decision.at(next.location) = curr_id;
        
//         if (prev_decision.at(next.location) != -1 && 
//             next_states.at(prev_decision.at(next.location)).location == -1) {
//             int lower_id = prev_decision.at(next.location);
//             if (!epibt_causal(lower_id, curr_id)) {
//                 continue;
//             }
//         }
        
//         return true;
//     }
    
//     next_states.at(curr_id) = State(prev_loc, -1, -1);
//     decision.at(prev_loc) = curr_id;
//     return false;
// }

// } // namespace EPIBT


// // ============================================================================
// // MAPFPlannerEPIBT - uses DefaultPlanner for init/flow, EPIBT for PIBT core
// // ============================================================================

// void MAPFPlannerEPIBT::initialize(int preprocess_time_limit)
// {
//     int limit = preprocess_time_limit - std::chrono::duration_cast<std::chrono::milliseconds>(
//         std::chrono::steady_clock::now() - env->plan_start_time).count() 
//         - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
//     DefaultPlanner::initialize(limit, env);
//     return;
// }

// void MAPFPlannerEPIBT::plan(int time_limit, Plan& plan) 
// {
//     using namespace DefaultPlanner;
    
//     int limit = time_limit - std::chrono::duration_cast<std::chrono::milliseconds>(
//         std::chrono::steady_clock::now() - env->plan_start_time).count() 
//         - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
//     int min_plan_steps = (int)(env->min_planner_communication_time /
//         (env->action_time * env->max_counter)) + 1;
    
//     plan.actions.clear();
//     if (env == nullptr || env->num_of_agents <= 0) return;
//     plan.actions.resize(env->num_of_agents);
//     if (min_plan_steps <= 0) return;

//     const auto episode_start = std::chrono::steady_clock::now();
//     const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, limit));
    
//     int pibt_time = PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
//     if (pibt_time <= 0) pibt_time = 1;
//     const int flow_budget_ms = std::max(0, limit - 
//         std::max(MIN_PIBT_TIME, pibt_time * min_plan_steps) - 
//         TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
//     TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

//     std::vector<double> local_priority = p;

//     const std::vector<State> original_states = env->start_states;
//     const int original_timestep = env->curr_timestep;
//     const std::vector<DCR> original_decided = decided;

//     decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));

//     // Dummy goals
//     if (env->curr_timestep == 0) {
//         dummy_goals.resize(env->num_of_agents);
//         for(int i=0; i<env->num_of_agents; i++) {
//             dummy_goals.at(i) = env->start_states.at(i).location;
//         }
//     }

//     // Setup episode state
//     prev_decision.clear();
//     prev_decision.resize(env->map.size(), -1);
//     for (int i = 0; i < env->num_of_agents; i++) {
//         if (std::chrono::steady_clock::now() < flow_end_time) {
//             for (size_t j = 0; j < env->goal_locations[i].size(); j++) {
//                 int goal_loc = env->goal_locations[i][j].first;
//                 if (trajLNS.heuristics.find(goal_loc) == trajLNS.heuristics.end() ||
//                     trajLNS.heuristics[goal_loc].empty()) {
//                     init_heuristic(trajLNS.heuristics[goal_loc], env, goal_loc);
//                 }
//             }
//         }
//         if (env->goal_locations[i].empty()) {
//             trajLNS.tasks[i] = dummy_goals.at(i);
//             local_priority[i] = p_copy[i];
//         } else {
//             trajLNS.tasks[i] = env->goal_locations[i].front().first;
//         }
//         require_guide_path[i] = false;
//         if (trajLNS.trajs[i].empty() || trajLNS.trajs[i].back() != trajLNS.tasks[i])
//             require_guide_path[i] = true;

//         assert(env->start_states[i].location >= 0);
//         prev_states[i] = env->start_states[i];
//         next_states[i] = State();
//         prev_decision[env->start_states[i].location] = i;
        
//         if (decided[i].loc == -1) {
//             decided[i].loc = env->start_states[i].location;
//             assert(decided[i].state == DONE::DONE);
//         }
//         if (prev_states[i].location == decided[i].loc) {
//             decided[i].state = DONE::DONE;
//         }
//         if (decided[i].state == DONE::NOT_DONE) {
//             decision.at(decided[i].loc) = i;
//             next_states[i] = State(decided[i].loc, -1, -1);
//         }
//         if (require_guide_path[i])
//             local_priority[i] = p_copy[i];
//         else if (!env->goal_locations[i].empty())
//             local_priority[i] = local_priority[i] + 1;
//         if (!env->goal_locations[i].empty() && 
//             trajLNS.neighbors[env->start_states[i].location].size() == 1) {
//             local_priority[i] = local_priority[i] + 10;
//         }
//     }

//     // Update guide paths
//     for (int i = 0; i < env->num_of_agents; i++) {
//         if (std::chrono::steady_clock::now() > flow_end_time) break;
//         if (require_guide_path[i]) {
//             std::vector<int> old_traj = trajLNS.trajs[i];
//             if (!trajLNS.trajs[i].empty()) remove_traj(trajLNS, i);
//             if (!update_traj(trajLNS, i, &flow_end_time)) {
//                 trajLNS.trajs[i] = old_traj;
//                 if (!old_traj.empty()) add_traj(trajLNS, i);
//                 break;
//             }
//         }
//     }
//     // Congestion-aware forced replan with detour limit
//     {
//         int forced = 0;
//         for (int i = 0; i < env->num_of_agents && forced < 5; i++) {
//             if (std::chrono::steady_clock::now() > flow_end_time) break;
//             if (require_guide_path[i]) continue;
//             if (trajLNS.trajs[i].size() <= 1) continue;
//             // Find max flow on this agent's guide path
//             int max_flow = 0;
//             for (size_t j = 1; j < trajLNS.trajs[i].size(); j++) {
//                 int prev_loc = trajLNS.trajs[i][j-1];
//                 int diff = trajLNS.trajs[i][j] - prev_loc;
//                 int d = DefaultPlanner::get_d(diff, trajLNS.env);
//                 if (d >= 0 && d < 4) {
//                     max_flow = std::max(max_flow, (int)trajLNS.flow[prev_loc].d[d]);
//                 }
//             }
//             if (max_flow < 8) continue;
//             size_t old_len = trajLNS.trajs[i].size();
//             std::vector<int> old_traj = trajLNS.trajs[i];
//             remove_traj(trajLNS, i);
//             if (!update_traj(trajLNS, i, &flow_end_time)) {
//                 trajLNS.trajs[i] = old_traj;
//                 add_traj(trajLNS, i);
//             } else {
//                 // Accept only if new path is not much longer (<=1.15x)
//                 if (trajLNS.trajs[i].size() <= old_len * 115 / 100) {
//                     forced++;
//                 } else {
//                     remove_traj(trajLNS, i);
//                     trajLNS.trajs[i] = old_traj;
//                     add_traj(trajLNS, i);
//                 }
//             }
//         }
//     }
//     std::unordered_set<int> updated;
//     frank_wolfe(trajLNS, updated, flow_end_time);

//     p = local_priority;

//     // ---- Run EPIBT steps ----
//     for (int step = 0; step < min_plan_steps; step++) {
//         if (std::chrono::steady_clock::now() >= episode_deadline) break;
        
//         if (step > 0) {
//             // Refresh step state
//             prev_decision.clear();
//             prev_decision.resize(env->map.size(), -1);
//             for (int i = 0; i < env->num_of_agents; i++) {
//                 if (env->goal_locations[i].empty()) {
//                     trajLNS.tasks[i] = dummy_goals.at(i);
//                     local_priority[i] = p_copy[i];
//                 } else {
//                     trajLNS.tasks[i] = env->goal_locations[i].front().first;
//                     local_priority[i] = local_priority[i] + 1;
//                 }
//                 assert(env->start_states[i].location >= 0);
//                 prev_states[i] = env->start_states[i];
//                 next_states[i] = State();
//                 prev_decision[env->start_states[i].location] = i;
//                 if (prev_states[i].location == decided[i].loc) {
//                     decided[i].state = DONE::DONE;
//                 }
//                 if (decided[i].state == DONE::NOT_DONE) {
//                     decision.at(decided[i].loc) = i;
//                     next_states[i] = State(decided[i].loc, -1, -1);
//                 }
//                 if (!env->goal_locations[i].empty() && 
//                     trajLNS.neighbors[env->start_states[i].location].size() == 1) {
//                     local_priority[i] = local_priority[i] + 10;
//                 }
//             }
//         }
        
//         // Sort agents by priority
//         std::sort(ids.begin(), ids.end(), [&](int a, int b) {
//             return local_priority.at(a) > local_priority.at(b);
//         });
//         std::fill(occupied.begin(), occupied.end(), false);
        
//         // Run EPIBT causal for each agent
//         for (int i : ids) {
//             if (decided[i].state == DONE::NOT_DONE) continue;
//             if (next_states[i].location == -1) {
//                 assert(prev_states[i].location >= 0 && prev_states[i].location < (int)env->map.size());
//                 EPIBT::epibt_causal(i, -1);
//             }
//         }
        
//         // Extract actions
//         std::vector<Action> one_step_actions(env->num_of_agents);
//         for (int id : ids) {
//             if (next_states.at(id).location != -1)
//                 decision.at(next_states.at(id).location) = -1;
//             if (next_states.at(id).location >= 0) {
//                 decided.at(id) = DCR({next_states.at(id).location, DONE::NOT_DONE});
//             }
//             one_step_actions.at(id) = getAction(prev_states.at(id), decided.at(id).loc, env);
//             checked.at(id) = false;
//         }
        
//         for (int id = 0; id < env->num_of_agents; id++) {
//             if (!checked.at(id) && one_step_actions.at(id) == Action::FW) {
//                 moveCheck(id, checked, decided, one_step_actions, prev_decision);
//             }
//         }
        
//         prev_states = next_states;
        
//         // Append actions and rollout states
//         for (int aid = 0; aid < env->num_of_agents; aid++) {
//             plan.actions[aid].push_back(one_step_actions[aid]);
//         }
//         std::vector<State> rolled_states(env->num_of_agents);
//         for (int aid = 0; aid < env->num_of_agents; aid++) {
//             State next = env->start_states[aid];
//             next.timestep = env->start_states[aid].timestep + 1;
//             if (one_step_actions[aid] == Action::CR) {
//                 next.orientation = (env->start_states[aid].orientation + 1) % 4;
//             } else if (one_step_actions[aid] == Action::CCR) {
//                 next.orientation = (env->start_states[aid].orientation + 3) % 4;
//             } else if (one_step_actions[aid] == Action::FW) {
//                 int ori = env->start_states[aid].orientation;
//                 int delta = 0;
//                 if (ori == 0) delta = 1;
//                 else if (ori == 1) delta = env->cols;
//                 else if (ori == 2) delta = -1;
//                 else if (ori == 3) delta = -env->cols;
//                 int next_loc = env->start_states[aid].location + delta;
//                 if (next_loc >= 0 && next_loc < (int)env->map.size() && 
//                     validateMove(env->start_states[aid].location, next_loc, env)) {
//                     next.location = next_loc;
//                 }
//             }
//             rolled_states[aid] = next;
//         }
//         env->start_states = rolled_states;
//         env->curr_timestep += 1;
//     }

//     // Restore env state
//     env->start_states = original_states;
//     env->curr_timestep = original_timestep;
//     decided = original_decided;
    
//     return;
// }
