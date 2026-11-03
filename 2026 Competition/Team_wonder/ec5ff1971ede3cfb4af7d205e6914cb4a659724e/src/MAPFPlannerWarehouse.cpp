// #include <random>
// #include <chrono>
// #include <cassert>
// #include <algorithm>
// #include <unordered_set>
// #include <iostream>
// #include <cmath>
// #include <queue>

// // Default planner headers
// #include "planner.h"
// #include "const.h"
// #include "heuristics.h"
// #include "pibt.h"
// #include "flow.h"
// #include "TrajLNS.h"
// #include "Types.h"
// #include "utils.h"

// #include "MAPFPlannerWarehouse.h"

// using namespace DefaultPlanner;
// using namespace std;

// // =========================================================================
// // Highway-aware A* - reimplemented here to avoid modifying default planner
// // =========================================================================
// static s_node highway_astar(SharedEnvironment* env, std::vector<Int4>& flow,
//     HeuristicTable& ht, Traj& traj,
//     MemoryPool& mem, int start, int goal, Neighbors* ns,
//     const std::vector<std::vector<int>>& extra_weights,
//     const TimePoint* deadline = nullptr)
// {
//     mem.reset();

//     int h;
//     if (is_large_map(env)){
//         h = manhattanDistance(start,goal,env);
//     }
//     else{
//         if(ht.empty())
//             h = manhattanDistance(start,goal,env);
//         else
//             h = get_heuristic(ht,env, start, ns);
//     }

//     s_node* root = mem.generate_node(start,0, h,0,0,0);

//     if (start == goal){
//         traj.clear();
//         traj.push_back(start);
//         return *root;
//     }

//     pqueue_min_of open;
//     re_of re;
//     open.push(root);

//     int diff, d, cost, op_flow, all_vertex_flow, depth, p_diff, p_d;
//     int temp_op, temp_vertex;
//     double tie_breaker;

//     s_node* goal_node = nullptr;
//     int neighbors[4];

//     while (open.size() > 0){
//         if (deadline != nullptr && std::chrono::steady_clock::now() >= *deadline){
//             return s_node();
//         }
//         s_node* curr = open.pop();
//         curr->close();

//         if (curr->id == goal){
//             goal_node = curr;
//             break;
//         }

//         getNeighborLocs(ns,neighbors,curr->id);

//         for (int i=0; i<4; i++){
//             int next = neighbors[i];
//             if (next == -1) continue;

//             assert(next >= 0 && next < env->map.size());

//             // Compute direction
//             diff = next - curr->id;
//             d = get_d(diff, env);

//             // Base cost + highway penalty
//             cost = curr->g + 1;
//             if (!extra_weights[curr->id].empty()) {
//                 cost += extra_weights[curr->id][d];
//             }

//             depth = curr->depth + 1;

//             // Heuristic
//             if(is_large_map(env)){
//                 h = manhattanDistance(next,goal,env);
//             }
//             else{
//                 if(ht.empty())
//                     h = manhattanDistance(next,goal,env);
//                 else
//                     h = get_heuristic(ht,env, next, ns);
//             }

//             // Tie-breaking
//             if (curr->parent != nullptr){
//                 p_diff = curr->id - curr->parent->id;
//                 p_d = get_d(p_diff,env);
//                 if (p_d!=d)
//                     tie_breaker = 0.1;
//                 else
//                     tie_breaker = 0;
//             }

//             // Flow computation
//             temp_op = ( (flow[curr->id].d[d]+1) * flow[next].d[(d+2)%4]);
//             temp_vertex = 1;
//             for (int j=0; j<4; j++){
//                 temp_vertex += flow[next].d[j];
//             }
//             op_flow = temp_op;
//             all_vertex_flow = (temp_vertex-1) /2;

//             op_flow += curr->op_flow;
//             all_vertex_flow += curr->all_vertex_flow;

//             s_node temp_node(next,cost,h,op_flow, depth);
//             temp_node.tie_breaker = tie_breaker;
//             temp_node.set_all_flow(op_flow, all_vertex_flow);

//             if (!mem.has_node(next)){
//                 s_node* next_node = mem.generate_node(next,cost,h,op_flow, depth,all_vertex_flow);
//                 next_node->parent = curr;
//                 next_node->tie_breaker = tie_breaker;
//                 open.push(next_node);
//             }
//             else{
//                 s_node* existing = mem.get_node(next);
//                 if (!existing->is_closed()){
//                     if (re(temp_node,*existing)){
//                         existing->g = cost;
//                         existing->parent = curr;
//                         existing->depth = depth;
//                         existing->tie_breaker = tie_breaker;
//                         existing->set_all_flow(op_flow, all_vertex_flow);
//                         open.decrease_key(existing);
//                     }
//                 }
//                 else{
//                     // Re-expansion detected - skip instead of crashing
//                     // This can happen when highway penalty makes costs inconsistent
//                     if (re(temp_node,*existing)){
//                         // skip
//                     }
//                 }
//             }
//         }
//     }

//     if (goal_node == nullptr){
//         // No path found - return empty
//         return s_node();
//     }

//     traj.resize(goal_node->depth+1);
//     s_node* curr = goal_node;
//     for (int i=goal_node->depth; i>=0; i--){
//         traj[i] = curr->id;
//         curr = curr->parent;
//     }

//     return *goal_node;
// }

// // =========================================================================
// // Highway-aware update_traj - reimplementation
// // =========================================================================
// static bool highway_update_traj(TrajLNS& lns, int i,
//     const std::vector<std::vector<int>>& extra_weights,
//     const TimePoint* deadline = nullptr)
// {
//     int start = lns.env->curr_states[i].location;
//     int goal = lns.tasks[i];
//     s_node goal_node = highway_astar(lns.env, lns.flow, lns.heuristics[goal],
//         lns.trajs[i], lns.mem, start, goal, &(lns.neighbors), extra_weights, deadline);
//     if (goal_node.id == -1){
//         return false;
//     }
//     lns.goal_nodes[i] = goal_node;

//     // Add traj to flow
//     lns.fw_metrics[i].last_replan_t = lns.env->curr_timestep;
//     lns.soc += lns.trajs[i].size() - 1;
//     if (lns.trajs[i].size() > 1){
//         for (size_t j = 1; j < lns.trajs[i].size(); j++){
//             int loc = lns.trajs[i][j];
//             int prev_loc = lns.trajs[i][j-1];
//             int diff = loc - prev_loc;
//             int d = get_d(diff, lns.env);
//             lns.flow[prev_loc].d[d] += 1;
//         }
//     }

//     // Update distance table
//     init_dist_2_path(lns.traj_dists[i], lns.env, lns.trajs[i]);
//     return true;
// }

// // =========================================================================
// // Highway-aware remove_traj (same as default but inline)
// // =========================================================================
// static void highway_remove_traj(TrajLNS& lns, int agent){
//     lns.soc -= lns.trajs[agent].size() - 1;
//     if (lns.trajs[agent].size() <= 1) return;
//     for (size_t j = 1; j < lns.trajs[agent].size(); j++){
//         int loc = lns.trajs[agent][j];
//         int prev_loc = lns.trajs[agent][j-1];
//         int diff = loc - prev_loc;
//         int d = get_d(diff, lns.env);
//         lns.flow[prev_loc].d[d] -= 1;
//     }
// }

// // =========================================================================
// // Highway-aware add_traj (same as default but inline)
// // =========================================================================
// static void highway_add_traj(TrajLNS& lns, int agent){
//     lns.fw_metrics[agent].last_replan_t = lns.env->curr_timestep;
//     lns.soc += lns.trajs[agent].size() - 1;
//     if (lns.trajs[agent].size() <= 1) return;
//     for (size_t j = 1; j < lns.trajs[agent].size(); j++){
//         int loc = lns.trajs[agent][j];
//         int prev_loc = lns.trajs[agent][j-1];
//         int diff = loc - prev_loc;
//         int d = get_d(diff, lns.env);
//         lns.flow[prev_loc].d[d] += 1;
//     }
// }

// // =========================================================================
// // Highway-aware frank_wolfe - reimplementation
// // =========================================================================
// static void highway_frank_wolfe(TrajLNS& lns, std::unordered_set<int>& updated,
//     TimePoint timelimit, const std::vector<std::vector<int>>& extra_weights)
// {
//     // Update FW metrics (deviation)
//     for (int i = 0; i < lns.env->num_of_agents; i++){
//         lns.fw_metrics[i].id = i;
//         lns.fw_metrics[i].rand = rand();
//         lns.fw_metrics[i].deviation = 0;
//         if (lns.traj_dists[i].empty() || lns.trajs[i].empty())
//             continue;
//         std::pair<int,int> dists = get_source_2_path(lns.traj_dists[i], lns.env,
//             lns.env->curr_states[i].location, &(lns.neighbors));
//         assert(dists.first >= 0);
//         lns.fw_metrics[i].deviation = dists.first;
//     }

//     std::vector<FW_Metric> replan_order = lns.fw_metrics;
//     std::sort(replan_order.begin(), replan_order.end(),
//         [](FW_Metric& a, FW_Metric& b)
//         {
//             if (a.deviation > b.deviation) return true;
//             else if (a.deviation < b.deviation) return false;
//             if (a.last_replan_t < b.last_replan_t) return true;
//             else if (a.last_replan_t > b.last_replan_t) return false;
//             return a.rand > b.rand;
//         });

//     int count = 0;
//     while (std::chrono::steady_clock::now() < timelimit){
//         int index = count % lns.env->num_of_agents;
//         int a = replan_order[index].id;
//         count++;
//         if (lns.traj_dists[a].empty() || lns.trajs[a].empty())
//             continue;
//         std::vector<int> old_traj = lns.trajs[a];
//         highway_remove_traj(lns, a);
//         if (!highway_update_traj(lns, a, extra_weights, &timelimit)){
//             lns.trajs[a] = old_traj;
//             highway_add_traj(lns, a);
//             break;
//         }
//     }
// }

// // =========================================================================
// // Helper: rollout a single action to get the next state
// // =========================================================================
// static State rollout_next_state(const State& state, Action action, const SharedEnvironment* env) {
//     State next = state;
//     next.timestep = state.timestep + 1;

//     if (action == Action::CR) {
//         next.orientation = (state.orientation + 1) % 4;
//         return next;
//     }
//     if (action == Action::CCR) {
//         next.orientation = (state.orientation + 3) % 4;
//         return next;
//     }
//     if (action != Action::FW) {
//         return next;
//     }

//     int delta = 0;
//     if (state.orientation == 0) delta = 1;
//     if (state.orientation == 1) delta = env->cols;
//     if (state.orientation == 2) delta = -1;
//     if (state.orientation == 3) delta = -env->cols;

//     int next_loc = state.location + delta;
//     if (next_loc >= 0 && next_loc < (int)env->map.size() && validateMove(state.location, next_loc, env)) {
//         next.location = next_loc;
//     }
//     return next;
// }

// // =========================================================================
// // MAPFPlannerWarehouse::initialize
// // =========================================================================
// void MAPFPlannerWarehouse::initialize(int preprocess_time_limit) {
//     int limit = preprocess_time_limit
//                 - std::chrono::duration_cast<milliseconds>(
//                       std::chrono::steady_clock::now() - env->plan_start_time).count()
//                 - PLANNER_TIMELIMIT_TOLERANCE - 1000;
//     TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

//     // --- TFO initialization (from reference) ---
//     initialize_TFO(limit);

//     // Build 2D grid from 1D map
//     grid.resize(env->rows);
//     for (int i = 0; i < env->rows; i++) {
//         grid[i].resize(env->cols);
//         for (int j = 0; j < env->cols; j++) {
//             int index = i * env->cols + j;
//             grid[i][j] = env->map[index];
//         }
//     }

//     // Initialize extra_weights data structure
//     initialize_extra_weights();

//     // Build highway based on map size and agent count
//     // For warehouse maps: detect corridors and assign directional flow
//     if (env->map.size() > 128 * 128) {
//         cout << "large map - building row/column highway" << endl;
//         build_row_column_highway(endtime);
//     }

//     cout << "Planner initialize Time Usage: "
//          << ((float)(clock() - env->plan_start_time.time_since_epoch().count())) / CLOCKS_PER_SEC
//          << endl;
// }

// // =========================================================================
// // TFO initialization (reference implementation)
// // =========================================================================
// void MAPFPlannerWarehouse::initialize_TFO(int preprocess_time_limit) {
//     assert(env->num_of_agents != 0);
//     priorities.resize(env->num_of_agents);
//     decision.resize(env->map.size(), -1);
//     prev_states.resize(env->num_of_agents);
//     next_states.resize(env->num_of_agents);
//     decided.resize(env->num_of_agents, DCR({-1, DONE::DONE}));
//     occupied.resize(env->map.size(), false);
//     checked.resize(env->num_of_agents, false);
//     ids.resize(env->num_of_agents);
//     require_guide_path.resize(env->num_of_agents, false);
//     wait_count.resize(env->num_of_agents, 0);
//     last_locations.resize(env->num_of_agents, -1);
//     for (int i = 0; i < (int)ids.size(); i++) {
//         ids[i] = i;
//     }

//     DefaultPlanner::init_heuristics(env);
//     mt1.seed(0);
//     srand(0);

//     new (&trajLNS) TrajLNS(env, global_heuristictable, global_neighbors);
//     trajLNS.init_mem();

//     std::shuffle(ids.begin(), ids.end(), mt1);
//     for (int i = 0; i < (int)ids.size(); i++) {
//         priorities[ids[i]] = ((double)(ids.size() - i)) / ((double)(ids.size() + 1));
//     }
//     priorities_copy = priorities;
// }

// // =========================================================================
// // MAPFPlannerWarehouse::plan - main planning loop
// // =========================================================================
// void MAPFPlannerWarehouse::plan(int time_limit, Plan& plan) {
//     int limit = time_limit
//                 - std::chrono::duration_cast<milliseconds>(
//                       std::chrono::steady_clock::now() - env->plan_start_time).count()
//                 - PLANNER_TIMELIMIT_TOLERANCE;
//     int min_plan_steps = (int)(env->min_planner_communication_time / (env->action_time * env->max_counter)) + 1;

//     // Time budget
//     TimePoint start_time = std::chrono::steady_clock::now();
//     int pibt_time = PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents / 100;
//     if (pibt_time <= 0) pibt_time = 1;
//     int flow_budget_ms = std::max(0, limit - std::max(MIN_PIBT_TIME, pibt_time * min_plan_steps) - TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
//     TimePoint end_time = start_time + std::chrono::milliseconds(flow_budget_ms);

//     // Initialize dummy goals at first timestep
//     if (env->curr_timestep == 0) {
//         dummy_goals.resize(env->num_of_agents);
//         for (int i = 0; i < env->num_of_agents; i++) {
//             dummy_goals.at(i) = env->start_states.at(i).location;
//         }
//     }

//     // Prepare planning data
//     vector<vector<Action>>& actions = plan.actions;
//     actions.clear();
//     if (env == nullptr || env->num_of_agents <= 0) return;
//     actions.resize(env->num_of_agents);
//     if (min_plan_steps <= 0) return;

//     const vector<State> original_states = env->start_states;
//     const int original_timestep = env->curr_timestep;
//     const vector<DCR> original_decided = decided;

//     // Fresh decision tracking per episode
//     decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));

//     // --- Per-agent setup ---
//     prev_decision.clear();
//     prev_decision.resize(env->map.size(), -1);

//     for (int i = 0; i < env->num_of_agents; i++) {
//         // Initialize heuristic tables for goals
//         if (std::chrono::steady_clock::now() < end_time) {
//             for (size_t j = 0; j < env->goal_locations[i].size(); j++) {
//                 int goal_loc = env->goal_locations[i][j].first;
//                 if (trajLNS.heuristics.find(goal_loc) == trajLNS.heuristics.end() ||
//                     trajLNS.heuristics[goal_loc].empty()) {
//                     init_heuristic(trajLNS.heuristics[goal_loc], env, goal_loc);
//                 }
//             }
//         }

//         // Set goals/tasks
//         if (env->goal_locations[i].empty()) {
//             trajLNS.tasks[i] = dummy_goals.at(i);
//             priorities[i] = priorities_copy[i];
//         } else {
//             trajLNS.tasks[i] = env->goal_locations[i].front().first;
//         }

//         // Check if guide path needs update
//         require_guide_path[i] = false;
//         if (trajLNS.trajs[i].empty() || trajLNS.trajs[i].back() != trajLNS.tasks[i])
//             require_guide_path[i] = true;

//         // Update agent state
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

//         // Priority update
//         if (require_guide_path[i])
//             priorities[i] = priorities_copy[i];
//         else if (!env->goal_locations[i].empty())
//             priorities[i] = priorities[i] + 1;

//         // Dead-end bonus
//         if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1) {
//             priorities[i] = priorities[i] + 10;
//         }

//         // Track stuck agents for future use
//         if (last_locations[i] >= 0 && last_locations[i] == env->start_states[i].location
//             && !env->goal_locations[i].empty()) {
//             wait_count[i]++;
//         } else {
//             wait_count[i] = 0;
//         }
//         last_locations[i] = env->start_states[i].location;
//         // Stuck agent priority boost (mild)
//         if (wait_count[i] > 2) {
//             priorities[i] = priorities[i] + wait_count[i];
//         }

//     }

//     // --- Update guide paths for agents that need it (with extra_weights) ---
//     for (int i = 0; i < env->num_of_agents; i++) {
//         if (std::chrono::steady_clock::now() > end_time) break;
//         if (require_guide_path[i]) {
//             if (!trajLNS.trajs[i].empty())
//                 remove_traj(trajLNS, i);
//             highway_update_traj(trajLNS, i, extra_weights, &end_time);
//         }
//     }

//     // --- Frank-Wolfe optimization (with extra_weights) ---
//     std::unordered_set<int> updated;
//     highway_frank_wolfe(trajLNS, updated, end_time, extra_weights);

//     // Commit cross-episode priority
//     // (priorities already updated in-place above)

//     // --- Multi-step PIBT ---
//     for (int step = 0; step < min_plan_steps; step++) {
//         if (std::chrono::steady_clock::now() >= start_time + std::chrono::milliseconds(limit))
//             break;

//         // Refresh per-step state
//         prev_decision.clear();
//         prev_decision.resize(env->map.size(), -1);
//         for (int i = 0; i < env->num_of_agents; i++) {
//             if (env->goal_locations[i].empty()) {
//                 trajLNS.tasks[i] = dummy_goals.at(i);
//                 priorities[i] = priorities_copy[i];
//             } else {
//                 trajLNS.tasks[i] = env->goal_locations[i].front().first;
//                 priorities[i] = priorities[i] + 1;
//             }

//             assert(env->start_states[i].location >= 0);
//             prev_states[i] = env->start_states[i];
//             next_states[i] = State();
//             prev_decision[env->start_states[i].location] = i;

//             if (prev_states[i].location == decided[i].loc) {
//                 decided[i].state = DONE::DONE;
//             }
//             if (decided[i].state == DONE::NOT_DONE) {
//                 decision.at(decided[i].loc) = i;
//                 next_states[i] = State(decided[i].loc, -1, -1);
//             }

//             if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1) {
//                 priorities[i] = priorities[i] + 10;
//             }
//         }

//         // Sort by priority and run PIBT
//         std::sort(ids.begin(), ids.end(), [&](int a, int b) {
//             return priorities.at(a) > priorities.at(b);
//         });
//         std::fill(occupied.begin(), occupied.end(), false);

//         for (int i : ids) {
//             if (decided[i].state == DONE::NOT_DONE) continue;
//             if (next_states[i].location == -1) {
//                 assert(prev_states[i].location >= 0 && prev_states[i].location < (int)env->map.size());
//                 causalPIBT(i, -1, prev_states, next_states,
//                            prev_decision, decision, occupied, trajLNS);
//             }
//         }

//         // Compute actions
//         vector<Action> one_step_actions(env->num_of_agents);
//         for (int id : ids) {
//             if (next_states.at(id).location != -1)
//                 decision.at(next_states.at(id).location) = -1;
//             if (next_states.at(id).location >= 0) {
//                 decided.at(id) = DCR({next_states.at(id).location, DONE::NOT_DONE});
//             }
//             one_step_actions.at(id) = getAction(prev_states.at(id), decided.at(id).loc, env);
//             checked.at(id) = false;
//         }

//         // Move check
//         for (int id = 0; id < env->num_of_agents; id++) {
//             if (!checked.at(id) && one_step_actions.at(id) == Action::FW) {
//                 moveCheck(id, checked, decided, one_step_actions, prev_decision);
//             }
//         }

//         // Append actions
//         for (int aid = 0; aid < env->num_of_agents; aid++) {
//             actions[aid].push_back(one_step_actions[aid]);
//         }

//         // Rollout states for next step
//         vector<State> rolled_states(env->num_of_agents);
//         for (int aid = 0; aid < env->num_of_agents; aid++) {
//             rolled_states[aid] = rollout_next_state(env->start_states[aid], one_step_actions[aid], env);
//         }
//         env->start_states = rolled_states;
//         env->curr_timestep += 1;

//         prev_states = next_states;
//     }

//     // Restore env state
//     env->start_states = original_states;
//     env->curr_timestep = original_timestep;
//     decided = original_decided;
// }

// // =========================================================================
// // Extra weights initialization
// // =========================================================================
// void MAPFPlannerWarehouse::initialize_extra_weights() {
//     forbids.resize(env->rows * env->cols);
//     extra_weights.resize(env->rows * env->cols);
//     for (int row = 0; row < env->rows; row++) {
//         for (int col = 0; col < env->cols; col++) {
//             int loc = row * env->cols + col;
//             extra_weights[loc].resize(4, 0);
//         }
//     }
// }

// // =========================================================================
// // Find longest consecutive zeros in a vector
// // =========================================================================
// tuple<int, int, int> MAPFPlannerWarehouse::find_longest_zeros(const vector<int>& vec) {
//     int max_length = 0;
//     int start_index = -1;
//     int end_index = -1;
//     int current_start = -1;
//     int current_length = 0;

//     for (int i = 0; i < (int)vec.size(); ++i) {
//         if (vec[i] == 0) {
//             if (current_length == 0) {
//                 current_start = i;
//             }
//             current_length++;
//             if (current_length > max_length) {
//                 max_length = current_length;
//                 start_index = current_start;
//                 end_index = i;
//             }
//         } else {
//             current_length = 0;
//         }
//     }

//     return {max_length, start_index, end_index};
// }

// // =========================================================================
// // Generate extra_weights from forbids
// // =========================================================================
// void MAPFPlannerWarehouse::generate_extra_weights_from_forbids(bool _print) {
//     int penalty_distance = env->rows + env->cols;

//     for (int i = 0; i < env->rows; i++) {
//         for (int j = 0; j < env->cols; j++) {
//             int index = i * env->cols + j;
//             if (!forbids[index].empty()) {
//                 if (forbids[index][0] == 0) {
//                     extra_weights[index][0] = penalty_distance;
//                 } else if (forbids[index][0] == 1) {
//                     extra_weights[index][1] = penalty_distance;
//                 } else if (forbids[index][0] == 2) {
//                     extra_weights[index][2] = penalty_distance;
//                 } else if (forbids[index][0] == 3) {
//                     extra_weights[index][3] = penalty_distance;
//                 }
//             }
//         }
//     }

//     if (_print) {
//         for (int i = 0; i < env->rows; i++) {
//             for (int j = 0; j < env->cols; j++) {
//                 int index = i * env->cols + j;
//                 if (forbids[index].empty()) {
//                     if (env->map[index] == 1) cout << "@";
//                     else cout << ".";
//                 } else {
//                     if (forbids[index][0] == 0) cout << "<";
//                     else if (forbids[index][0] == 1) cout << "^";
//                     else if (forbids[index][0] == 2) cout << ">";
//                     else if (forbids[index][0] == 3) cout << "v";
//                 }
//                 if (j != env->cols - 1) cout << " ";
//             }
//             cout << "\n";
//         }
//     }
// }

// // =========================================================================
// // Build row+column highway for warehouse maps
// // =========================================================================
// void MAPFPlannerWarehouse::build_row_column_highway(TimePoint _endtime) {
//     int row_penalty = 250;
//     int col_penalty = 150;

//     // Detect passage rows: rows with significantly more free cells than neighbors
//     vector<int> rowFreeCount(env->rows, 0);
//     for (int i = 0; i < env->rows; i++) {
//         for (int j = 0; j < env->cols; j++) {
//             if (grid[i][j] == 0) rowFreeCount[i]++;
//         }
//     }

//     int maxFree = *max_element(rowFreeCount.begin(), rowFreeCount.end());
//     int threshold = maxFree * 80 / 100;

//     vector<int> passageRows;
//     for (int i = 1; i < env->rows - 1; i++) {
//         if (rowFreeCount[i] > threshold
//             && rowFreeCount[i-1] <= threshold
//             && rowFreeCount[i+1] <= threshold) {
//             passageRows.emplace_back(i);
//         }
//     }

//     // Split into even/odd passage rows
//     vector<int> oddPassageRows, evenPassageRows;
//     for (int i = 0; i < (int)passageRows.size(); i++) {
//         if (i % 2 == 0) evenPassageRows.emplace_back(passageRows[i]);
//         else oddPassageRows.emplace_back(passageRows[i]);
//     }

//     // Even passage rows: discourage west (direction 2) -> flow goes east
//     for (auto row : evenPassageRows) {
//         for (int j = 1; j < env->cols - 1; j++) {
//             int index = row * env->cols + j;
//             extra_weights[index][2] = row_penalty;
//         }
//     }

//     // Odd passage rows: discourage east (direction 0) -> flow goes west
//     for (auto row : oddPassageRows) {
//         for (int j = 1; j < env->cols - 1; j++) {
//             int index = row * env->cols + j;
//             extra_weights[index][0] = row_penalty;
//         }
//     }

//     // Detect passage columns: columns with significantly more free cells than neighbors
//     vector<int> colFreeCount(env->cols, 0);
//     for (int j = 0; j < env->cols; j++) {
//         for (int i = 0; i < env->rows; i++) {
//             if (grid[i][j] == 0) colFreeCount[j]++;
//         }
//     }

//     int maxColFree = *max_element(colFreeCount.begin(), colFreeCount.end());
//     int colThreshold = maxColFree * 80 / 100;

//     vector<int> passageColumns;
//     for (int i = 1; i < env->cols - 1; i++) {
//         if (colFreeCount[i] > colThreshold
//             && colFreeCount[i-1] <= colThreshold
//             && colFreeCount[i+1] <= colThreshold) {
//             passageColumns.emplace_back(i);
//         }
//     }

//     // Split into even/odd passage columns
//     vector<int> oddPassageColumns, evenPassageColumns;
//     for (int i = 0; i < (int)passageColumns.size(); i++) {
//         if (i % 2 == 0) evenPassageColumns.emplace_back(passageColumns[i]);
//         else oddPassageColumns.emplace_back(passageColumns[i]);
//     }

//     // Even passage columns: discourage north (direction 3) -> flow goes south
//     for (auto column : evenPassageColumns) {
//         for (int i = 1; i < env->rows - 1; i++) {
//             int index = i * env->cols + column;
//             extra_weights[index][3] = col_penalty;
//         }
//     }

//     // Odd passage columns: discourage south (direction 1) -> flow goes north
//     for (auto column : oddPassageColumns) {
//         for (int i = 1; i < env->rows - 1; i++) {
//             int index = i * env->cols + column;
//             extra_weights[index][1] = col_penalty;
//         }
//     }

//     cout << "Passage rows: " << passageRows.size()
//          << ", Passage columns: " << passageColumns.size() << endl;

// }

// // =========================================================================
// // Build row-only highway
// // =========================================================================
// void MAPFPlannerWarehouse::build_row_highway(TimePoint _endtime) {
//     int penalty = env->rows + env->cols;

//     vector<int> rowFreeCount(env->rows, 0);
//     for (int i = 0; i < env->rows; i++) {
//         for (int j = 0; j < env->cols; j++) {
//             if (grid[i][j] == 0) rowFreeCount[i]++;
//         }
//     }

//     int maxFree = *max_element(rowFreeCount.begin(), rowFreeCount.end());
//     int threshold = maxFree * 80 / 100;

//     vector<int> passageRows;
//     for (int i = 1; i < env->rows - 1; i++) {
//         if (rowFreeCount[i] > threshold
//             && rowFreeCount[i-1] <= threshold
//             && rowFreeCount[i+1] <= threshold) {
//             passageRows.emplace_back(i);
//         }
//     }

//     vector<int> oddPassageRows, evenPassageRows;
//     for (int i = 0; i < (int)passageRows.size(); i++) {
//         if (i % 2 == 0) evenPassageRows.emplace_back(passageRows[i]);
//         else oddPassageRows.emplace_back(passageRows[i]);
//     }

//     for (auto row : evenPassageRows) {
//         for (int j = 1; j < env->cols - 1; j++) {
//             int index = row * env->cols + j;
//             extra_weights[index][2] = penalty;
//         }
//     }

//     for (auto row : oddPassageRows) {
//         for (int j = 1; j < env->cols - 1; j++) {
//             int index = row * env->cols + j;
//             extra_weights[index][0] = penalty;
//         }
//     }

//     cout << "Passage rows (row-only): " << passageRows.size() << endl;
// }

// // =========================================================================
// // Build column-only highway
// // =========================================================================
// void MAPFPlannerWarehouse::build_column_highway(TimePoint _endtime) {
//     vector<int> columnsLongestZeros(env->cols, 0);
//     for (int i = 0; i < env->cols; i++) {
//         vector<int> each_column(env->rows, 0);
//         for (int j = 0; j < env->rows; j++) {
//             each_column[j] = grid[j][i];
//         }
//         auto [max_length, start_index, end_index] = find_longest_zeros(each_column);
//         columnsLongestZeros[i] = max_length;
//     }

//     vector<int> passageColumns;
//     for (int i = 1; i < env->cols - 1; i++) {
//         if (columnsLongestZeros[i] > env->rows / 2
//             && columnsLongestZeros[i-1] < env->rows / 2
//             && columnsLongestZeros[i+1] < env->rows / 2) {
//             passageColumns.emplace_back(i);
//         }
//     }

//     vector<int> oddPassageColumns, evenPassageColumns;
//     for (int i = 0; i < (int)passageColumns.size(); i++) {
//         if (i % 2 == 0) evenPassageColumns.emplace_back(passageColumns[i]);
//         else oddPassageColumns.emplace_back(passageColumns[i]);
//     }

//     for (auto column : evenPassageColumns) {
//         for (int i = 1; i < env->rows - 1; i++) {
//             int index = i * env->cols + column;
//             extra_weights[index][3] = MAX_TIMESTEP;
//         }
//     }

//     for (auto column : oddPassageColumns) {
//         for (int i = 1; i < env->rows - 1; i++) {
//             int index = i * env->cols + column;
//             extra_weights[index][1] = MAX_TIMESTEP;
//         }
//     }
// }

// // =========================================================================
// // Obstacle block analysis helpers
// // =========================================================================
// void MAPFPlannerWarehouse::find_obstacle_blocks_with_contours(const vector<vector<int>>& _grid) {
//     int rows = _grid.size();
//     int cols = _grid[0].size();
//     vector<vector<bool>> visited(rows, vector<bool>(cols, false));

//     vector<pair<int,int>> directions = {
//         {-1,0},{1,0},{0,-1},{0,1},{-1,-1},{-1,1},{1,-1},{1,1}
//     };

//     auto is_in_range = [&](int x, int y) {
//         return x >= 0 && x < rows && y >= 0 && y < cols;
//     };

//     for (int i = 0; i < rows; ++i) {
//         for (int j = 0; j < cols; ++j) {
//             if (_grid[i][j] == 1 && !visited[i][j]) {
//                 ObstacleBlock block;
//                 std::queue<pair<int,int>> q;
//                 q.emplace(i, j);
//                 visited[i][j] = true;

//                 while (!q.empty()) {
//                     auto [x, y] = q.front();
//                     q.pop();
//                     block.content.insert({x, y});

//                     for (auto [dx, dy] : directions) {
//                         int nx = x + dx, ny = y + dy;
//                         if (is_in_range(nx, ny)) {
//                             if (_grid[nx][ny] == 0) {
//                                 block.contour.insert({nx, ny});
//                             } else if (!visited[nx][ny] && _grid[nx][ny] == 1) {
//                                 visited[nx][ny] = true;
//                                 q.emplace(nx, ny);
//                             }
//                         }
//                     }
//                 }

//                 // Compute center
//                 double cx = 0, cy = 0;
//                 for (const auto& cell : block.content) {
//                     cx += cell.first;
//                     cy += cell.second;
//                 }
//                 cx /= block.content.size();
//                 cy /= block.content.size();

//                 // Classify contour points into N/S/W/E
//                 for (const auto& cell : block.contour) {
//                     int x = cell.first, y = cell.second;
//                     double dx = x - cx, dy = y - cy;
//                     if (abs(dx) >= abs(dy)) {
//                         if (dx < 0) {
//                             block.north_contour.insert(cell);
//                             block.point_contour[cell] = 3;
//                         } else {
//                             block.south_contour.insert(cell);
//                             block.point_contour[cell] = 1;
//                         }
//                     } else {
//                         if (dy < 0) {
//                             block.west_contour.insert(cell);
//                             block.point_contour[cell] = 2;
//                         } else {
//                             block.east_contour.insert(cell);
//                             block.point_contour[cell] = 0;
//                         }
//                     }
//                 }

//                 obstacleBlocks.push_back(block);
//             }
//         }
//     }
// }

// void MAPFPlannerWarehouse::sort_obstacle_blocks_by_distance() {
//     double center_x = env->rows / 2.0;
//     double center_y = env->cols / 2.0;

//     auto calculate_distance = [&](const ObstacleBlock& block) {
//         double cx = 0, cy = 0;
//         for (const auto& cell : block.content) {
//             cx += cell.first;
//             cy += cell.second;
//         }
//         cx /= block.content.size();
//         cy /= block.content.size();
//         return sqrt(pow(cx - center_x, 2) + pow(cy - center_y, 2));
//     };

//     sort(obstacleBlocks.begin(), obstacleBlocks.end(), [&](const ObstacleBlock& a, const ObstacleBlock& b) {
//         return calculate_distance(a) < calculate_distance(b);
//     });
// }

// int MAPFPlannerWarehouse::are_blocks_overlapping(ObstacleBlock& _block_decided, ObstacleBlock& _block_to_decide) {
//     for (const auto& point : _block_to_decide.contour) {
//         if (_block_decided.contour.find(point) != _block_decided.contour.end()) {
//             int overlap_direction = _block_to_decide.point_contour[point];

//             if (_block_decided.contour_rotation == 0) {
//                 if (overlap_direction == 0 || overlap_direction == 2)
//                     _block_to_decide.contour_rotation = 1;
//                 else if (overlap_direction == 1 || overlap_direction == 3)
//                     _block_to_decide.contour_rotation = 2;
//             } else if (_block_decided.contour_rotation == 1) {
//                 if (overlap_direction == 0 || overlap_direction == 2)
//                     _block_to_decide.contour_rotation = 0;
//                 else if (overlap_direction == 1 || overlap_direction == 3)
//                     _block_to_decide.contour_rotation = 3;
//             } else if (_block_decided.contour_rotation == 2) {
//                 if (overlap_direction == 0 || overlap_direction == 2)
//                     _block_to_decide.contour_rotation = 3;
//                 else if (overlap_direction == 1 || overlap_direction == 3)
//                     _block_to_decide.contour_rotation = 0;
//             } else if (_block_decided.contour_rotation == 3) {
//                 if (overlap_direction == 0 || overlap_direction == 2)
//                     _block_to_decide.contour_rotation = 2;
//                 else if (overlap_direction == 1 || overlap_direction == 3)
//                     _block_to_decide.contour_rotation = 1;
//             }

//             return overlap_direction;
//         }
//     }
//     return -1;
// }

// void MAPFPlannerWarehouse::build_block_highway(const ObstacleBlock& _block) {
//     auto add_forbid = [&](const set<pair<int,int>>& contour, int dir) {
//         for (auto const& point : contour) {
//             int idx = point.first * env->cols + point.second;
//             forbids[idx].emplace_back(dir);
//         }
//     };

//     if (_block.contour_rotation == 0) { // clockwise
//         add_forbid(_block.north_contour, 2); // forbid west
//         add_forbid(_block.south_contour, 0); // forbid east
//         add_forbid(_block.west_contour, 1);  // forbid south
//         add_forbid(_block.east_contour, 3);  // forbid north
//     } else if (_block.contour_rotation == 1) { // /
//         add_forbid(_block.north_contour, 2);
//         add_forbid(_block.south_contour, 0);
//         add_forbid(_block.west_contour, 3);  // forbid north
//         add_forbid(_block.east_contour, 1);  // forbid south
//     } else if (_block.contour_rotation == 2) { // backslash
//         add_forbid(_block.north_contour, 0); // forbid east
//         add_forbid(_block.south_contour, 2); // forbid west
//         add_forbid(_block.west_contour, 1);
//         add_forbid(_block.east_contour, 3);
//     } else if (_block.contour_rotation == 3) { // counterclockwise
//         add_forbid(_block.north_contour, 0);
//         add_forbid(_block.south_contour, 2);
//         add_forbid(_block.west_contour, 3);
//         add_forbid(_block.east_contour, 1);
//     }
// }

// vector<vector<int>> MAPFPlannerWarehouse::find_connected_blocks() {
//     auto n = obstacleBlocks.size();
//     vector<vector<int>> connectedComponents;
//     vector<bool> visited(n, false);

//     auto bfs = [&](int start) {
//         vector<int> component;
//         std::queue<int> q;
//         q.push(start);
//         visited[start] = true;

//         while (!q.empty()) {
//             int current = q.front();
//             q.pop();
//             component.push_back(current);

//             for (int i = 0; i < (int)n; ++i) {
//                 if (!visited[i] && are_blocks_overlapping(obstacleBlocks[current], obstacleBlocks[i]) != -1) {
//                     q.push(i);
//                     visited[i] = true;
//                 }
//             }
//         }
//         return component;
//     };

//     for (int i = 0; i < (int)n; ++i) {
//         if (!visited[i]) {
//             connectedComponents.push_back(bfs(i));
//         }
//     }
//     return connectedComponents;
// }

// pair<int,int> MAPFPlannerWarehouse::find_nearest_non_obstacle(int _start_row, int _start_column) {
//     int rows = grid.size();
//     int cols = grid[0].size();

//     if (grid[_start_row][_start_column] == 0) {
//         return {_start_row, _start_column};
//     }

//     vector<pair<int,int>> directions = {
//         {-1,0},{1,0},{0,-1},{0,1},{-1,-1},{-1,1},{1,-1},{1,1}
//     };

//     std::queue<pair<int,int>> q;
//     q.emplace(_start_row, _start_column);
//     vector<vector<bool>> visited(rows, vector<bool>(cols, false));
//     visited[_start_row][_start_column] = true;

//     while (!q.empty()) {
//         auto [x, y] = q.front();
//         q.pop();

//         for (const auto& [dx, dy] : directions) {
//             int nx = x + dx, ny = y + dy;
//             if (nx >= 0 && nx < rows && ny >= 0 && ny < cols && !visited[nx][ny]) {
//                 visited[nx][ny] = true;
//                 if (grid[nx][ny] == 0) {
//                     return {nx, ny};
//                 }
//                 q.emplace(nx, ny);
//             }
//         }
//     }
//     return {-1, -1};
// }

// void MAPFPlannerWarehouse::build_contour_highway_from_center(TimePoint _endtime) {
//     find_obstacle_blocks_with_contours(grid);
//     sort_obstacle_blocks_by_distance();

//     if (obstacleBlocks.empty()) return;

//     // Set the most central block to clockwise
//     obstacleBlocks[0].contour_rotation = 0;
//     build_block_highway(obstacleBlocks[0]);

//     auto n = obstacleBlocks.size();
//     vector<bool> visited(n, false);

//     auto bfs = [&](int start) {
//         std::queue<int> q;
//         q.push(start);
//         visited[start] = true;

//         while (!q.empty()) {
//             int current = q.front();
//             q.pop();

//             for (int i = 0; i < (int)n; ++i) {
//                 if (!visited[i] && are_blocks_overlapping(obstacleBlocks[current], obstacleBlocks[i]) != -1) {
//                     q.push(i);
//                     visited[i] = true;
//                     build_block_highway(obstacleBlocks[i]);
//                 }
//             }
//         }
//     };

//     for (int i = 0; i < (int)n; ++i) {
//         if (!visited[i]) {
//             if (obstacleBlocks[i].contour_rotation == -1) {
//                 obstacleBlocks[i].contour_rotation = 0;
//                 build_block_highway(obstacleBlocks[i]);
//             }
//             bfs(i);
//         }
//     }

//     generate_extra_weights_from_forbids(true);
// }

// void MAPFPlannerWarehouse::build_partition_highway(TimePoint _endtime) {
//     // Simplified partition highway - just use row/column highways for now
//     build_row_column_highway(_endtime);
// }

// void MAPFPlannerWarehouse::print_extra_weights() {
//     for (int i = 0; i < env->rows; i++) {
//         for (int j = 0; j < env->cols; j++) {
//             int index = i * env->cols + j;
//             bool is_found = false;
//             for (auto element : extra_weights[index]) {
//                 if (element == MAX_TIMESTEP) {
//                     is_found = true;
//                     break;
//                 }
//             }
//             if (is_found) cout << "1";
//             else cout << ".";
//             if (j != env->cols - 1) cout << " ";
//         }
//         cout << "\n";
//     }
// }

// void MAPFPlannerWarehouse::draw_obstacle_block() const {
//     vector<int> map_cell(env->rows * env->cols, 0);
//     for (auto& obstacleBlock : obstacleBlocks) {
//         for (auto element : obstacleBlock.content) {
//             map_cell[element.first * env->cols + element.second] = 1;
//         }
//     }
//     for (int i = 0; i < env->rows; i++) {
//         for (int j = 0; j < env->cols; j++) {
//             int index = i * env->cols + j;
//             if (map_cell[index] == 0) cout << ".";
//             else cout << "1";
//             if (j != env->cols - 1) cout << " ";
//         }
//         cout << "\n";
//     }
// }
