#include "planner.h"
#include "assets.h"
#include "heuristics.h"
#include "runtime.h"
#include "SharedEnv.h"
#include "pibt.h"
#include "flow.h"
#include "const.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <unordered_set>


namespace DefaultPlanner{

    static const char* debug_action_to_string(Action action)
    {
        switch (action)
        {
            case Action::FW: return "FW";
            case Action::CR: return "CR";
            case Action::CCR: return "CCR";
            case Action::W: return "W";
            case Action::NA: return "NA";
            default: return "UNKNOWN";
        }
    }

    //default planner data
    std::vector<int> decision; 
    std::vector<int> prev_decision;
    std::vector<double> p;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<int> ids;
    std::vector<double> p_copy;
    std::vector<bool> occupied;
    std::vector<DCR> decided;
    std::vector<bool> checked;
    std::vector<bool> require_guide_path;
    std::vector<int> dummy_goals;
    TrajLNS trajLNS;
    std::mt19937 mt1;
    bool precompute_done = false;

    static State rollout_next_state(const State& state, Action action, const SharedEnvironment* env)
    {
        State next = state;
        next.timestep = state.timestep + 1;

        if (action == Action::CR)
        {
            next.orientation = (state.orientation + 1) % 4;
            return next;
        }
        if (action == Action::CCR)
        {
            next.orientation = (state.orientation + 3) % 4;
            return next;
        }
        if (action != Action::FW)
        {
            return next;
        }

        int delta = 0;
        if (state.orientation == 0) delta = 1;
        if (state.orientation == 1) delta = env->cols;
        if (state.orientation == 2) delta = -1;
        if (state.orientation == 3) delta = -env->cols;

        int next_loc = state.location + delta;
        if (next_loc >= 0 && next_loc < env->map.size() && validateMove(state.location, next_loc, env))
        {
            next.location = next_loc;
        }
        return next;
    }

    static void initialize_dummy_goals_if_needed(SharedEnvironment* env)
    {
        if (env->curr_timestep != 0)
            return;
        dummy_goals.resize(env->num_of_agents);
        for(int i=0; i<env->num_of_agents; i++)
        {
            dummy_goals.at(i) = env->curr_states.at(i).location;
        }
    }

    static void setup_multistep_episode_state(SharedEnvironment* env, TimePoint flow_end_time,
                                              std::vector<double>& local_priority)
    {
        // Reset PIBT heuristic cache for this episode
        trajLNS.reset_pibt_cache(env->curr_timestep);

        prev_decision.clear();
        prev_decision.resize(env->map.size(), -1);
        for(int i=0; i<env->num_of_agents; i++)
        {
            // set goals/tasks
            if (env->goal_locations[i].empty()){
                trajLNS.tasks[i] = dummy_goals.at(i);
                local_priority[i] = p_copy[i];
            }
            else{
                trajLNS.tasks[i] = env->goal_locations[i].front().first;
            }

            // detect guide-path mismatch (goal changed or no guide path)
            require_guide_path[i] = false;
            if (trajLNS.trajs[i].empty() || trajLNS.trajs[i].back() != trajLNS.tasks[i])
                require_guide_path[i] = true;

            // update per-agent transient planning state
            assert(env->curr_states[i].location >=0);
            prev_states[i] = env->curr_states[i];
            next_states[i] = State();
            prev_decision[env->curr_states[i].location] = i;
            if (decided[i].loc == -1){
                decided[i].loc = env->curr_states[i].location;
                assert(decided[i].state == DONE::DONE);
            }
            if (prev_states[i].location == decided[i].loc){
                decided[i].state = DONE::DONE;
            }
            if (decided[i].state == DONE::NOT_DONE){
                decision.at(decided[i].loc) = i;
                next_states[i] = State(decided[i].loc,-1,-1);
            }

            // cross-episode priority update
            if(require_guide_path[i])
                local_priority[i] = p_copy[i];
            else if (!env->goal_locations[i].empty())
                local_priority[i] = local_priority[i]+1;

            if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->curr_states[i].location].size() == 1){
                local_priority[i] = local_priority[i] + 10;
            }
        }
    }

    static int update_guide_paths_once_for_multistep(SharedEnvironment* env, TimePoint flow_end_time)
    {
        const RuntimeConfig& cfg = get_runtime_config(env);
        if (!cfg.use_guidance)
        {
            return 0;
        }
        struct GuideCandidate
        {
            int agent_id = -1;
            int priority = 0;
        };

        std::vector<GuideCandidate> candidates;
        candidates.reserve(env->num_of_agents);
        for (int i = 0; i < env->num_of_agents; i++)
        {
            if (env->goal_locations[i].empty())
            {
                continue;
            }
            if (!require_guide_path[i] && !trajLNS.trajs[i].empty())
            {
                continue;
            }

            int priority = get_location_penalty(env->curr_states[i].location);
            priority += std::max(0, env->curr_timestep - env->goal_locations[i].front().second) / 25;
            if (trajLNS.trajs[i].empty())
            {
                priority += 8;
            }
            candidates.push_back({i, priority});
        }

        std::sort(candidates.begin(), candidates.end(), [](const GuideCandidate& lhs, const GuideCandidate& rhs) {
            if (lhs.priority == rhs.priority)
            {
                return lhs.agent_id < rhs.agent_id;
            }
            return lhs.priority > rhs.priority;
        });

        int updates = 0;
        for (const GuideCandidate& candidate : candidates)
        {
            if (updates >= cfg.max_guide_updates || std::chrono::steady_clock::now() > flow_end_time)
            {
                break;
            }

            const int agent_id = candidate.agent_id;
            const int goal_loc = trajLNS.tasks[agent_id];
            if (trajLNS.heuristics.at(goal_loc).empty())
            {
                init_heuristic(trajLNS.heuristics[goal_loc], env, goal_loc);
            }
            if (!trajLNS.trajs[agent_id].empty())
            {
                remove_traj(trajLNS, agent_id);
            }
            update_traj(trajLNS, agent_id);
            updates++;
        }
        return updates;
    }

    static void refresh_multistep_step_state(SharedEnvironment* env, std::vector<double>& local_priority)
    {
        prev_decision.clear();
        prev_decision.resize(env->map.size(), -1);
        for(int i=0; i<env->num_of_agents; i++)
        {
            if (env->goal_locations[i].empty()){
                trajLNS.tasks[i] = dummy_goals.at(i);
                local_priority[i] = p_copy[i];
            }
            else{
                trajLNS.tasks[i] = env->goal_locations[i].front().first;
                local_priority[i] = local_priority[i] + 1;
            }

            assert(env->curr_states[i].location >=0);
            prev_states[i] = env->curr_states[i];
            next_states[i] = State();
            prev_decision[env->curr_states[i].location] = i;

            if (prev_states[i].location == decided[i].loc){
                decided[i].state = DONE::DONE;
            }
            if (decided[i].state == DONE::NOT_DONE){
                decision.at(decided[i].loc) = i;
                next_states[i] = State(decided[i].loc,-1,-1);
            }

            if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->curr_states[i].location].size() == 1){
                local_priority[i] = local_priority[i] + 10;
            }
        }
    }

    static void run_multistep_pibt_once(SharedEnvironment* env, std::vector<double>& local_priority,
                                        std::vector<Action>& one_step_actions)
    {
        std::sort(ids.begin(), ids.end(), [&](int a, int b) {
                return local_priority.at(a) > local_priority.at(b);
            }
        );
        //clear reset occupied
        std::fill(occupied.begin(), occupied.end(), false);

        for (int i : ids){
            if (decided[i].state == DONE::NOT_DONE){
                continue;
            }
            if (next_states[i].location==-1){
                assert(prev_states[i].location >=0 && prev_states[i].location < env->map.size());
                causalPIBT(i,-1,prev_states,next_states,
                    prev_decision,decision,
                    occupied, trajLNS);
            }
        }

        one_step_actions.resize(env->num_of_agents);
        for (int id : ids){
            if (next_states.at(id).location!= -1)
                decision.at(next_states.at(id).location) = -1;
            if (next_states.at(id).location >=0){
                decided.at(id) = DCR({next_states.at(id).location,DONE::NOT_DONE});
            }
            one_step_actions.at(id) = getAction(prev_states.at(id),decided.at(id).loc, env);
            checked.at(id) = false;
        }

        for (int id=0;id < env->num_of_agents ; id++){
            if (!checked.at(id) && one_step_actions.at(id) == Action::FW){
                moveCheck(id,checked,decided,one_step_actions,prev_decision);
            }
        }

        prev_states = next_states;
    }

    static void append_actions_and_rollout_states(SharedEnvironment* env,
                                                   std::vector<std::vector<Action>> & actions,
                                                   const std::vector<Action>& one_step_actions)
    {
        for (int aid = 0; aid < env->num_of_agents; aid++){
            actions[aid].push_back(one_step_actions[aid]);
        }

        std::vector<State> rolled_states(env->num_of_agents);
        for (int aid = 0; aid < env->num_of_agents; aid++){
            rolled_states[aid] = rollout_next_state(env->curr_states[aid], one_step_actions[aid], env);
        }
        env->curr_states = rolled_states;
        env->curr_timestep += 1;
    }

    struct RepairCandidate
    {
        int agent_id = -1;
        int goal_loc = -1;
        int wait_count = 0;
        int score = 0;
    };

    struct RepairNode
    {
        State state;
        int parent = -1;
        Action action = Action::W;
        int time = 0;
        int wait_count = 0;
        int hotspot = 0;
        int partial_score = 0;
    };

    static bool try_step_state(const State& state, Action action, const SharedEnvironment* env, State& next)
    {
        next = rollout_next_state(state, action, env);
        if (action == Action::FW && next.location == state.location)
        {
            return false;
        }
        return true;
    }

    static uint64_t pack_edge_key(int from, int to)
    {
        return (static_cast<uint64_t>(static_cast<uint32_t>(from)) << 32) |
               static_cast<uint32_t>(to);
    }

    static uint64_t pack_repair_key(int location, int orientation, int time)
    {
        return (static_cast<uint64_t>(static_cast<uint32_t>(time)) << 32) |
               (static_cast<uint64_t>(static_cast<uint32_t>(location)) << 2) |
               static_cast<uint32_t>(orientation & 0x3);
    }

    static std::vector<std::vector<State>> rollout_window_states(const SharedEnvironment* env,
                                                                 const std::vector<State>& start_states,
                                                                 const std::vector<std::vector<Action>>& actions)
    {
        const int horizon = actions.empty() ? 0 : static_cast<int>(actions.front().size());
        std::vector<std::vector<State>> states_by_time(horizon + 1, std::vector<State>(env->num_of_agents));
        states_by_time[0] = start_states;
        for (int time = 0; time < horizon; time++)
        {
            for (int agent = 0; agent < env->num_of_agents; agent++)
            {
                states_by_time[time + 1][agent] = rollout_next_state(states_by_time[time][agent], actions[agent][time], env);
            }
        }
        return states_by_time;
    }

    static std::vector<RepairCandidate> select_repair_candidates(const SharedEnvironment* env,
                                                                 const std::vector<std::vector<Action>>& actions,
                                                                 const std::vector<std::vector<State>>& states_by_time)
    {
        const RuntimeConfig& cfg = get_runtime_config(const_cast<SharedEnvironment*>(env));
        const int horizon = actions.empty() ? 0 : static_cast<int>(actions.front().size());
        std::vector<RepairCandidate> candidates;
        candidates.reserve(env->num_of_agents);

        for (int agent = 0; agent < env->num_of_agents; agent++)
        {
            if (env->goal_locations[agent].empty())
            {
                continue;
            }

            const int goal_loc = env->goal_locations[agent].front().first;
            const int start_dist = estimate_assignment_eta(env, states_by_time[0][agent], goal_loc);
            const int end_dist = estimate_assignment_eta(env, states_by_time[horizon][agent], goal_loc);

            int wait_count = 0;
            int hotspot = 0;
            for (int time = 0; time < horizon; time++)
            {
                if (actions[agent][time] == Action::W)
                {
                    wait_count++;
                }
                hotspot += get_location_penalty(states_by_time[time][agent].location);
            }

            const int progress = start_dist - end_dist;
            const int score = wait_count * cfg.repair_wait_penalty * 4 +
                              hotspot / std::max(1, horizon) +
                              std::max(0, 2 - progress) * 8 +
                              std::min(20, end_dist / 6);

            if (wait_count == 0 && progress >= 2)
            {
                continue;
            }

            candidates.push_back({agent, goal_loc, wait_count, score});
        }

        std::sort(candidates.begin(), candidates.end(), [](const RepairCandidate& lhs, const RepairCandidate& rhs) {
            if (lhs.score == rhs.score)
            {
                return lhs.agent_id < rhs.agent_id;
            }
            return lhs.score > rhs.score;
        });

        if (static_cast<int>(candidates.size()) > cfg.repair_agent_limit)
        {
            candidates.resize(cfg.repair_agent_limit);
        }
        return candidates;
    }

    static void build_repair_reservations(const SharedEnvironment* env,
                                          const std::vector<std::vector<State>>& states_by_time,
                                          int excluded_agent,
                                          std::vector<std::vector<unsigned char>>& reserved_vertices,
                                          std::vector<std::unordered_set<uint64_t>>& reserved_reverse_edges)
    {
        const int horizon = static_cast<int>(states_by_time.size()) - 1;
        reserved_vertices.assign(horizon + 1, std::vector<unsigned char>(env->map.size(), 0));
        reserved_reverse_edges.assign(horizon, std::unordered_set<uint64_t>());

        for (int time = 0; time <= horizon; time++)
        {
            for (int agent = 0; agent < env->num_of_agents; agent++)
            {
                if (agent == excluded_agent)
                {
                    continue;
                }
                reserved_vertices[time][states_by_time[time][agent].location] = 1;
                if (time == horizon)
                {
                    continue;
                }

                const int from = states_by_time[time][agent].location;
                const int to = states_by_time[time + 1][agent].location;
                if (from != to)
                {
                    reserved_reverse_edges[time].insert(pack_edge_key(to, from));
                }
            }
        }
    }

    static int current_terminal_score(const SharedEnvironment* env,
                                      const std::vector<Action>& actions,
                                      const std::vector<State>& rolled_states,
                                      int goal_loc,
                                      const RuntimeConfig& cfg)
    {
        int waits = 0;
        int hotspot = 0;
        for (Action action : actions)
        {
            if (action == Action::W)
            {
                waits++;
            }
        }
        for (const State& state : rolled_states)
        {
            hotspot += get_location_penalty(state.location);
        }

        const int end_dist = estimate_assignment_eta(env, rolled_states.back(), goal_loc);
        return end_dist * 32 +
               waits * cfg.repair_wait_penalty +
               hotspot / std::max(1, static_cast<int>(rolled_states.size()));
    }

    static bool repair_agent_plan(const SharedEnvironment* env,
                                  int agent_id,
                                  int goal_loc,
                                  const RuntimeConfig& cfg,
                                  const std::vector<std::vector<State>>& states_by_time,
                                  const std::vector<std::vector<Action>>& current_actions,
                                  std::vector<Action>& replacement)
    {
        const int horizon = current_actions.empty() ? 0 : static_cast<int>(current_actions.front().size());
        const int repair_horizon = cfg.repair_horizon > 0 ? std::min(horizon, cfg.repair_horizon) : horizon;
        if (repair_horizon <= 0)
        {
            return false;
        }

        std::vector<std::vector<unsigned char>> reserved_vertices;
        std::vector<std::unordered_set<uint64_t>> reserved_reverse_edges;
        const std::vector<std::vector<State>> truncated_states(states_by_time.begin(), states_by_time.begin() + repair_horizon + 1);
        build_repair_reservations(env, truncated_states, agent_id, reserved_vertices, reserved_reverse_edges);

        const int beam_width = std::max(4, cfg.repair_beam_width);
        const State start = states_by_time[0][agent_id];
        std::vector<RepairNode> nodes;
        nodes.reserve(beam_width * repair_horizon * 4);
        nodes.push_back({start, -1, Action::W, 0, 0, get_location_penalty(start.location), 0});

        std::vector<int> frontier = {0};
        std::vector<int> next_frontier;
        std::unordered_map<uint64_t, int> best_partial;

        auto partial_score = [&](const RepairNode& node) {
            return estimate_assignment_eta(env, node.state, goal_loc) * 8 +
                   node.wait_count * cfg.repair_wait_penalty +
                   node.hotspot / std::max(1, node.time);
        };

        const std::array<Action, 4> candidate_actions = {Action::FW, Action::CR, Action::CCR, Action::W};
        for (int time = 0; time < repair_horizon; time++)
        {
            next_frontier.clear();
            best_partial.clear();

            for (int node_idx : frontier)
            {
                const RepairNode& node = nodes[node_idx];
                for (Action action : candidate_actions)
                {
                    State next_state;
                    if (!try_step_state(node.state, action, env, next_state))
                    {
                        continue;
                    }
                    if (reserved_vertices[time + 1][next_state.location] != 0)
                    {
                        continue;
                    }
                    if (action == Action::FW &&
                        reserved_reverse_edges[time].find(pack_edge_key(node.state.location, next_state.location)) != reserved_reverse_edges[time].end())
                    {
                        continue;
                    }

                    RepairNode candidate;
                    candidate.state = next_state;
                    candidate.parent = node_idx;
                    candidate.action = action;
                    candidate.time = time + 1;
                    candidate.wait_count = node.wait_count + (action == Action::W ? 1 : 0);
                    candidate.hotspot = node.hotspot + get_location_penalty(next_state.location);
                    candidate.partial_score = partial_score(candidate);

                    const uint64_t key = pack_repair_key(candidate.state.location, candidate.state.orientation, candidate.time);
                    auto best_it = best_partial.find(key);
                    if (best_it != best_partial.end() && best_it->second <= candidate.partial_score)
                    {
                        continue;
                    }

                    nodes.push_back(candidate);
                    const int new_index = static_cast<int>(nodes.size()) - 1;
                    best_partial[key] = candidate.partial_score;
                    next_frontier.push_back(new_index);
                }
            }

            if (next_frontier.empty())
            {
                return false;
            }

            std::sort(next_frontier.begin(), next_frontier.end(), [&](int lhs, int rhs) {
                const RepairNode& a = nodes[lhs];
                const RepairNode& b = nodes[rhs];
                if (a.partial_score == b.partial_score)
                {
                    return a.wait_count < b.wait_count;
                }
                return a.partial_score < b.partial_score;
            });
            if (static_cast<int>(next_frontier.size()) > beam_width)
            {
                next_frontier.resize(beam_width);
            }
            frontier.swap(next_frontier);
        }

        if (frontier.empty())
        {
            return false;
        }

        std::vector<State> old_states;
        old_states.reserve(repair_horizon + 1);
        for (int time = 0; time <= repair_horizon; time++)
        {
            old_states.push_back(states_by_time[time][agent_id]);
        }
        std::vector<Action> old_actions(current_actions[agent_id].begin(), current_actions[agent_id].begin() + repair_horizon);
        const int old_score = current_terminal_score(env, old_actions, old_states, goal_loc, cfg);

        int best_idx = -1;
        int best_score = std::numeric_limits<int>::max();
        for (int node_idx : frontier)
        {
            const RepairNode& node = nodes[node_idx];
            const int score = estimate_assignment_eta(env, node.state, goal_loc) * 32 +
                              node.wait_count * cfg.repair_wait_penalty +
                              node.hotspot / std::max(1, node.time);
            if (score < best_score)
            {
                best_score = score;
                best_idx = node_idx;
            }
        }

        if (best_idx == -1 || best_score >= old_score)
        {
            return false;
        }

        replacement = current_actions[agent_id];
        int cursor = best_idx;
        while (cursor > 0)
        {
            const RepairNode& node = nodes[cursor];
            replacement[node.time - 1] = node.action;
            cursor = node.parent;
        }
        return true;
    }

    static void apply_bounded_repairs(SharedEnvironment* env,
                                      std::vector<std::vector<Action>>& actions,
                                      const std::vector<State>& original_states)
    {
        const RuntimeConfig& cfg = get_runtime_config(env);
        if (!cfg.use_repair || cfg.repair_agent_limit <= 0 || actions.empty())
        {
            return;
        }

        std::vector<std::vector<State>> states_by_time = rollout_window_states(env, original_states, actions);
        const std::vector<RepairCandidate> candidates = select_repair_candidates(env, actions, states_by_time);
        for (const RepairCandidate& candidate : candidates)
        {
            std::vector<Action> replacement;
            if (!repair_agent_plan(env, candidate.agent_id, candidate.goal_loc, cfg, states_by_time, actions, replacement))
            {
                continue;
            }
            actions[candidate.agent_id] = replacement;
            states_by_time = rollout_window_states(env, original_states, actions);
        }
    }

    /**
     * @brief Default planner initialization
     * 
     * @param preprocess_time_limit time limit for preprocessing in milliseconds
     * @param env shared environment object
     * 
     * The initialization function initializes the default planner data structures and heuristics tables.
     */
    void initialize(int preprocess_time_limit, SharedEnvironment* env){
            initialize_runtime(env);
            initialize_assets(env);
            //initialise all required data structures
            assert(env->num_of_agents != 0);
            p.resize(env->num_of_agents);
            decision.resize(env->map.size(), -1);
            prev_states.resize(env->num_of_agents);
            next_states.resize(env->num_of_agents);
            decided.resize(env->num_of_agents,DCR({-1,DONE::DONE}));
            occupied.resize(env->map.size(),false);
            checked.resize(env->num_of_agents,false);
            ids.resize(env->num_of_agents);
            require_guide_path.resize(env->num_of_agents,false);
            for (int i = 0; i < ids.size();i++){
                ids[i] = i;
            }

            // initialise the heuristics tables containers
            init_heuristics(env);
            mt1.seed(0);
            srand(0);

            new (&trajLNS) TrajLNS(env, global_heuristictable, global_neighbors);
            trajLNS.init_mem();

            //assign intial priority to each agent
            std::shuffle(ids.begin(), ids.end(), mt1);
            for (int i = 0; i < ids.size();i++){
                p[ids[i]] = ((double)(ids.size() - i))/((double)(ids.size()+1));
            }
            p_copy = p;

            // Phase 2A: Aggressively precompute heuristic tables using the full preprocessing budget
            // Only mark done if task_pool had actual content (won't skip deferred plan() precompute)
            {
                auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - env->plan_start_time).count();
                int remaining_ms = preprocess_time_limit - static_cast<int>(elapsed);
                if (remaining_ms > 2000 && !env->task_pool.empty()) {
                    precompute_heuristics(env, remaining_ms - 500);
                    precompute_done = true;
                }
            }
            return;
    };

    /**
     * @brief Default planner plan function
     * 
     * @param time_limit time limit for planning in milliseconds
     * @param actions vector of actions to be populated by the planner
     * @param env shared environment object
     * @param num_steps number of steps to plan
     * 
     * The plan function is the main function of the default planner. 
     * It computes the actions for the agents based on the current state of the environment.
     * The function first checks assignments/goal location changes and perform the necessary updates.
     * It then computes and optimises traffic flow optimised guide paths for the agents.
     * Finally, it computes the actions for the agents using PIBT that follows the guide path heuristics and returns the actions.
     * Note that the default planner ignores the turning action costs, and post-processes turning actions as additional delays on top of original plan.
     */
    void plan(int time_limit, std::vector<std::vector<Action>> & actions,
                         SharedEnvironment* env, int num_steps){
        actions.clear();
        if (env == nullptr || env->num_of_agents <= 0){
            return;
        }
        initialize_runtime(env);
        initialize_assets(env);
        const RuntimeConfig& cfg = get_runtime_config(env);

        // Deferred precomputation: if task_pool was empty at init, do it on first plan()
        if (!precompute_done && !env->task_pool.empty()){
            int precomp_budget = std::min(time_limit / 4, 250); // max 25% of plan budget, capped at 250ms
            precompute_heuristics(env, precomp_budget);
            precompute_done = true;
        }

        actions.resize(env->num_of_agents);
        num_steps = std::max(1, std::min(num_steps, cfg.planner_window));
        if (num_steps <= 0){
            return;
        }

        const auto episode_start = std::chrono::steady_clock::now();
        int pibt_time = PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents/100;
        if (pibt_time <= 0){
            pibt_time = 1;
        }
        const int flow_budget_ms = std::max(0, time_limit - pibt_time * num_steps - TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
        TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

        std::vector<double> local_priority = p;

        const std::vector<State> original_states = env->curr_states;
        const int original_timestep = env->curr_timestep;
        const std::vector<DCR> original_decided = decided;

        // Fresh execution tracking for each multi-step planning episode:
        // no ongoing orientation-compensation actions are carried across episodes.
        decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));

        // --- One-time setup for this planning episode ---
        initialize_dummy_goals_if_needed(env);
        setup_multistep_episode_state(env, flow_end_time, local_priority);
        const auto after_setup = std::chrono::steady_clock::now();
        const int guide_updates = update_guide_paths_once_for_multistep(env, flow_end_time);
        const auto after_guide = std::chrono::steady_clock::now();

        // commit only cross-episode priority update (internal rollout keeps using local_priority only)
        p = local_priority;

        for (int step = 0; step < num_steps; step++){
            std::vector<Action> one_step_actions;

            // After step 0, only run PIBT + rollout (no guide path recompute and no FW)
            if (step > 0){
                refresh_multistep_step_state(env, local_priority);
            }

            run_multistep_pibt_once(env, local_priority, one_step_actions);

            append_actions_and_rollout_states(env, actions, one_step_actions);
        }
        const auto after_pibt = std::chrono::steady_clock::now();

        const auto repair_start = std::chrono::steady_clock::now();
        apply_bounded_repairs(env, actions, original_states);
        const auto after_repair = std::chrono::steady_clock::now();

        // restore env state after internal rollout simulation
        env->curr_states = original_states;
        env->curr_timestep = original_timestep;
        decided = original_decided;

        if (profiling_enabled(env))
        {
            const auto setup_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(after_setup - episode_start).count();
            const auto guide_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(after_guide - after_setup).count();
            const auto pibt_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(after_pibt - after_guide).count();
            const auto repair_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(after_repair - repair_start).count();
            const auto total_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(after_repair - episode_start).count();
            std::cout << "[Profile][Planner] t=" << original_timestep
                      << " limit_ms=" << time_limit
                      << " steps=" << num_steps
                      << " setup_ms=" << setup_elapsed_ms
                      << " guide_ms=" << guide_elapsed_ms
                      << " pibt_ms=" << pibt_elapsed_ms
                      << " repair_ms=" << repair_elapsed_ms
                      << " total_ms=" << total_elapsed_ms
                      << " guide_updates=" << guide_updates << "/" << cfg.max_guide_updates
                      << " assets=" << (assets_loaded() ? "1" : "0")
                      << std::endl;
        }
    }
}
