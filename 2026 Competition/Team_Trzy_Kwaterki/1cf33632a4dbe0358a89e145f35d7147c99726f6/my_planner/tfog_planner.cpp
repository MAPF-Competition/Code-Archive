// FORK of default_planner/planner.cpp (utils/fork_tfog.py) — namespace TFOG, ours to modify.
// Default planner baseline implementation.
//
// For each planning episode, this module updates guide paths with a bounded
// traffic-flow phase (Frank-Wolfe optimisation), then runs PIBT to produce
// a multi-step plan. Internal rollout builds future steps; the environment
// snapshot is restored after planning.
//
// References:
//   Chen, Z., Harabor, D., Li, J., & Stuckey, P. J. (2024). Traffic flow
//   optimisation for lifelong multi-agent path finding. AAAI Conference on
//   Artificial Intelligence, Vol. 38, No. 18, pp. 20674-20682.
//   https://ojs.aaai.org/index.php/AAAI/article/view/30054/31856
//
//   Okumura, K., et al. (2022). Priority Inheritance with Backtracking (PIBT)
//   for iterative multi-agent path finding. Artificial Intelligence, Vol. 310.

#include "tfog_planner.h"
#include "tfog_heuristics.h"
#include "SharedEnv.h"
#include "tfog_pibt.h"
#include "tfog_flow.h"
#include "tfog_utils.h"
#include "tfog_const.h"
#include "lever_config.h"
#include <chrono>
#include <iostream>
#include <random>


namespace TFOG{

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

    // DELAY-FREEZE (LORR_TFOG_DELAYFREEZE): a currently-delayed agent cannot execute
    // anything this window (the executor STOPs it; room delays run 10-30 ticks vs a
    // ~12-tick window, expected residual ~11). Baseline PIBT plans THROUGH it — the
    // frozen cell looks pushable, followers commit FW into it and stall in a cascade.
    // Fix: pre-decide the delayed agent to hold its cell (same decision/next_states
    // mechanism the carried-action NOT_DONE path uses), so PIBT routes AROUND it.
    static bool agent_frozen(const SharedEnvironment* env, int i)
    {
        return i < static_cast<int>(env->system_states.size()) &&
               env->system_states[i].delay.inDelay;
    }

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
            dummy_goals.at(i) = env->start_states.at(i).location;
        }
    }

    static int knob_dfreeze()   // lazy: lever_config is loaded before the first plan()
    {
        static int v = lever_config::get_int("LORR_TFOG_DELAYFREEZE");
        return v;
    }

    static void setup_multistep_episode_state(SharedEnvironment* env, TimePoint flow_end_time,
                                              std::vector<double>& local_priority)
    {
        prev_decision.clear();
        prev_decision.resize(env->map.size(), -1);
        for(int i=0; i<env->num_of_agents; i++)
        {
            // initialise heuristic tables for goals
            if (std::chrono::steady_clock::now() < flow_end_time){
                for (int j = 0; j < env->goal_locations[i].size(); j++)
                {
                    int goal_loc = env->goal_locations[i][j].first;
                    if (trajLNS.heuristics.find(goal_loc) == trajLNS.heuristics.end() ||
                        trajLNS.heuristics[goal_loc].empty()){
                        init_heuristic(trajLNS.heuristics[goal_loc], env, goal_loc);
                    }
                }
            }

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
            assert(env->start_states[i].location >=0);
            prev_states[i] = env->start_states[i];
            next_states[i] = State();
            prev_decision[env->start_states[i].location] = i;
            if (decided[i].loc == -1){
                decided[i].loc = env->start_states[i].location;
                assert(decided[i].state == DONE::DONE);
            }
            if (prev_states[i].location == decided[i].loc){
                decided[i].state = DONE::DONE;
            }
            if (decided[i].state == DONE::NOT_DONE){
                decision.at(decided[i].loc) = i;
                next_states[i] = State(decided[i].loc,-1,-1);
            }
            if (knob_dfreeze() && next_states[i].location == -1 && agent_frozen(env, i)){
                decision.at(prev_states[i].location) = i;
                next_states[i] = State(prev_states[i].location,-1,-1);
            }

            // cross-episode priority update
            if(require_guide_path[i])
                local_priority[i] = p_copy[i];
            else if (!env->goal_locations[i].empty())
                local_priority[i] = local_priority[i]+1;

            if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1){
                local_priority[i] = local_priority[i] + 10;
            }
        }
    }

    static void update_guide_paths_once_for_multistep(SharedEnvironment* env, TimePoint flow_end_time)
    {
        // one-time guide-path update for goal-changed agents.
        // E55b: this loop was the dominant Amdahl serializer (fulfill 46%
        // serial, 859k serial replans). Batch the goal-changed agents and
        // replan them with the same parallel relaxation frank_wolfe uses.
        // Preserves order (deterministic given require_guide_path order).
        auto prof_boot0 = std::chrono::steady_clock::now();
        std::vector<int> boot_agents;
        boot_agents.reserve(env->num_of_agents);
        for (int i = 0; i < env->num_of_agents; i++)
            if (require_guide_path[i]) boot_agents.push_back(i);
        g_prof_boot_replans += batch_bootstrap(trajLNS, boot_agents, flow_end_time);
        g_prof_boot_us += std::chrono::duration_cast<std::chrono::microseconds>(
                              std::chrono::steady_clock::now() - prof_boot0).count();

        // one-time FW optimization in the flow allocation phase
        std::unordered_set<int> updated;
        frank_wolfe(trajLNS, updated, flow_end_time);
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

            assert(env->start_states[i].location >=0);
            prev_states[i] = env->start_states[i];
            next_states[i] = State();
            prev_decision[env->start_states[i].location] = i;

            if (prev_states[i].location == decided[i].loc){
                decided[i].state = DONE::DONE;
            }
            if (decided[i].state == DONE::NOT_DONE){
                decision.at(decided[i].loc) = i;
                next_states[i] = State(decided[i].loc,-1,-1);
            }
            if (knob_dfreeze() && next_states[i].location == -1 && agent_frozen(env, i)){
                decision.at(prev_states[i].location) = i;
                next_states[i] = State(prev_states[i].location,-1,-1);
            }

            if (!env->goal_locations[i].empty() && trajLNS.neighbors[env->start_states[i].location].size() == 1){
                local_priority[i] = local_priority[i] + 10;
            }
        }
    }

    static void run_multistep_pibt_once(SharedEnvironment* env, std::vector<double>& local_priority,
                                        std::vector<Action>& one_step_actions)
    {
        const auto start_time = std::chrono::steady_clock::now();
        // LORR_PIBT_SHUF: randomize the processing order among EQUAL-priority agents
        // each round. The default std::sort is deterministic in index order for ties,
        // a structural bias (low-index agents always win equal-priority conflicts) the
        // RNG-seed probe could not reveal — a candidate cause of the top-left drift.
        static int g_pibt_shuf = []{ const char* v=getenv("LORR_PIBT_SHUF"); return v?atoi(v):0; }();
        if (g_pibt_shuf) {
            std::shuffle(ids.begin(), ids.end(), mt1);
            std::stable_sort(ids.begin(), ids.end(), [&](int a, int b){
                return local_priority.at(a) > local_priority.at(b); });
        } else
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

        const auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start_time).count();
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
            rolled_states[aid] = rollout_next_state(env->start_states[aid], one_step_actions[aid], env);
        }
        env->start_states = rolled_states;
        env->curr_timestep += 1;
    }

    // --- Small-map receding-horizon ensemble (LORR_SMALL_ENSK/ENSH/ENSJ) helpers ---

    // Rebuild the transient per-rollout state so another trial can start from the
    // same snapshot. Mirrors the transient part of setup_multistep_episode_state
    // (fresh carried-action state, position claims, delay-freeze pre-decisions).
    // decision[] needs no reset: every PIBT step clears its claims after extracting
    // actions, so it is all -1 between steps/trials.
    static void reset_trial_state(SharedEnvironment* env)
    {
        prev_decision.clear();
        prev_decision.resize(env->map.size(), -1);
        for (int i = 0; i < env->num_of_agents; i++){
            prev_states[i] = env->start_states[i];
            next_states[i] = State();
            prev_decision[env->start_states[i].location] = i;
            decided[i] = DCR({env->start_states[i].location, DONE::DONE});
            if (knob_dfreeze() && agent_frozen(env, i)){
                decision.at(prev_states[i].location) = i;
                next_states[i] = State(prev_states[i].location,-1,-1);
            }
        }
    }

    // End-state quality of a rolled-out trial: negative total guide-distance of
    // tasked agents to their current errand. The start term is constant across
    // trials (same snapshot), so ranking by end-state distance == ranking by
    // window progress.
    static double trial_score(SharedEnvironment* env)
    {
        double s = 0.0;
        for (int i = 0; i < env->num_of_agents; i++){
            if (env->goal_locations[i].empty()) continue;
            s -= get_gp_h(trajLNS, i, env->start_states[i].location);
        }
        return s;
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
            { const char* sv = getenv("LORR_SRAND"); const unsigned sd = sv ? (unsigned)atoi(sv) : 0u;
              mt1.seed(sd); srand(sd); }   // LORR_SRAND: probe whether the top-left clutch is RNG-symmetry-break (moves) vs structural (stays)

            new (&trajLNS) TrajLNS(env, global_heuristictable, global_neighbors);
            trajLNS.init_mem();

            //assign intial priority to each agent
            std::shuffle(ids.begin(), ids.end(), mt1);
            for (int i = 0; i < ids.size();i++){
                p[ids[i]] = ((double)(ids.size() - i))/((double)(ids.size()+1));
            }
            p_copy = p;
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
        //cout<<"num of steps to plan "<<num_steps<<endl;
        if (env == nullptr || env->num_of_agents <= 0){
            return;
        }

        actions.resize(env->num_of_agents);
        if (num_steps <= 0){
            return;
        }

        const auto episode_start = std::chrono::steady_clock::now();
        const TimePoint episode_deadline = episode_start + std::chrono::milliseconds(std::max(0, time_limit));
        int pibt_time = PIBT_RUNTIME_PER_100_AGENTS * env->num_of_agents/100;
        if (pibt_time <= 0){
            pibt_time = 1;
        }
        // Ensemble levers (read once; lever_config is loaded before the first plan).
        static const int knob_ensk = lever_config::get_int("LORR_SMALL_ENSK");
        static const int knob_ensh = lever_config::get_int("LORR_SMALL_ENSH");
        static const int knob_ensj = lever_config::get_int("LORR_SMALL_ENSJ");
        const int ens_K = std::max(1, knob_ensk);
        const int ens_H = std::max(num_steps, knob_ensh);
        // With the ensemble on, the PIBT phase runs K*H steps, not num_steps —
        // reserve accordingly (capped at 60% of the budget so FW keeps a floor;
        // trials degrade gracefully to trial 0 under the deadline guard anyway).
        const int pibt_reserve = (ens_K > 1)
            ? std::min(time_limit * 6 / 10, pibt_time * ens_K * ens_H)
            : pibt_time * num_steps;
        const int flow_budget_ms = std::max(0, time_limit - std::max(MIN_PIBT_TIME, pibt_reserve) - TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE);
        TimePoint flow_end_time = episode_start + std::chrono::milliseconds(flow_budget_ms);

        std::vector<double> local_priority = p;

        const std::vector<State> original_states = env->start_states;
        const int original_timestep = env->curr_timestep;
        const std::vector<DCR> original_decided = decided;

        // Fresh execution tracking for each multi-step planning episode:
        // no ongoing orientation-compensation actions are carried across episodes.
        decided.assign(env->num_of_agents, DCR({-1, DONE::DONE}));

        // --- One-time setup for this planning episode ---
        initialize_dummy_goals_if_needed(env);
        update_phys_density(env);   // live agents-per-tile for the LORR_TFOG_DENSW guide tax
        setup_multistep_episode_state(env, flow_end_time, local_priority);
        update_guide_paths_once_for_multistep(env, flow_end_time);

        const auto after_setup = std::chrono::steady_clock::now();
        const auto setup_elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(after_setup - episode_start).count();
        // commit only cross-episode priority update (internal rollout keeps using local_priority only)
        p = local_priority;

        // Small-map receding-horizon ensemble: roll K independent PIBT trials over a
        // horizon of H >= num_steps steps, score each by end-state guide distance,
        // and commit the first num_steps actions of the winner. Trial 0 reproduces
        // the baseline rollout exactly (same rand() stream position), so with a sane
        // score the ensemble can only improve on baseline. Variation across trials
        // comes from the successor rand() tie-breakers advancing the stream, plus an
        // optional deterministic priority jitter (LORR_SMALL_ENSJ, units of 0.01).
        // The planner uses <1% of its 1000 ms budget on small maps — K*H PIBT steps
        // at 50-200 agents are microseconds each; deadline-guarded regardless.
        // (knobs hoisted above the flow-budget computation.)
        const int K = ens_K;
        const int H = ens_H;

        if (K == 1 && H == num_steps){
            for (int step = 0; step < num_steps; step++){
                if (std::chrono::steady_clock::now() >= episode_deadline){
                    break;
                }
                std::vector<Action> one_step_actions;
                // After step 0, only run PIBT + rollout (no guide path recompute and no FW)
                if (step > 0){
                    refresh_multistep_step_state(env, local_priority);
                }
                run_multistep_pibt_once(env, local_priority, one_step_actions);
                append_actions_and_rollout_states(env, actions, one_step_actions);
            }
        } else {
            const std::vector<double> lp0 = local_priority;
            std::vector<std::vector<Action>> best;
            double best_score = 0.0;
            bool have_best = false;
            int picked = -1;
            for (int k = 0; k < K; k++){
                if (std::chrono::steady_clock::now() >= episode_deadline)
                    break;
                if (k > 0){
                    env->start_states = original_states;
                    env->curr_timestep = original_timestep;
                    reset_trial_state(env);
                }
                std::vector<double> lp = lp0;
                // LORR_SMALL_ENSMODE=1: give trials genuinely different priority
                // ORDERS (PIBT push hierarchies), not just rand() tie-breaks —
                // k%4==0 default, 1 closest-to-goal-first, 2 farthest-first,
                // 3 jittered default. Goal-less agents keep their tiny p_copy
                // base so they always sort below tasked agents.
                static const int knob_ensmode = lever_config::get_int("LORR_SMALL_ENSMODE");
                const int mode = (k == 0 || !knob_ensmode) ? 0 : (k % 4);
                if (mode == 1 || mode == 2){
                    for (int i = 0; i < env->num_of_agents; i++){
                        if (env->goal_locations[i].empty()) continue;
                        const double d = (double)get_gp_h(trajLNS, i, original_states[i].location);
                        lp[i] = 1e6 + (mode == 1 ? -d : d);
                    }
                } else if (k > 0 && (knob_ensj > 0 || mode == 3)){
                    std::mt19937 rng(1000003u * (unsigned)original_timestep + (unsigned)k);
                    std::uniform_real_distribution<double> jit(0.0, 0.01 * std::max(knob_ensj, 50));
                    for (auto& v : lp) v += jit(rng);
                }
                std::vector<std::vector<Action>> trial(env->num_of_agents);
                int steps_done = 0;
                for (int step = 0; step < H; step++){
                    if (std::chrono::steady_clock::now() >= episode_deadline)
                        break;
                    std::vector<Action> one_step_actions;
                    if (step > 0)
                        refresh_multistep_step_state(env, lp);
                    run_multistep_pibt_once(env, lp, one_step_actions);
                    append_actions_and_rollout_states(env, trial, one_step_actions);
                    steps_done++;
                }
                if (steps_done == 0)
                    break;
                const double s = trial_score(env);
                // partial trials (deadline) only count as a k==0 fallback
                if ((!have_best && k == 0) || (steps_done == H && (!have_best || s > best_score))){
                    best_score = s;
                    best = std::move(trial);
                    have_best = true;
                    picked = k;
                }
            }
            if (have_best){
                for (int aid = 0; aid < env->num_of_agents; aid++){
                    auto& src = best[aid];
                    if ((int)src.size() > num_steps)
                        src.resize(num_steps);
                    actions[aid] = std::move(src);
                }
            }
            static const bool ens_log = getenv("LORR_ENS_LOG") != nullptr;
            if (ens_log)
                std::cerr << "[ens t" << original_timestep << "] picked=" << picked
                          << " score=" << best_score << std::endl;
        }

        // restore env state after internal rollout simulation
        env->start_states = original_states;
        env->curr_timestep = original_timestep;
        decided = original_decided;
    }

    // Total Frank-Wolfe flow through a cell = sum of outgoing-edge usage.
    int cell_flow(int loc)
    {
        if (loc < 0 || loc >= (int)trajLNS.flow.size())
            return 0;
        const Int4& f = trajLNS.flow[loc];
        return f.d[0] + f.d[1] + f.d[2] + f.d[3];
    }

    // Peak CONTRAFLOW at a cell = max over its 4 edges of f[v->nbr]*f[nbr->v]
    // (the exact op_flow term the guide-path astar minimises, tfog_search.cpp:111
    // — Chen et al. 2024 GPsvc). This is the two-way-corridor failure mode as a
    // number: ~0 on one-way or empty edges, large only where opposing guide
    // flows collide on a narrow link. The scheduler reads it (1 round stale) and
    // penalises assignments whose route adds to high-contraflow narrow cells.
    int cell_contraflow(int loc)
    {
        if (loc < 0 || loc >= (int)trajLNS.flow.size())
            return 0;
        int nbrs[4];
        getNeighborLocs(&trajLNS.neighbors, nbrs, loc);
        int best = 0;
        for (int i = 0; i < 4; i++) {
            const int nxt = nbrs[i];
            if (nxt < 0 || nxt >= (int)trajLNS.flow.size()) continue;
            const int d = get_d(nxt - loc, trajLNS.env);
            if (d < 0 || d > 3) continue;
            const int cf = trajLNS.flow[loc].d[d] * trajLNS.flow[nxt].d[(d + 2) % 4];
            if (cf > best) best = cf;
        }
        return best;
    }

    // Opposing FW flow on the directed edge from->to: the guide-path flow
    // leaving `to` back toward `from`. This is the traffic a candidate moving
    // from->to would fight head-on (the marginal contraflow it adds). Pure
    // directional signal, any width — 0 unless a real opposing stream exists.
    int opposing_flow(int from, int to)
    {
        if (to < 0 || to >= (int)trajLNS.flow.size()) return 0;
        const int d = get_d(to - from, trajLNS.env);
        if (d < 0 || d > 3) return 0;
        return trajLNS.flow[to].d[(d + 2) % 4];
    }
}
