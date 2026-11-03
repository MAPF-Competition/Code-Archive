#include "pibt.h"
#include "default_planner/heuristics.h"
#include <chrono>
#include <cstdlib>

namespace MyPlanner
{

static std::mt19937 pibt_rng;
std::vector<int> pibt_guidance_next;

// ---- Operation helpers ----

static Operation make_op(SharedEnvironment* env, int loc, int ori,
    int goal, const std::vector<Action>& seq)
{
    int moves[4] = {1, env->cols, -1, -env->cols};
    int cur_loc = loc, cur_ori = ori;
    for (Action a : seq) {
        if (a == Action::FW) cur_loc += moves[cur_ori];
        else if (a == Action::CR) cur_ori = (cur_ori + 1) % 4;
        else if (a == Action::CCR) cur_ori = (cur_ori - 1 + 4) % 4;
    }
    int h = (goal >= 0) ? DefaultPlanner::get_h(env, cur_loc, goal) : 0;
    return {seq, cur_loc, cur_ori, h};
}

static bool op_valid(SharedEnvironment* env, int loc, int ori,
    const std::vector<Action>& seq)
{
    int moves[4] = {1, env->cols, -1, -env->cols};
    int cur_loc = loc, cur_ori = ori, cols = env->cols, rows = env->rows;
    for (Action a : seq) {
        if (a == Action::FW) {
            int next = cur_loc + moves[cur_ori];
            int nr = next / cols, nc = next % cols;
            int cr = cur_loc / cols, cc = cur_loc % cols;
            if (abs(nr - cr) + abs(nc - cc) != 1) return false;
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) return false;
            if (env->map[next] == 1) return false;
            cur_loc = next;
        } else if (a == Action::CR) cur_ori = (cur_ori + 1) % 4;
        else if (a == Action::CCR) cur_ori = (cur_ori - 1 + 4) % 4;
    }
    return true;
}

static void generate_ops(SharedEnvironment* env, int loc, int ori,
    int goal, const std::vector<Action>& inherited,
    std::vector<Operation>& out)
{
    out.clear();
    if (!inherited.empty() && op_valid(env, loc, ori, inherited))
        out.push_back(make_op(env, loc, ori, goal, inherited));

    static std::vector<std::vector<Action>> templates = {
        {Action::FW}, {Action::W}, {Action::CR}, {Action::CCR},
        {Action::CR, Action::FW}, {Action::CCR, Action::FW},
        {Action::CR, Action::CR, Action::FW}, {Action::CCR, Action::CCR, Action::FW},
    };
    for (auto& seq : templates)
        if (op_valid(env, loc, ori, seq))
            out.push_back(make_op(env, loc, ori, goal, seq));
}

// ---- Swap detection (from lacam3/lllg reference) ----

static bool is_swap_required(const std::vector<int>& occ_now,
    SharedEnvironment* env, int pusher, int puller,
    int v_pusher_loc, int v_puller_loc,
    const std::vector<int>& goal_locs, const std::vector<bool>&)
{
    int v_pusher = v_pusher_loc, v_puller = v_puller_loc, tmp = -1;
    int c = env->cols;
    // Neighbors for a location (4-dir): right, down, left, up
    auto ngh = [&](int l, std::vector<int>& out) {
        int r = l/c, co = l%c;
        out.clear();
        if (co > 0 && env->map[l-1]==0) out.push_back(l-1);
        if (co+1 < c && env->map[l+1]==0) out.push_back(l+1);
        if (r > 0 && env->map[l-c]==0) out.push_back(l-c);
        if (r+1 < env->rows && env->map[l+c]==0) out.push_back(l+c);
    };
    std::vector<int> nb;
    int pusher_goal = goal_locs[pusher] >= 0 ? goal_locs[pusher] : -1;
    int puller_goal = goal_locs[puller] >= 0 ? goal_locs[puller] : -1;

    while (DefaultPlanner::get_h(env, v_puller, pusher_goal)
           < DefaultPlanner::get_h(env, v_pusher, pusher_goal)) {
        ngh(v_puller, nb);
        int n = (int)nb.size();
        for (int u : nb) {
            int i = occ_now[u];
            if (u == v_pusher || ((int)nb.size() == 1 && i >= 0
                && goal_locs[i] == u)) n--;
            else tmp = u;
        }
        if (n >= 2) return false;
        if (n <= 0) break;
        v_pusher = v_puller; v_puller = tmp;
    }
    return (DefaultPlanner::get_h(env, v_pusher, puller_goal)
            < DefaultPlanner::get_h(env, v_puller, puller_goal))
        && (DefaultPlanner::get_h(env, v_pusher, pusher_goal) == 0
            || DefaultPlanner::get_h(env, v_puller, pusher_goal)
               < DefaultPlanner::get_h(env, v_pusher, pusher_goal));
}

static bool is_swap_possible(const std::vector<int>& occ_now,
    SharedEnvironment* env, int v_pusher_origin, int v_puller_origin,
    const std::vector<int>& goal_locs)
{
    int v_pusher = v_pusher_origin, v_puller = v_puller_origin, tmp = -1;
    int c = env->cols;
    auto ngh = [&](int l, std::vector<int>& out) {
        int r = l/c, co = l%c;
        out.clear();
        if (co > 0 && env->map[l-1]==0) out.push_back(l-1);
        if (co+1 < c && env->map[l+1]==0) out.push_back(l+1);
        if (r > 0 && env->map[l-c]==0) out.push_back(l-c);
        if (r+1 < env->rows && env->map[l+c]==0) out.push_back(l+c);
    };
    std::vector<int> nb;
    while (v_puller != v_pusher_origin) {
        ngh(v_puller, nb);
        int n = (int)nb.size();
        for (int u : nb) {
            int i = occ_now[u];
            if (u == v_pusher || ((int)nb.size() == 1 && i >= 0
                && goal_locs[i] == u)) n--;
            else tmp = u;
        }
        if (n >= 2) return true;
        if (n <= 0) return false;
        v_pusher = v_puller; v_puller = tmp;
    }
    return false;
}

// ---- Causal ePIBT with swap (from reference) ----

static bool causal_epibt(int curr_id, int higher_id,
    std::vector<State>& prev_states, std::vector<State>& next_states,
    std::vector<Operation>& curr_ops, std::vector<Operation>& inherited_ops,
    PIBTState& ps, SharedEnvironment* env,
    std::vector<int>& goal_locs, int num_agents)
{
    int prev_loc = prev_states[curr_id].location;
    int prev_ori = prev_states[curr_id].orientation;

    if (prev_loc < 0 || prev_loc >= (int)env->map.size()) {
        next_states[curr_id].location = prev_loc;
        next_states[curr_id].orientation = prev_ori;
        return true;
    }

    if (higher_id == -1)
        ps.occupied_next[prev_loc] = curr_id;

    int goal = goal_locs[curr_id];
    std::vector<Operation> ops;
    generate_ops(env, prev_loc, prev_ori, goal,
        inherited_ops[curr_id].actions, ops);

    if (ops.empty()) {
        next_states[curr_id].location = prev_loc;
        next_states[curr_id].orientation = prev_ori;
        curr_ops[curr_id] = {{Action::W}, prev_loc, prev_ori, 0};
        ps.occupied_next[prev_loc] = curr_id;
        return true;
    }

    // Sort: primary = guidance cost (0 if follows guidance), then heuristic, then inherited, then FW-first
    std::sort(ops.begin(), ops.end(),
        [&](const Operation& a, const Operation& b) {
            // Guidance as primary cost
            bool a_g = (curr_id < (int)pibt_guidance_next.size() &&
                       pibt_guidance_next[curr_id] >= 0 &&
                       a.end_location == pibt_guidance_next[curr_id]);
            bool b_g = (curr_id < (int)pibt_guidance_next.size() &&
                       pibt_guidance_next[curr_id] >= 0 &&
                       b.end_location == pibt_guidance_next[curr_id]);
            if (a_g != b_g) return a_g > b_g;
            // Heuristic
            if (a.heuristic != b.heuristic) return a.heuristic < b.heuristic;
            // Inherited ops
            bool a_inh = (inherited_ops[curr_id].actions == a.actions);
            bool b_inh = (inherited_ops[curr_id].actions == b.actions);
            if (a_inh != b_inh) return a_inh > b_inh;
            // FW-first
            bool a_fw = !a.actions.empty() && a.actions[0] == Action::FW;
            bool b_fw = !b.actions.empty() && b.actions[0] == Action::FW;
            if (a_fw != b_fw) return a_fw > b_fw;
            // Random tie-breaking
            return ps.tie_breakers[a.end_location] < ps.tie_breakers[b.end_location];
        });

    // Swap: detect if best candidate triggers swap
    int best_loc = ops[0].end_location;
    int swap_agent = -1;
    if (best_loc != prev_loc) {
        int j = ps.occupied_now[best_loc];
        if (j >= 0 && j < num_agents && next_states[j].location == -1
            && best_loc != prev_states[j].location) {
            bool need_swap = is_swap_required(ps.occupied_now, env, curr_id, j,
                prev_loc, prev_states[j].location, goal_locs, {});
            bool swap_possible = is_swap_possible(ps.occupied_now, env,
                prev_states[j].location, prev_loc, goal_locs);
            if (need_swap && swap_possible)
                swap_agent = j;
        }
    }

    // If swap, reverse the ops so agent tries to move opposite direction first
    if (swap_agent >= 0)
        std::reverse(ops.begin(), ops.end());

    for (auto& op : ops) {
        int tgt = op.end_location;
        int occ = ps.occupied_next[tgt];

        if (occ >= 0) {
            if (occ == curr_id) {
                next_states[curr_id].location = tgt;
                next_states[curr_id].orientation = op.end_orientation;
                curr_ops[curr_id] = op;
                ps.occupied_next[prev_loc] = -1;
                return true;
            }
            if (occ >= 0 && occ < num_agents && curr_id < occ) {
                int prev_loc_occ = prev_states[occ].location;
                ps.occupied_next[prev_loc_occ] = -1;
                if (!causal_epibt(occ, curr_id, prev_states, next_states,
                    curr_ops, inherited_ops, ps, env, goal_locs, num_agents)) {
                    ps.occupied_next[prev_loc_occ] = occ;
                    continue;
                }
                ps.occupied_next[prev_loc_occ] = occ;
            }
            continue;
        }

        // No conflict: reserve
        next_states[curr_id].location = tgt;
        next_states[curr_id].orientation = op.end_orientation;
        curr_ops[curr_id] = op;
        ps.occupied_next[tgt] = curr_id;

        // Swap operation: pull the swap agent through
        if (swap_agent >= 0 && next_states[swap_agent].location == -1
            && ps.occupied_next[prev_loc] == -1) {
            ps.occupied_next[prev_loc] = swap_agent;
            next_states[swap_agent].location = prev_loc;
            next_states[swap_agent].orientation = prev_states[swap_agent].orientation;
            curr_ops[swap_agent] = {{Action::W}, prev_loc, prev_states[swap_agent].orientation, 0};
        }
        return true;
    }

    // Fallback
    next_states[curr_id].location = prev_loc;
    next_states[curr_id].orientation = prev_ori;
    curr_ops[curr_id] = {{Action::W}, prev_loc, prev_ori, 0};
    ps.occupied_next[prev_loc] = curr_id;
    return true;
}

// ---- Multi-step plan and single-step config generator ----

void pibt_plan(int time_limit, std::vector<std::vector<Action>>& actions,
               SharedEnvironment* env, int num_steps)
{
    pibt_rng.seed(0);
    auto endtime = std::chrono::steady_clock::now()
        + std::chrono::milliseconds(time_limit);

    int num_agents = env->num_of_agents;
    std::vector<bool> has_goal(num_agents, false);
    std::vector<int> goal_locs(num_agents, -1);
    for (int i = 0; i < num_agents; i++) {
        if (!env->goal_locations[i].empty()) {
            goal_locs[i] = env->goal_locations[i].front().first;
            has_goal[i] = true;
        }
    }

    PIBTState ps;
    ps.resize(env->map.size());
    std::vector<State> prev_states = env->curr_states;
    std::vector<Operation> curr_ops(num_agents);
    std::vector<Operation> inherited_ops(num_agents);
    actions.assign(num_agents, std::vector<Action>());

    for (int step = 0; step < num_steps; step++) {
        if (std::chrono::steady_clock::now() >= endtime) {
            for (int i = 0; i < num_agents; i++)
                actions[i].push_back(Action::W);
            continue;
        }

        for (int i = 0; i < num_agents; i++) {
            if (!inherited_ops[i].actions.empty())
                inherited_ops[i] = {};
            if (curr_ops[i].actions.size() > 1)
                inherited_ops[i] = { std::vector<Action>(curr_ops[i].actions.begin()+1,
                    curr_ops[i].actions.end()), curr_ops[i].end_location,
                    curr_ops[i].end_orientation, curr_ops[i].heuristic };
        }

        // Reset state and tie-breakers
        ps.occupied_now.assign(ps.occupied_now.size(), -1);
        ps.occupied_next.assign(ps.occupied_next.size(), -1);
        for (int i = 0; i < (int)ps.tie_breakers.size(); i++)
            ps.tie_breakers[i] = std::uniform_real_distribution<float>(0,1)(pibt_rng);

        std::vector<State> next_states(num_agents);
        std::vector<Operation> new_ops(num_agents);

        for (int i = 0; i < num_agents; i++) {
            int loc = prev_states[i].location;
            if (loc < 0 || loc >= (int)env->map.size()) {
                next_states[i].location = loc; continue;
            }
            ps.occupied_now[loc] = i;
        }

        std::vector<std::pair<int,int>> priority;
        for (int i = 0; i < num_agents; i++) {
            if (prev_states[i].location < 0) continue;
            int h = has_goal[i] ? DefaultPlanner::get_h(env, prev_states[i].location, goal_locs[i]) : 0;
            priority.push_back({-h, i});
        }
        std::sort(priority.begin(), priority.end());

        for (auto& [p, id] : priority) {
            if (next_states[id].location != -1) continue;
            if (!has_goal[id]) { next_states[id] = prev_states[id]; continue; }
            causal_epibt(id, -1, prev_states, next_states, new_ops,
                inherited_ops, ps, env, goal_locs, num_agents);
        }

        for (int i = 0; i < num_agents; i++) {
            if (next_states[i].location == -1) {
                actions[i].push_back(Action::W);
            } else {
                const auto& op = new_ops[i];
                Action a = (!op.actions.empty()) ? op.actions[0] : Action::W;
                if (a == Action::FW) {
                    int moves[4] = {1, env->cols, -1, -env->cols};
                    int next = prev_states[i].location + moves[prev_states[i].orientation];
                    int nr = next / env->cols, nc = next % env->cols;
                    int cr = prev_states[i].location / env->cols, cc = prev_states[i].location % env->cols;
                    if (abs(nr-cr)+abs(nc-cc)!=1 || nr<0 || nr>=env->rows || nc<0 || nc>=env->cols || env->map[next]==1) {
                        int diff = next_states[i].location - prev_states[i].location;
                        int tori;
                        if (diff==1) tori=0; else if (diff==-1) tori=2;
                        else if (diff==env->cols) tori=1; else if (diff==-env->cols) tori=3;
                        else tori=prev_states[i].orientation;
                        int turn = (tori - prev_states[i].orientation + 4) % 4;
                        a = (turn==0 ? Action::FW : turn==1 ? Action::CR : turn==3 ? Action::CCR : Action::CR);
                    }
                }
                actions[i].push_back(a);
            }
        }
        prev_states = next_states;
        curr_ops = new_ops;
    }
}

void epibt_single_step_config(
    const std::vector<int>& start_locs,
    const std::vector<int>& start_oris,
    std::vector<int>& next_locs,
    std::vector<int>& next_oris,
    std::vector<Action>& first_actions,
    std::vector<std::vector<Action>>& inherited_ops_input,
    std::vector<std::vector<Action>>& inherited_ops_output,
    SharedEnvironment* env,
    const std::vector<int>& goal_locs,
    const std::vector<bool>& has_goal,
    int lns_agent)
{
    int num_agents = start_locs.size();
    inherited_ops_output.resize(num_agents);

    // Member vectors: allocate once, reuse
    static PIBTState ps;
    ps.resize(env->map.size());
    ps.occupied_now.assign(ps.occupied_now.size(), -1);
    ps.occupied_next.assign(ps.occupied_next.size(), -1);
    for (int i = 0; i < (int)ps.tie_breakers.size(); i++)
        ps.tie_breakers[i] = std::uniform_real_distribution<float>(0,1)(ps.rng);

    std::vector<State> prev_states(num_agents);
    for (int i = 0; i < num_agents; i++) {
        prev_states[i].location = start_locs[i];
        prev_states[i].orientation = start_oris[i];
        if (start_locs[i] >= 0 && start_locs[i] < (int)ps.occupied_now.size())
            ps.occupied_now[start_locs[i]] = i;
    }

    std::vector<State> next_states(num_agents);
    std::vector<Operation> curr_ops(num_agents);
    std::vector<Operation> inherited_ops(num_agents);

    if (!inherited_ops_input.empty())
        for (int i = 0; i < num_agents && i < (int)inherited_ops_input.size(); i++)
            if (!inherited_ops_input[i].empty())
                inherited_ops[i].actions = inherited_ops_input[i];

    std::vector<std::pair<int,int>> priority;
    for (int i = 0; i < num_agents; i++) {
        if (start_locs[i] < 0 || start_locs[i] >= (int)env->map.size()) {
            next_states[i].location = start_locs[i]; continue;
        }
        int h = has_goal[i] ? DefaultPlanner::get_h(env, start_locs[i], goal_locs[i]) : 0;
        // LNS agent gets highest priority (most negative heuristic)
        if (i == lns_agent) h = -2147483647;
        priority.push_back({-h, i});
    }
    std::sort(priority.begin(), priority.end());

    for (auto& [p, id] : priority) {
        if (next_states[id].location != -1) continue;
        if (!has_goal[id]) { next_states[id] = prev_states[id]; continue; }
        causal_epibt(id, -1, prev_states, next_states, curr_ops,
            inherited_ops, ps, env, const_cast<std::vector<int>&>(goal_locs), num_agents);
    }

    int moves[4] = {1, env->cols, -1, -env->cols};
    next_locs.resize(num_agents);
    next_oris.resize(num_agents);
    first_actions.resize(num_agents);

    for (int i = 0; i < num_agents; i++) {
        next_locs[i] = start_locs[i];
        next_oris[i] = start_oris[i];

        if (!curr_ops[i].actions.empty()) {
            first_actions[i] = curr_ops[i].actions[0];
            Action a = first_actions[i];
            if (a == Action::FW) {
                next_locs[i] = start_locs[i] + moves[start_oris[i]];
                int nr = next_locs[i] / env->cols, nc = next_locs[i] % env->cols;
                int cr = start_locs[i] / env->cols, cc = start_locs[i] % env->cols;
                if (abs(nr-cr)+abs(nc-cc)!=1 || nr<0 || nr>=env->rows || nc<0 || nc>=env->cols || env->map[next_locs[i]]==1)
                    next_locs[i] = start_locs[i];
            } else if (a == Action::CR) next_oris[i] = (start_oris[i] + 1) % 4;
            else if (a == Action::CCR) next_oris[i] = (start_oris[i] - 1 + 4) % 4;
        } else {
            first_actions[i] = Action::W;
        }

        inherited_ops_output[i].clear();
        if (curr_ops[i].actions.size() > 1)
            inherited_ops_output[i].assign(curr_ops[i].actions.begin()+1, curr_ops[i].actions.end());
    }
}

}
