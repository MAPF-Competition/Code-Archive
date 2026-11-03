#include "Executor.h"
#include "default_executor.h"
#include "heuristics.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

// Tier where the learned policy is allowed to gate decisions.
// Outside this range, default MCP runs unmodified (proven baseline).
static constexpr int RL_TIER_MIN = 401;
static constexpr int RL_TIER_MAX = 2499;

int Executor::cell_degree(int loc) const
{
    int degree = 0;
    int row = loc / env->cols;
    int col = loc % env->cols;
    if (col + 1 < env->cols && env->map[loc + 1] == 0) degree++;
    if (row + 1 < env->rows && env->map[loc + env->cols] == 0) degree++;
    if (col - 1 >= 0 && env->map[loc - 1] == 0) degree++;
    if (row - 1 >= 0 && env->map[loc - env->cols] == 0) degree++;
    return degree;
}

int Executor::tpg_queue_len(int loc) const
{
    auto it = tpg.find(loc);
    if (it == tpg.end()) return 0;
    return (int)it->second.size();
}

void Executor::extract_features(int i, float* f) const
{
    // Matches the 29-feature layout the policy was trained on (see model.py:encode_features
    // and the CSV training pipeline at data-collection time).
    const int moves[4] = {1, env->cols, -1, -env->cols};
    const float mc = (float)std::max(env->cols - 1, 1);
    const float mr = (float)std::max(env->rows - 1, 1);

    int actual_loc = env->system_states[i].location;
    int ax = actual_loc % env->cols;
    int ay = actual_loc / env->cols;
    int ori = env->system_states[i].orientation;
    int in_delay = env->system_states[i].delay.inDelay ? 1 : 0;

    int pred_loc = (i < (int)predicted_states.size()) ? predicted_states[i].location : actual_loc;
    int pred_x = pred_loc % env->cols;
    int pred_y = pred_loc / env->cols;

    int staged_count = (int)env->staged_actions[i].size();
    int staged_front = -1;
    if (!env->staged_actions[i].empty()) {
        Action a = env->staged_actions[i].front();
        if (a == Action::FW) staged_front = 0;
        else if (a == Action::CR) staged_front = 1;
        else if (a == Action::CCR) staged_front = 2;
        else if (a == Action::W) staged_front = 3;
    }

    int target_loc = actual_loc + moves[ori];
    int tpg_current = tpg_queue_len(actual_loc);
    int tpg_target = tpg_queue_len(target_loc);

    int dist_to_goal = -1;
    int has_goal = 0;
    if (i < (int)env->goal_locations.size() && !env->goal_locations[i].empty()) {
        has_goal = 1;
        int goal_loc = env->goal_locations[i].front().first;
        // get_h is BFS distance under default planner's heuristic; safe to call here.
        dist_to_goal = DefaultPlanner::get_h(env, actual_loc, goal_loc);
    }

    // Zero everything (one-hot dimensions).
    for (int k = 0; k < 29; k++) f[k] = 0.0f;

    // 0-1: actual position (normalized)
    f[0] = (float)ax / mc;
    f[1] = (float)ay / mr;
    // 2-5: orientation one-hot
    if (ori >= 0 && ori < 4) f[2 + ori] = 1.0f;
    // 6: in_delay
    f[6] = (float)in_delay;
    // 7-8: predicted position
    f[7] = (float)pred_x / mc;
    f[8] = (float)pred_y / mr;
    // 9-10: divergence
    f[9] = (float)(pred_x - ax) / mc;
    f[10] = (float)(pred_y - ay) / mr;
    // 11: staged_count normalized to /20
    f[11] = std::min((float)staged_count / 20.0f, 1.0f);
    // 12-16: staged_front one-hot (12=empty, 13-16=FW/CR/CCR/W)
    if (staged_front == -1) f[12] = 1.0f;
    else f[13 + staged_front] = 1.0f;
    // 17-18: TPG queue lengths
    f[17] = std::min((float)tpg_current / 10.0f, 1.0f);
    f[18] = std::min((float)tpg_target / 10.0f, 1.0f);
    // 19: dist_to_goal (1.0 = no goal/very far)
    f[19] = (dist_to_goal < 0) ? 1.0f : std::min((float)dist_to_goal / 100.0f, 1.0f);
    // 20: has_goal
    f[20] = (float)has_goal;

    // 21: nearby_agents — agents in 4 adjacent cells
    int adj_agents = 0;
    for (int d = 0; d < 4; d++) {
        int aloc = actual_loc + moves[d];
        if (aloc >= 0 && aloc < env->rows * env->cols)
            adj_agents += tpg_queue_len(aloc);
    }
    f[21] = std::min((float)adj_agents / 10.0f, 1.0f);

    // 22-24: blocker info at target cell
    int blocker_id = -1;
    {
        auto it = tpg.find(target_loc);
        if (it != tpg.end() && !it->second.empty() && it->second.front() != i)
            blocker_id = it->second.front();
    }
    f[22] = (blocker_id >= 0) ? 1.0f : 0.0f;
    // "moving" = currently part-way through executing a forward move (counter ticking, FW action).
    f[23] = (blocker_id >= 0
             && env->system_states[blocker_id].current_action == Action::FW
             && env->system_states[blocker_id].counter.count > 0) ? 1.0f : 0.0f;
    f[24] = (blocker_id >= 0 && env->system_states[blocker_id].orientation == ori) ? 1.0f : 0.0f;

    // 25: cell_degree / 4
    f[25] = (float)cell_degree(actual_loc) / 4.0f;

    // 26: tpg_pressure on next 5 staged cells
    int pressure = 0;
    {
        int check_loc = actual_loc;
        int check_ori = ori;
        int steps = std::min(staged_count, 5);
        for (int s = 0; s < steps; s++) {
            Action a = env->staged_actions[i][s];
            if (a == Action::FW) check_loc += moves[check_ori];
            else if (a == Action::CR) check_ori = (check_ori + 1) % 4;
            else if (a == Action::CCR) check_ori = (check_ori + 3) % 4;
            pressure += tpg_queue_len(check_loc);
        }
    }
    f[26] = std::min((float)pressure / 15.0f, 1.0f);

    // 27: opposing_flow — agents within Manhattan radius 5 facing roughly opposite direction
    int opposing = 0;
    {
        static const int dx[4] = {1, 0, -1, 0};
        static const int dy[4] = {0, 1, 0, -1};
        int ego_dx = dx[ori], ego_dy = dy[ori];
        int radius = 5;
        for (int dr = -radius; dr <= radius; dr++) {
            for (int dc = -radius; dc <= radius; dc++) {
                if (dc == 0 && dr == 0) continue;
                if (std::abs(dc) + std::abs(dr) > radius) continue;
                int nx = ax + dc, ny = ay + dr;
                if (nx < 0 || nx >= env->cols || ny < 0 || ny >= env->rows) continue;
                int nloc = ny * env->cols + nx;
                auto it = tpg.find(nloc);
                if (it == tpg.end()) continue;
                for (int j : it->second) {
                    if (j == i) continue;
                    int their_ori = env->system_states[j].orientation;
                    int their_dx = dx[their_ori], their_dy = dy[their_ori];
                    if (ego_dx * their_dx + ego_dy * their_dy < 0) opposing++;
                }
            }
        }
    }
    f[27] = std::min((float)opposing / 10.0f, 1.0f);

    // 28: next_cell_degree
    int next_degree = 4;
    if (target_loc >= 0 && target_loc < env->rows * env->cols && env->map[target_loc] == 0) {
        next_degree = cell_degree(target_loc);
    }
    f[28] = (float)next_degree / 4.0f;
}

bool Executor::rl_gate_forward_decision(int i, int cur_loc, int next_loc) const
{
    // Tier-gated: outside [RL_TIER_MIN, RL_TIER_MAX], no gating — pure MCP baseline.
    if (env->num_of_agents < RL_TIER_MIN || env->num_of_agents > RL_TIER_MAX)
        return true;
    if (!rl_policy || !rl_policy->loaded()) return true;

    // Heuristic skip: in clearly-open situations, RL inference is overhead. Default GO.
    // (matches the gating used in the historical RL executor at commit 6026638.)
    int adj_agents = 0;
    {
        const int moves[4] = {1, env->cols, -1, -env->cols};
        for (int d = 0; d < 4; d++) {
            int aloc = cur_loc + moves[d];
            if (aloc >= 0 && aloc < env->rows * env->cols)
                adj_agents += tpg_queue_len(aloc);
        }
    }
    int self_deg = cell_degree(cur_loc);
    if (adj_agents == 0 && self_deg >= 3) return true;  // open space → GO

    float feats[29];
    extract_features(i, feats);
    // Conservative: only STOP when the model strongly prefers it. Without a
    // margin the trained model triggers ~20–40% throughput loss on bos/orz —
    // it learned to STOP on contention patterns that MCP already handles
    // safely, so we add a high confidence bar before overriding MCP's GO.
    return rl_policy->predict_go_with_margin(feats, 2.0f);
}

void Executor::initialize(int preprocess_time_limit)
{
    // For small maps (≤400 agents), use the full window: 3000ms/100ms=30 actions.
    // For large maps (>400 agents), TPG contention makes large windows harmful; use default 4.
    if (env->num_of_agents <= 400)
        window_size = (int)env->min_planner_communication_time / env->action_time;
    else
        window_size = (int)env->min_planner_communication_time / (env->action_time * env->max_counter) + 1;
    previous_locations.resize(env->num_of_agents, -1);

    // Try to load the BC-trained policy weights. Search in several reasonable
    // locations so it works whether we're invoked from project root or build dir.
    if (env->num_of_agents >= RL_TIER_MIN && env->num_of_agents <= RL_TIER_MAX) {
        rl_policy = std::make_unique<RLPolicy>();
        std::vector<std::string> candidates = {
            "models/bc_policy.bin",
            "./models/bc_policy.bin",
            "../models/bc_policy.bin",
        };
        if (!env->file_storage_path.empty()) {
            candidates.push_back(env->file_storage_path + "/bc_policy.bin");
            candidates.push_back(env->file_storage_path + "/models/bc_policy.bin");
        }
        if (const char* home = std::getenv("HOME")) {
            candidates.push_back(std::string(home) + "/Desktop/LORR26_amathsow/models/bc_policy.bin");
        }
        if (!rl_policy->load(candidates)) {
            std::cerr << "[Executor] No RL policy found in any candidate path; using MCP fallback.\n";
            rl_policy.reset();
        }
    }
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    if ((int)predicted_states.size() != env->num_of_agents)
        predicted_states = env->system_states;

    if (first_execution) {
        for (int i = 0; i < env->num_of_agents; i++) {
            if (tpg.find(env->curr_states[i].location) == tpg.end())
                tpg[env->curr_states[i].location].push_back(i);
        }
        first_execution = false;
    }

    for (int i = 0; i < env->num_of_agents; i++)
        previous_locations[i] = env->system_states[i].location;

    auto curr_states = predicted_states;
    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    // Append up to window_size actions from the new plan and register TPG entries
    for (int t = 0; t < (int)plan[0].size() && t < window_size; t++) {
        for (int i = 0; i < (int)plan.size(); i++) {
            int new_loc = curr_states[i].location;
            int new_ori = curr_states[i].orientation;
            if (plan[i][t] == Action::FW) {
                new_loc += moves[curr_states[i].orientation];
                tpg[new_loc].push_back(i);
            } else if (plan[i][t] == Action::CR) {
                new_ori = (curr_states[i].orientation + 1) % 4;
            } else if (plan[i][t] == Action::CCR) {
                new_ori = (curr_states[i].orientation - 1 + 4) % 4;
            }
            curr_states[i].location = new_loc;
            curr_states[i].orientation = new_ori;
            curr_states[i].timestep++;
            if (plan[i][t] != Action::NA && plan[i][t] != Action::W)
                staged_actions[i].push_back(plan[i][t]);
        }
    }

    // MCP simulation: trim staged_actions to only the executable prefix
    vector<int> action_index(env->num_of_agents, 0);
    curr_states = env->system_states;
    temp_tpg.clear();

    for (int t = 0; t < window_size; t++) {
        auto pre_states = curr_states;
        for (int i = 0; i < env->num_of_agents; i++) {
            if (action_index[i] >= (int)staged_actions[i].size()) {
                curr_states[i].timestep++;
                continue;
            }
            Action act = staged_actions[i][action_index[i]];
            int cur_loc = curr_states[i].location;
            int cur_ori = curr_states[i].orientation;
            int new_loc = cur_loc;
            int new_ori = cur_ori;

            assert(tpg[cur_loc].front() == i);

            if (act == Action::FW) {
                new_loc = cur_loc + moves[cur_ori];
                assert(!tpg[new_loc].empty());
                if (tpg[new_loc].front() == i)
                    action_index[i]++;
                else
                    new_loc = cur_loc;
            } else if (act == Action::CR) {
                new_ori = (cur_ori + 1) % 4;
                action_index[i]++;
            } else if (act == Action::CCR) {
                new_ori = (cur_ori - 1 + 4) % 4;
                action_index[i]++;
            }
            curr_states[i].location = new_loc;
            curr_states[i].orientation = new_ori;
        }
        for (int i = 0; i < env->num_of_agents; i++) {
            if (t == 0)
                temp_tpg[pre_states[i].location].push_back(i);
            if (pre_states[i].location != curr_states[i].location) {
                assert(tpg[pre_states[i].location].front() == i);
                tpg[pre_states[i].location].pop_front();
                temp_tpg[curr_states[i].location].push_back(i);
            }
        }
    }

    for (int i = 0; i < env->num_of_agents; i++) {
        if (action_index[i] < (int)staged_actions[i].size())
            staged_actions[i].resize(action_index[i]);
    }
    predicted_states = curr_states;
    tpg = temp_tpg;
    return predicted_states;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    int delayed_agents = 0;
    for (const auto& st : env->system_states)
        delayed_agents += st.delay.inDelay ? 1 : 0;
    delayed_ratio = env->system_states.empty() ? 0.0 : (double)delayed_agents / env->system_states.size();

    for (int i = 0; i < (int)env->system_states.size(); i++) {
        int prev_loc = previous_locations[i];
        int curr_loc = env->system_states[i].location;
        assert(tpg[prev_loc].front() == i);
        if (prev_loc != curr_loc && tpg[prev_loc].front() == i) {
            tpg[prev_loc].pop_front();
            previous_locations[i] = curr_loc;
        }
    }
    for (int i = 0; i < (int)env->system_states.size(); i++)
        mcp(i, agent_command);
}

bool Executor::mcp(int agent_id, std::vector<ExecutionCommand> & agent_command)
{
    if (env->staged_actions[agent_id].empty()) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }
    if (env->staged_actions[agent_id].front() != Action::FW) {
        agent_command[agent_id] = ExecutionCommand::GO;
        return false;
    }
    int moves[4] = {1, env->cols, -1, -env->cols};
    int cur_loc = env->system_states[agent_id].location;
    int cur_ori = env->system_states[agent_id].orientation;
    int next_loc = cur_loc + moves[cur_ori];
    if (tpg[next_loc].empty() || tpg[next_loc].front() == agent_id) {
        bool go = rl_gate_forward_decision(agent_id, cur_loc, next_loc);
        agent_command[agent_id] = go ? ExecutionCommand::GO : ExecutionCommand::STOP;
        return go;
    }
    agent_command[agent_id] = ExecutionCommand::STOP;
    return false;
}
