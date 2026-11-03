#include "Executor.h"
#include "RuntimeConfig.h"
#include <algorithm>
#include <iostream>

// ============ 区域化动态窗口 ============

void Executor::initialize_region_window()
{
    auto& c = optsvr::cfg();
    c.load_from_env();

    region_window_enabled    = c.exec_region_window_enabled;
    region_grid_size         = std::max(1, c.exec_region_grid_size);
    region_window_min        = std::max(1, c.exec_region_window_min);
    region_window_max        = std::max(region_window_min, c.exec_region_window_max);
    region_window_default    = std::clamp(c.exec_region_window_default, region_window_min, region_window_max);
    region_obs_ticks         = std::max(1, c.exec_region_obs_ticks);
    region_flow_threshold    = c.exec_region_flow_threshold;
    region_congest_threshold = c.exec_region_congest_threshold;

    if (!region_window_enabled || process_plan_type != APPEND_WINDOW) {
        region_window_enabled = false;
        return;
    }

    // 计算区域网格大小
    int rows = env->rows;
    int cols = env->cols;
    region_cols = (cols + region_grid_size - 1) / region_grid_size;
    region_rows = (rows + region_grid_size - 1) / region_grid_size;
    num_regions = region_cols * region_rows;

    RegionStats default_rs;
    default_rs.window_size = region_window_default;
    regions.assign(num_regions, default_rs);
    agent_region.assign(env->num_of_agents, 0);
    tick_region_move_count.assign(num_regions, 0);
    tick_region_agent_count.assign(num_regions, 0);

    if (c.debug_level >= 1) {
        std::cerr << "[executor] region window initialized: "
                  << region_rows << "x" << region_cols << " regions ("
                  << region_grid_size << "x" << region_grid_size << " cells each), "
                  << "window=[" << region_window_min << "," << region_window_max << "], "
                  << "default=" << region_window_default << ", "
                  << "obs_ticks=" << region_obs_ticks << ", "
                  << "flow_thr=" << region_flow_threshold << ", "
                  << "congest_thr=" << region_congest_threshold << std::endl;
    }
}

int Executor::location_to_region(int loc) const
{
    if (!region_window_enabled || num_regions == 0) return 0;
    int r = loc / env->cols;
    int c = loc % env->cols;
    int gr = r / region_grid_size;
    int gc = c / region_grid_size;
    return gr * region_cols + gc;
}

int Executor::agent_window_size(int agent_id) const
{
    if (!region_window_enabled) return window_size;
    int rid = agent_region[agent_id];
    if (rid < 0 || rid >= num_regions) return window_size;
    return regions[rid].window_size;
}

void Executor::update_region_windows()
{
    auto& c = optsvr::cfg();
    for (int rid = 0; rid < num_regions; ++rid) {
        auto& rs = regions[rid];

        // push 本 tick 的数据
        rs.recent_move_counts.push_back(tick_region_move_count[rid]);
        rs.move_total += tick_region_move_count[rid];
        rs.recent_agent_counts.push_back(tick_region_agent_count[rid]);
        rs.agent_total += tick_region_agent_count[rid];

        // 滑动窗口：保持最多 obs_ticks 条
        while ((int)rs.recent_move_counts.size() > region_obs_ticks) {
            rs.move_total -= rs.recent_move_counts.front();
            rs.recent_move_counts.pop_front();
            rs.agent_total -= rs.recent_agent_counts.front();
            rs.recent_agent_counts.pop_front();
        }

        // 数据不足时不调整
        if ((int)rs.recent_move_counts.size() < region_obs_ticks) continue;
        if (rs.agent_total <= 0) continue;

        float move_rate = static_cast<float>(rs.move_total) / static_cast<float>(rs.agent_total);
        int prev_ws = rs.window_size;

        if (move_rate >= region_flow_threshold) {
            rs.window_size = region_window_max;  // 通畅 → 扩窗
        } else if (move_rate <= region_congest_threshold) {
            rs.window_size = region_window_min;  // 拥堵 → 缩窗
        }
        // 介于两者之间：保持不变

        if (c.debug_level >= 2 && prev_ws != rs.window_size) {
            std::cerr << "[executor] region " << rid
                      << " window " << prev_ws << " -> " << rs.window_size
                      << " (move_rate=" << move_rate << ")" << std::endl;
        }
    }
}

void Executor::finalize_tick_metrics()
{
    if (!region_window_enabled) {
        // 区域窗口未开启时也统计全局 window_size
        total_window_size_sum_ += static_cast<long long>(window_size) * env->num_of_agents;
        total_window_size_cnt_ += env->num_of_agents;
        return;
    }

    // 更新每个 agent 的 region 归属
    for (int i = 0; i < env->num_of_agents; ++i) {
        agent_region[i] = location_to_region(env->system_states[i].location);
    }

    update_region_windows();

    // 累加每个 agent 当前的 window_size（用于最终日志输出平均值）
    for (int i = 0; i < env->num_of_agents; ++i) {
        total_window_size_sum_ += agent_window_size(i);
    }
    total_window_size_cnt_ += env->num_of_agents;

    // 清零 tick 临时计数
    std::fill(tick_region_move_count.begin(), tick_region_move_count.end(), 0);
    std::fill(tick_region_agent_count.begin(), tick_region_agent_count.end(), 0);
}

// ============ 原有 Executor 逻辑 ============

void Executor::initialize(int preprocess_time_limit)
{
    tpg.resize(env->map.size());
    previous_locations.resize(env->num_of_agents, -1);
    if (process_plan_type == APPEND_WINDOW)
    {
        window_size = env->min_planner_communication_time / (env->action_time * env->max_counter);
        if (window_size < 1)
            window_size = 1;
    }
    else if (process_plan_type == APPEND_ONE)
    {
        window_size = 1;
    }
    else
    {
        window_size = INT_MAX;
    }
    base_window_size = window_size;
    initialize_region_window();
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    if (predicted_states.size() != env->num_of_agents)
    {
        predicted_states = env->system_states;
    }

    auto curr_states = predicted_states;

    if (env->system_timestep == 0)
    {
        for (int i = 0; i < env->num_of_agents; i++)
        {
            tpg[env->curr_states[i].location].push_back(i);
            previous_locations[i] = env->system_states[i].location;
        }
    }

    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    // 使用全局 window_size 作为默认（区域窗口只影响 next_command 的 GO/STOP 决策，
    // process_new_plan 仍然按全局窗口统一 append staged_actions）
    const int accepted_timesteps = plan.empty() ? 0 : std::min<int>(plan[0].size(), std::max(0, window_size));

    for (int timestep = 0; timestep < accepted_timesteps; timestep++)
    {
        for (int i = 0; i < (int)plan.size(); i++)
        {
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            if (plan[i][timestep] == Action::FW)
            {
                new_location = new_location + moves[curr_states[i].orientation];
                tpg[new_location].push_back(i);
            }
            else if (plan[i][timestep] == Action::CR)
            {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            }
            else if (plan[i][timestep] == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
            }
            predicted_states[i].location = new_location;
            predicted_states[i].orientation = new_orientation;
            predicted_states[i].timestep += 1;
            curr_states[i] = predicted_states[i];
            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
        }
    }
    return predicted_states;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    // 更新 TPG：处理上一个 tick 的移动结果
    for (int i = 0; i < (int)env->system_states.size(); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;
        assert(tpg[prev_location].front() == i);

        if (prev_location != curr_location && tpg[prev_location].front() == i)
        {
            tpg[prev_location].pop_front();
            previous_locations[i] = curr_location;
        }
    }

    // MCP 决策：在 mcp 内部统计每个 region 的 FW 尝试次数（agent_count）
    vector<bool> decided(env->num_of_agents, false);
    for (int i = 0; i < (int)env->system_states.size(); i++)
    {
        if (!decided[i])
            mcp(i, decided, agent_command);
    }

    finalize_tick_metrics();
}

bool Executor::mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command)
{
    if (env->staged_actions[agent_id].empty())
    {
        agent_command[agent_id] = ExecutionCommand::STOP;
        curr_decision[agent_id] = true;
        return false;
    }
    else if (env->staged_actions[agent_id].front() != Action::FW) 
    {
        agent_command[agent_id] = ExecutionCommand::GO;
        curr_decision[agent_id] = true;
        return false;
    }
    else
    {
        int moves[4] = {1, env->cols, -1, -env->cols};
        int curr_location = env->system_states[agent_id].location;
        int curr_orientation = env->system_states[agent_id].orientation;
        int next_location = curr_location + moves[curr_orientation];

        // 该 agent 尝试 FW → 计入所在 region 的尝试次数（分母）
        if (region_window_enabled) {
            int rid = location_to_region(curr_location);
            if (rid >= 0 && rid < num_regions) {
                tick_region_agent_count[rid] += 1;
            }
        }

        if (tpg[next_location].empty() || tpg[next_location].front() == agent_id)
        {
            // 尝试 FW 且 TPG 允许 → 成功移动，计入 move_count（分子）
            if (region_window_enabled) {
                int rid = location_to_region(curr_location);
                if (rid >= 0 && rid < num_regions) {
                    tick_region_move_count[rid] += 1;
                }
            }
            agent_command[agent_id] = ExecutionCommand::GO;
            curr_decision[agent_id] = true;
            return true;
        }
        else
        {
            agent_command[agent_id] = ExecutionCommand::STOP;
            curr_decision[agent_id] = true;
            return false;
        }
    }
}
