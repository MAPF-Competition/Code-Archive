#pragma once
#include "ActionModel.h"
#include "SharedEnv.h"
#include "Plan.h"
#include <deque>
#include <vector>

enum ProcessPlanType {APPEND_ONE, APPEND_ALL, APPEND_WINDOW};

// ============ 区域动态窗口：每个 region 独立跟踪 move 成功率并决定 window_size ============
struct RegionStats {
    std::deque<int> recent_move_counts;   // 最近 N tick 内该区域成功移动的 agent 数
    std::deque<int> recent_agent_counts;  // 最近 N tick 内该区域参与决策的 agent 数
    int move_total  = 0;  // sum(recent_move_counts)
    int agent_total = 0;  // sum(recent_agent_counts)
    int window_size = 1;  // 该区域当前的 window_size（1 或 2）
};

class Executor
{
public:

    SharedEnvironment* env;
    Executor(SharedEnvironment* env): env(env){};
    Executor(){env = new SharedEnvironment();};
    virtual ~Executor(){delete env;};   
    
    // initialisation before processing any plan
    virtual void initialize(int preprocess_time_limit);
    // return the predicted states after processing the new plan, and staged actions for each agent
    virtual vector<State> process_new_plan(int sync_time_limit, Plan & plan, vector<vector<Action>> & staged_actions);
    // return the next execution command for each agent based on the current state and staged actions
    virtual void next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command);

    vector<list<int>> tpg; //dependency graph for location visiting orders
    vector<int> previous_locations; //record the previous locations of agents for tpg update
    vector<State> predicted_states;

    ProcessPlanType process_plan_type = APPEND_WINDOW;
    int window_size;          // 全局 base window_size（由通信时间计算得到）
    int base_window_size = 1;

    // ---- 区域动态窗口 ----
    bool region_window_enabled = false;
    int  region_grid_size = 3;           // 区域大小：grid_size × grid_size 个 cell
    int  region_window_min = 1;
    int  region_window_max = 2;
    int  region_window_default = 2;  // 每个区域 window_size 的初始默认值
    int  region_obs_ticks = 10;          // 观测窗口长度（tick 数）
    float region_flow_threshold = 0.08f; // 成功率 >= 此值 → 通畅 → 扩窗到 max
    float region_congest_threshold = 0.03f; // 成功率 <= 此值 → 拥堵 → 缩窗到 min

    int region_cols = 0;                 // 区域网格列数
    int region_rows = 0;                 // 区域网格行数
    int num_regions = 0;
    std::vector<RegionStats> regions;    // 每个 region 的统计
    std::vector<int> agent_region;       // agent_id → region_id（每 tick 更新）

    // 每 tick 的临时计数（按 region 累加，tick 结束后 push 进 deque）
    std::vector<int> tick_region_move_count;
    std::vector<int> tick_region_agent_count;

    // ---- window_size 统计（用于最终日志输出） ----
    long long total_window_size_sum_ = 0;   // 累计所有 agent 每 tick 的 window_size 之和
    long long total_window_size_cnt_ = 0;   // 累计采样次数（= tick 数 × agent 数）

    // 返回全局平均 window_size（整个模拟过程中每 agent 每 tick 的平均值）
    double get_avg_window_size() const {
        return total_window_size_cnt_ > 0
            ? static_cast<double>(total_window_size_sum_) / static_cast<double>(total_window_size_cnt_)
            : 0.0;
    }

    // ---- 方法 ----
    bool mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command);
    void initialize_region_window();
    int  location_to_region(int loc) const;
    int  agent_window_size(int agent_id) const;
    void finalize_tick_metrics();
    void update_region_windows();

};