// optsvr/OptScheduler.cpp — 优化任务调度器实现
#include "OptScheduler.h"
#include "MapProfile.h"
#include "MapTuner.h"
#include "HeuristicMatrix.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <cassert>
#include <unordered_set>

namespace optsvr {

// ================================================================
// initialize — 预处理阶段调用一次
// ================================================================
void OptScheduler::initialize(SharedEnvironment* env, int preprocess_time_limit_ms) {
    map_size_ = env->rows * env->cols;
    rows_ = env->rows;
    cols_ = env->cols;

    // ---- 地图特征识别 ----
    map_profile() = analyze_map(env);
    if (cfg().debug_level >= 1) {
        map_profile().print();
    }

    // ---- 根据地图类型自动调参 ----
    apply_map_tuning(map_profile());

    // 构建 grid 划分（依赖调参后的 grid_cell_size）
    build_grid_layout();

    // 确保 heuristic 表已初始化（DefaultPlanner 的全局数据）
    DefaultPlanner::init_heuristics(env);

    // ---- 距离矩阵预计算（多线程 BFS） ----
    if (cfg().precompute_heuristic) {
        // 预留一些时间给后续初始化（至少留 500ms）
        auto now = std::chrono::steady_clock::now();
        auto deadline = env->plan_start_time
                      + std::chrono::milliseconds(preprocess_time_limit_ms)
                      - std::chrono::milliseconds(500);

        // 确保 deadline 合理
        if (deadline > now + std::chrono::milliseconds(100)) {
            heuristic_matrix().build(env, cfg().num_threads, deadline);
        } else {
            fprintf(stderr,
                "[optsvr] Not enough time for heuristic precompute, skipping\n");
        }
    }

    // 初始化匹配器
    matcher_.set_env(env);
    matcher_.set_congestion_func(
        [this](int loc) -> float { return this->get_region_congestion(loc); }
    );

    // 初始化 GreedyHeap 匹配器
    heap_matcher_.set_env(env);
}

// ================================================================
// build_grid_layout — 预处理：将地图划分为 N×N 的 grid
// ================================================================
void OptScheduler::build_grid_layout() {
    int cell_size = cfg().grid_cell_size;
    if (cell_size <= 0) cell_size = 4;

    grid_rows_ = (rows_ + cell_size - 1) / cell_size;
    grid_cols_ = (cols_ + cell_size - 1) / cell_size;
    grid_count_ = grid_rows_ * grid_cols_;
    grid_congestion_.assign(grid_count_, 0.0f);
}

// ================================================================
// cell_to_grid — cell 位置 → grid 编号
// ================================================================
int OptScheduler::cell_to_grid(int loc) const {
    int cell_size = cfg().grid_cell_size;
    if (cell_size <= 0) cell_size = 4;
    int row = loc / cols_;
    int col = loc % cols_;
    int gr = row / cell_size;
    int gc = col / cell_size;
    return gr * grid_cols_ + gc;
}

// ================================================================
// make_agent_info_from_snapshot — 从 locations 快照构建 AgentInfo
// ================================================================
AgentInfo OptScheduler::make_agent_info_from_snapshot(int agent_id) const {
    return AgentInfo{agent_id, curr_locations_snapshot_[agent_id]};
}

// ================================================================
// make_task_info_from_snapshot — 从 task_pool 快照中构建 TaskInfo
// 使用快照而非 env->task_pool，避免多线程竞争导致 segfault
// ================================================================
TaskInfo OptScheduler::make_task_info_from_snapshot(int task_id) const {
    const auto it = task_pool_snapshot_.find(task_id);
    if (it == task_pool_snapshot_.end()) {
        // 任务已被主线程回收（快照时不存在），返回空 TaskInfo
        TaskInfo info;
        info.id = task_id;
        info.start_location = -1;
        return info;
    }
    const Task& task = it->second;
    TaskInfo info;
    info.id = task_id;
    info.start_location = task.locations[task.idx_next_loc];
    info.errand_locations.reserve(task.locations.size() - task.idx_next_loc);
    for (size_t i = task.idx_next_loc; i < task.locations.size(); i++) {
        info.errand_locations.push_back(task.locations[i]);
    }
    return info;
}

// ================================================================
// schedule — 每轮调用，分配 free agents 到 free tasks
//
// 流程：
// 1. 分类 agents，收集 assigned_tasks
// 2. 收集 free tasks
// 3. 更新拥塞热力图
// 4. 匹配 free agents ↔ free tasks
//
// 注意：proposed_schedule 是主线程/子线程无锁共享的，
// 子线程只能安全地写 proposed_schedule[i]==-1 的 slot（free agent）。
// ================================================================
void OptScheduler::schedule(int time_limit,
                            std::vector<int>& proposed_schedule,
                            SharedEnvironment* env) {
    auto deadline = std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(time_limit);

    int n_agents = env->num_of_agents;

    // ---- 安全检查 ----
    if (n_agents <= 0 || env->curr_states.empty() ||
        static_cast<int>(env->curr_states.size()) < n_agents ||
        static_cast<int>(proposed_schedule.size()) < n_agents) {
        std::cerr << "[optsvr] schedule: invalid state, n_agents=" << n_agents
                  << " curr_states.size=" << env->curr_states.size()
                  << " proposed_schedule.size=" << proposed_schedule.size()
                  << ", skipping\n";
        return;
    }

    // ---- Step 0: 拷贝快照 ----
    // 主线程在 planner 线程运行期间会并发修改：
    //   - env->curr_states（Simulator::sync_shared_env 中 vector 整体赋值）
    //   - proposed_schedule（TaskManager::update_tasks 中 assignment[k]=-1）
    //   - env->task_pool（TaskManager::sync_shared_env 中 clear+重建，
    //     但这只在 !started 时调用，即子线程不运行时，所以 task_pool 实际安全）
    //
    // 关键风险：env->curr_states 是 vector<State>，主线程的赋值操作
    // (env->curr_states = predict_states) 可能触发内存重分配，
    // 导致子线程中迭代访问到已释放的内存 → segfault。
    //
    // 防御策略：先整体拷贝 vector（一次 memcpy），再从本地副本读取。
    try {
        task_pool_snapshot_ = env->task_pool;

        // 一次性拷贝整个 curr_states vector，减小竞态窗口
        // （虽然不能完全消除竞态，但单次 vector 拷贝比逐元素遍历安全得多）
        std::vector<State> states_copy = env->curr_states;
        int states_sz = static_cast<int>(states_copy.size());
        curr_locations_snapshot_.resize(n_agents);
        for (int i = 0; i < n_agents; i++) {
            if (i < states_sz) {
                curr_locations_snapshot_[i] = states_copy[i].location;
            } else {
                // 竞态导致 states 变短了，用 -1 标记无效
                curr_locations_snapshot_[i] = -1;
            }
        }

        schedule_snapshot_.assign(proposed_schedule.begin(), proposed_schedule.end());
    } catch (...) {
        // 捕获所有异常（包括 bad_alloc 等），竞态期间拷贝可能失败
        std::cerr << "[optsvr] schedule: snapshot copy failed, skipping\n";
        return;
    }

    // ---- 关键修复：使用本地副本操作，避免竞态 ----
    // proposed_schedule 由主线程（TaskManager::update_tasks）并发读取，
    // 子线程不应中途清零已有分配。所有操作都在 local_schedule 上进行，
    // 最终一次性将变更写回 proposed_schedule。
    std::vector<int> local_schedule = schedule_snapshot_;

    // ---- Step 1: 分类 agents，收集 assigned_tasks（从快照读） ----
    std::vector<int> free_agents;
    std::unordered_set<int> assigned_tasks;   // 锁定的任务（已打开，不可重分配）
    std::unordered_set<int> reassign_tasks;   // 未打开的任务（可重分配）

    bool do_reassign = cfg().reassign_enabled;

    for (int i = 0; i < n_agents; i++) {
        int tid = schedule_snapshot_[i];
        if (tid == -1) {
            free_agents.push_back(i);
        } else if (do_reassign) {
            // 重分配模式：检查任务是否已打开
            auto it = task_pool_snapshot_.find(tid);
            if (it != task_pool_snapshot_.end() && it->second.idx_next_loc == 0) {
                // 未打开 → 可重分配：agent 视为 free，任务放回池中
                free_agents.push_back(i);
                reassign_tasks.insert(tid);
                // 在本地副本中清除（不触碰共享的 proposed_schedule）
                local_schedule[i] = -1;
            } else {
                // 已打开 → 锁定
                assigned_tasks.insert(tid);
            }
        } else {
            assigned_tasks.insert(tid);
        }
    }

    // 记录重分配前的旧分配关系（用于 bias 和验证日志）
    // 注意：必须始终记录，不受 debug_level 限制，因为 Step 5 的 bias 依赖它
    std::unordered_map<int, int> old_assignment;  // agent_id -> old_task_id
    if (do_reassign && !reassign_tasks.empty()) {
        for (int i = 0; i < n_agents; i++) {
            int old_tid = schedule_snapshot_[i];
            if (old_tid != -1 && reassign_tasks.count(old_tid)) {
                old_assignment[i] = old_tid;
            }
        }
        if (cfg().debug_level >= 1) {
            std::cerr << "[optsvr] reassign: " << reassign_tasks.size()
                      << " unopened tasks released back to pool\n";
        }
    }

    // ---- Step 2: 收集 free tasks（从 task_pool 快照遍历） ----
    // 排除 assigned_tasks（已打开/锁定的），reassign_tasks 不排除（已放回池）
    std::vector<int> free_tasks;
    for (const auto& [tid, task] : task_pool_snapshot_) {
        if (assigned_tasks.find(tid) == assigned_tasks.end()) {
            free_tasks.push_back(tid);
        }
    }

    // ---- Step 3: 更新拥塞热力图（从 locations 快照读） ----
    update_congestion_from_snapshot(n_agents);

    // 无 free task 或无 free agent → 跳过匹配
    if (free_tasks.empty() || free_agents.empty()) return;

    // ---- Step 4: 构建匹配列表 ----
    std::vector<AgentInfo> agents_info;
    std::vector<TaskInfo>  tasks_info;

    agents_info.reserve(free_agents.size());
    for (int a : free_agents) {
        AgentInfo ai = make_agent_info_from_snapshot(a);
        // 跳过无效位置（竞态导致快照中 location=-1）
        if (ai.location < 0 || ai.location >= map_size_) continue;
        agents_info.push_back(ai);
    }

    tasks_info.reserve(free_tasks.size());
    for (int t : free_tasks) {
        TaskInfo ti = make_task_info_from_snapshot(t);
        // 跳过无效任务（快照中找不到的）
        if (ti.start_location < 0) continue;
        tasks_info.push_back(std::move(ti));
    }

    // ---- Step 4.5: 根据匹配策略分流 ----
    // use_greedy_heap = true  → GreedyHeapMatcher（独立于 score_mode，按规模自动启用）
    // use_greedy_heap = false → TaskMatcher（匈牙利/TopK/Regret，内部按规模自动降级）
    // score_mode 控制打分公式，与匹配策略正交
    MatchResult matches;

    // ---- 为 score_mode=2 预计算 avg_task_length ----
    float avg_task_length = 1.0f;
    if (cfg().score_mode == 2 && !tasks_info.empty()) {
        constexpr int H_CAP = 100000;
        float total = 0.0f;
        for (const auto& ti : tasks_info) {
            int len = 0;
            if (ti.errand_locations.size() > 1) {
                int prev = ti.errand_locations[0];
                for (size_t k = 1; k < ti.errand_locations.size(); k++) {
                    int next = ti.errand_locations[k];
                    int h = get_h_fast(env, prev, next);
                    if (h >= H_CAP) h = H_CAP;
                    len += h;
                    prev = next;
                }
            }
            total += static_cast<float>(len);
        }
        avg_task_length = total / static_cast<float>(tasks_info.size());
        if (avg_task_length < 1.0f) avg_task_length = 1.0f;
    }
    matcher_.set_context(env->curr_timestep, avg_task_length);

    if (cfg().use_greedy_heap) {
        // ---- GreedyHeap 路径 ----
        // 使用内置 compute_score_fast（dist_weight * dist + task_length），
        // 不注入外部打分函数，避免 std::function 调用开销影响多线程性能

        if (cfg().debug_level >= 1) {
            std::cerr << "[optsvr] using GreedyHeapMatcher"
                      << ", reassign=" << (do_reassign ? "on" : "off") << "\n";
        }

        matches = heap_matcher_.match(agents_info, tasks_info, deadline);
    } else {
        // ---- TaskMatcher 路径 (mode 0~3, 5) ----

        // Step 5: 匹配（带 reassign bias）
        const float keep_bias = cfg().reassign_keep_bias;
        if (!old_assignment.empty()) {
            // 构建索引映射：agent_id → agents_info 中的下标
            std::unordered_map<int, int> aid_to_idx;
            for (int i = 0; i < static_cast<int>(agents_info.size()); i++) {
                aid_to_idx[agents_info[i].id] = i;
            }
            // 构建索引映射：task_id → tasks_info 中的下标
            std::unordered_map<int, int> tid_to_idx;
            for (int j = 0; j < static_cast<int>(tasks_info.size()); j++) {
                tid_to_idx[tasks_info[j].id] = j;
            }
            // 构建 (agent_idx, task_idx) 的旧配对集合
            std::unordered_map<int, int> old_pair_map;  // agent_idx -> task_idx
            for (auto& [aid, old_tid] : old_assignment) {
                auto ait = aid_to_idx.find(aid);
                auto tit = tid_to_idx.find(old_tid);
                if (ait != aid_to_idx.end() && tit != tid_to_idx.end()) {
                    old_pair_map[ait->second] = tit->second;
                }
            }
            // 包装打分函数，对旧配对减 bias
            auto biased_score = [this, &agents_info, &tasks_info, &old_pair_map, keep_bias](int ai, int ti) -> float {
                float base = matcher_.score_dist_only(agents_info[ai], tasks_info[ti]);
                auto it = old_pair_map.find(ai);
                if (it != old_pair_map.end() && it->second == ti) {
                    base -= keep_bias;
                }
                return base;
            };
            matches = matcher_.match(agents_info, tasks_info, biased_score, deadline);
        } else {
            matches = matcher_.match(agents_info, tasks_info, deadline);
        }
    }

    // ---- Step 6: 应用匹配结果到本地副本 ----
    std::unordered_set<int> matched_tasks;
    for (auto& [aid, tid] : matches) {
        local_schedule[aid] = tid;
        matched_tasks.insert(tid);
    }

    // ---- Step 6.5: 兜底分配（参考 LORR24） ----
    // 对堆匹配后仍未分到任务的 free agent，从 free_tasks 中顺序分配，
    // 确保每个 agent 都有目标（planner 需要目标才能规划路径）。
    {
        auto task_it = tasks_info.begin();
        int fallback_count = 0;
        for (int a : free_agents) {
            if (local_schedule[a] != -1) continue;
            // 找下一个未被占用的 task
            while (task_it != tasks_info.end() &&
                   matched_tasks.count(task_it->id)) {
                ++task_it;
            }
            if (task_it == tasks_info.end()) break;
            local_schedule[a] = task_it->id;
            matched_tasks.insert(task_it->id);
            ++task_it;
            ++fallback_count;
        }
        if (fallback_count > 0 && cfg().debug_level >= 1) {
            std::cerr << "[optsvr] fallback assigned: " << fallback_count
                      << " agents got sequential task\n";
        }
    }

    // ---- Step 7: 一次性写回 proposed_schedule ----
    // 只写本轮实际变更的 slot（free_agents 集合），不触碰其他 agent 的 slot，
    // 最小化与主线程 TaskManager::update_tasks 的竞态窗口。
    // 对于 reassign 的 agent：如果匹配到了新任务则写入新 tid，
    // 否则保留原来的 tid（不清零，让主线程能正确识别已分配状态）。
    for (int a : free_agents) {
        proposed_schedule[a] = local_schedule[a];
    }

    // ---- 验证日志：输出重分配详情 ----
    if (do_reassign && !old_assignment.empty()) {
        int kept = 0, changed = 0, lost = 0;
        for (auto& [aid, old_tid] : old_assignment) {
            int new_tid = local_schedule[aid];
            if (new_tid == old_tid) {
                kept++;
            } else if (new_tid == -1) {
                lost++;
                if (cfg().debug_level >= 2) {
                    std::cerr << "[optsvr] reassign WARN: agent " << aid
                              << " lost task " << old_tid << " → unassigned\n";
                }
            } else {
                changed++;
                if (cfg().debug_level >= 2 && changed <= 5) {
                    std::cerr << "[optsvr] reassign: agent " << aid
                              << " task " << old_tid << " → " << new_tid << "\n";
                }
            }
        }
        if (cfg().debug_level >= 1) {
            std::cerr << "[optsvr] reassign summary: "
                      << old_assignment.size() << " candidates, "
                      << kept << " kept, " << changed << " changed, "
                      << lost << " lost\n";
        }
    }
}

// ================================================================
// update_congestion_from_snapshot — 从 locations 快照更新拥塞热力图
// ================================================================
void OptScheduler::update_congestion_from_snapshot(int n_agents) {
    bool use_history = cfg().congestion_use_history;

    if (use_history) {
        float decay = cfg().congestion_decay;
        for (int i = 0; i < grid_count_; i++) {
            grid_congestion_[i] *= decay;
        }
    } else {
        std::fill(grid_congestion_.begin(), grid_congestion_.end(), 0.0f);
    }

    for (int i = 0; i < n_agents; i++) {
        int loc = curr_locations_snapshot_[i];
        if (loc >= 0 && loc < map_size_) {
            int gid = cell_to_grid(loc);
            grid_congestion_[gid] += 1.0f;
        }
    }
}

// ================================================================
// get_region_congestion — 区域平均拥塞度（grid-based）
// ================================================================
float OptScheduler::get_region_congestion(int loc) const {
    int cell_size = cfg().grid_cell_size;
    if (cell_size <= 0) cell_size = 4;
    int radius = cfg().grid_radius;

    int row = loc / cols_;
    int col = loc % cols_;
    int gr = row / cell_size;
    int gc = col / cell_size;

    int gr_start = std::max(0, gr - radius);
    int gr_end   = std::min(grid_rows_ - 1, gr + radius);
    int gc_start = std::max(0, gc - radius);
    int gc_end   = std::min(grid_cols_ - 1, gc + radius);

    float sum = 0.0f;
    int count = 0;
    for (int r = gr_start; r <= gr_end; r++) {
        for (int c = gc_start; c <= gc_end; c++) {
            int gid = r * grid_cols_ + c;
            sum += grid_congestion_[gid];
            count++;
        }
    }
    return count > 0 ? sum / count : 0.0f;
}

} // namespace optsvr
