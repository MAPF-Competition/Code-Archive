// optsvr/GreedyHeapMatcher.h — LORR24-style Greedy Heap Matcher
//
// 算法来源：LORR2024 冠军方案 SchedulerSolver
// 核心思想：
//   Phase 1 (rebuild): 为每个 free robot 构建按 score 排序的候选 task 列表
//                      支持多线程并行 + 跨时间步缓存（未更新的 robot 优先重建）
//   Phase 2 (lazy_solve): 全局 min-heap 贪心匹配
//                         堆顶 (score, robot, index)，pop 后检查 task 是否已被占用
//                         若已占用则 index++ 跳到下一个候选，push 回堆（lazy skip）
//   Phase 3 (lns_refine): 可选 SA-based 随机 swap 优化（默认关闭）
//
// 打分公式：内置 dist_weight * dist + task_length（LORR24 原始公式）
// 不支持外部注入打分函数，避免 std::function 调用开销影响多线程性能
#pragma once

#include "SharedEnv.h"
#include "TaskMatcher.h"   // AgentInfo, TaskInfo, MatchResult
#include "RuntimeConfig.h"
#include <vector>
#include <chrono>
#include <cstdint>

namespace optsvr {

class GreedyHeapMatcher {
public:
    // ============ 初始化 ============
    void set_env(SharedEnvironment* env) { env_ = env; }

    // ============ 核心入口 ============
    // 传入 free agents / free tasks 信息，在 deadline 前完成匹配
    // 内部自动拆分 rebuild / lazy_solve / lns_refine 三个阶段的时间预算
    MatchResult match(
        const std::vector<AgentInfo>& agents,
        const std::vector<TaskInfo>& tasks,
        std::chrono::steady_clock::time_point deadline);

    // 单独调用各阶段（高级用法，由 OptScheduler 按需分配时间预算）
    void prepare(
        const std::vector<AgentInfo>& agents,
        const std::vector<TaskInfo>& tasks);

    void rebuild_candidates(std::chrono::steady_clock::time_point deadline);

    MatchResult lazy_heap_solve(std::chrono::steady_clock::time_point deadline);

    MatchResult lns_refine(
        MatchResult initial,
        const std::vector<AgentInfo>& agents,
        const std::vector<TaskInfo>& tasks,
        std::chrono::steady_clock::time_point deadline);

private:
    SharedEnvironment* env_ = nullptr;

    // ---- 候选列表缓存（跨时间步复用） ----
    // candidates_[robot_idx] = sorted vector of (score, task_idx)
    // 按 score 升序排列，score 越低越优
    // 只有前 sort_k 个保证有序，其余保证 >= 第 sort_k 个
    std::vector<std::vector<std::pair<float, int>>> candidates_;

    // 每个 robot 上次更新候选列表的时间步（用于优先重建最旧的）
    std::vector<int> timestep_updated_;

    // ---- 当前轮次的 agents / tasks 快照指针 ----
    const std::vector<AgentInfo>* agents_ptr_ = nullptr;
    const std::vector<TaskInfo>*  tasks_ptr_  = nullptr;

    // ---- task 起点位置连续数组（cache-friendly） ----
    // 每轮 prepare() 时从 tasks_ptr_ 提取，避免间接寻址
    std::vector<int> task_start_locs_;

    // ---- task_length 缓存（每轮计算一次，所有 agent 共享） ----
    // task_lengths_[j] = task j 的总路径长度（errand 段距离之和）
    // 在 prepare() 中预计算，rebuild_single 直接查表
    std::vector<float> task_lengths_;
    bool task_lengths_valid_ = false;

    // ---- agent 位置连续数组（rebuild 多线程 cache-friendly） ----
    // 每轮 prepare() 时提取，让 rebuild 线程按连续块访问
    std::vector<int> agent_locs_;

    // ---- 缓存的配置参数（prepare() 时从 cfg() 读取一次，避免热路径重复间接寻址） ----
    float cached_dist_weight_ = 1.0f;

    // ---- 打分函数 ----
    // 内置打分：dist_weight * dist + task_length（使用缓存，高效无虚调用）
    float compute_score_fast(int agent_loc, int task_idx) const;

    // 计算单个 task 的自身长度（所有 errand 段距离之和）
    float compute_task_length(const TaskInfo& task) const;

    // ---- 单个 robot 的候选列表重建 ----
    void rebuild_single(int agent_idx);

    // ---- 线程内批量重建（连续块，cache-friendly） ----
    // 处理 order[begin..end) 范围内的 agent，检查 deadline
    // 返回实际重建的数量
    int rebuild_chunk(const std::vector<int>& order, int begin, int end,
                      std::chrono::steady_clock::time_point deadline);
};

} // namespace optsvr
