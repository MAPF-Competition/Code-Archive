#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include <vector>
#include <algorithm>

class TaskScheduler
{
    public:
        SharedEnvironment* env;

        TaskScheduler(SharedEnvironment* env): env(env){};
        TaskScheduler(){env = new SharedEnvironment();};
        virtual ~TaskScheduler(){delete env;};
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);

    protected:
        // 弹性智能体池机制：记录各智能体累积工作负载
        std::vector<int> agent_loads;
        // 高负载阈值
        static constexpr int HIGH_LOAD_THRESHOLD = 100;
        // 时间加权因子：结合预计完成时间计算加权负载
        static constexpr float TIME_WEIGHT_FACTOR = 0.5f;
        // 加权负载阈值，用于触发弹性协助（基础值，会被动态调整）
        static constexpr int BASE_WEIGHTED_LOAD_THRESHOLD = 150;
        // 动态阈值调整相关参数
        static constexpr float HIGH_LOAD_AGENT_RATIO = 0.3f;  // 空闲智能体少于30%视为高负载
        static constexpr float LOW_LOAD_AGENT_RATIO = 0.7f;   // 空闲智能体多于70%视为低负载
        static constexpr int THRESHOLD_ADJUSTMENT_STEP = 30;  // 阈值调整步长
        static constexpr int MAX_WEIGHTED_LOAD_THRESHOLD = 250; // 最大阈值（高负载时）
        static constexpr int MIN_WEIGHTED_LOAD_THRESHOLD = 80;  // 最小阈值（低负载时）
        // 历史负载状态用于恢复/降级判断
        int prev_free_agent_count = 0;
        int current_dynamic_threshold = BASE_WEIGHTED_LOAD_THRESHOLD;
        
        // 计算智能体当前工作负载
        int computeAgentLoad(int agent_id);
        // 计算智能体加权负载（结合预计完成时间）
        float computeWeightedLoad(int agent_id);
        // 基于全局空闲智能体数量计算动态阈值
        int computeDynamicThreshold(int free_agent_count, int total_agent_count);
};
