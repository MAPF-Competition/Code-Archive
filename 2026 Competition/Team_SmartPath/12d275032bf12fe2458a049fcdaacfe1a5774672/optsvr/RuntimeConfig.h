// optsvr/RuntimeConfig.h — 运行时参数配置
// 支持通过环境变量覆盖编译期默认值，无需重新编译
// 提交评测时环境变量不存在，自动回退到 Config.h 中的 constexpr 默认值
#pragma once

#include <cstdlib>
#include <string>
#include <iostream>
#include "Config.h"

namespace optsvr {

struct RuntimeConfig {
    // ============ 参数字段 ============
    bool  use_opt_scheduler;
    int   score_mode;           // 0=dist_only, 1=dist+len, 2=距离比例, 3=weighted, 5=5*dist+task_len
    bool  use_greedy_heap;      // true=用 GreedyHeapMatcher（独立于 score_mode，只和匹配算法有关）
    int   candidate_topk;
    float congestion_decay;
    float difficulty_weight;
    int   grid_cell_size;       // Grid 分块大小（N×N cell = 1 grid）
    int   grid_radius;          // 拥塞查询时考虑的 grid 半径
    bool  congestion_use_history; // true=累积历史衰减; false=每轮只用当前快照
    bool  reassign_enabled;     // true=允许重分配未打开的任务（idx_next_loc==0）
    float reassign_keep_bias;    // 重分配时对原有配对的 score 偏好
    int   total_steps;          // 模拟总步数（用于新思路后期切换）
    int   debug_level;          // 0=静默（仅错误/警告）; 1=输出调试信息

    // 全局线程数（heap rebuild + 预计算 BFS 共用）
    int   num_threads;          // 并行线程数，0=自动检测

    // GreedyHeap 匹配器参数（use_greedy_heap=true 时生效）
    float heap_dist_weight;     // dist_to_start 权重（LORR24 默认 5）
    int   heap_rebuild_pct;     // rebuild 阶段占总预算的百分比
    int   heap_lns_time_ms;     // LNS 优化时间（ms），0=关闭
    int   heap_sort_k;          // 排序前 K 个候选，0=全量排序

    // 距离矩阵预计算参数
    bool  precompute_heuristic; // true=预处理阶段预计算全量距离矩阵
    int   max_precompute_cells; // n_free 超过此值时跳过预计算

    // Executor 区域化动态窗口参数
    bool  exec_region_window_enabled;
    int   exec_region_grid_size;
    int   exec_region_window_min;
    int   exec_region_window_max;
    int   exec_region_window_default;
    int   exec_region_obs_ticks;
    float exec_region_flow_threshold;
    float exec_region_congest_threshold;

    // ============ 单例访问 ============
    static RuntimeConfig& instance() {
        static RuntimeConfig cfg;
        return cfg;
    }

    // 在 initialize 阶段调用一次，从环境变量加载参数
    void load_from_env() {
        use_opt_scheduler   = read_bool("OPT_USE_OPT_SCHEDULER",   USE_OPT_SCHEDULER);
        score_mode          = read_int ("OPT_SCORE_MODE",           SCORE_MODE);
        use_greedy_heap     = read_bool("OPT_USE_GREEDY_HEAP",     USE_GREEDY_HEAP);
        candidate_topk      = read_int ("OPT_CANDIDATE_TOPK",       CANDIDATE_TOPK);
        congestion_decay    = read_float("OPT_CONGESTION_DECAY",    CONGESTION_DECAY);
        difficulty_weight   = read_float("OPT_DIFFICULTY_WEIGHT",   DIFFICULTY_WEIGHT);
        grid_cell_size      = read_int ("OPT_GRID_CELL_SIZE",       CONGESTION_GRID_CELL);
        grid_radius         = read_int ("OPT_GRID_RADIUS",          CONGESTION_GRID_RADIUS);
        congestion_use_history = read_bool("OPT_CONGESTION_USE_HISTORY", CONGESTION_USE_HISTORY);
        reassign_enabled    = read_bool("OPT_REASSIGN_ENABLED",     REASSIGN_ENABLED);
        reassign_keep_bias  = read_float("OPT_REASSIGN_KEEP_BIAS",  REASSIGN_KEEP_BIAS);
        total_steps         = read_int ("OPT_TOTAL_STEPS",          TOTAL_STEPS);
        debug_level         = read_int ("OPT_DEBUG_LEVEL",          DEBUG_LEVEL);

        // 全局线程数
        num_threads         = read_int ("OPT_NUM_THREADS",           NUM_THREADS);

        // GreedyHeap 参数（use_greedy_heap=true 时生效）
        heap_dist_weight    = read_float("OPT_HEAP_DIST_WEIGHT",   HEAP_DIST_WEIGHT);
        heap_rebuild_pct    = read_int ("OPT_HEAP_REBUILD_PCT",     HEAP_REBUILD_PCT);
        heap_lns_time_ms    = read_int ("OPT_HEAP_LNS_TIME_MS",    HEAP_LNS_TIME_MS);
        heap_sort_k         = read_int ("OPT_HEAP_SORT_K",          HEAP_SORT_K);

        // 距离矩阵预计算参数
        precompute_heuristic = read_bool("OPT_PRECOMPUTE_HEURISTIC", PRECOMPUTE_HEURISTIC);
        max_precompute_cells = read_int ("OPT_MAX_PRECOMPUTE_CELLS", MAX_PRECOMPUTE_CELLS);

        exec_region_window_enabled    = read_bool ("OPT_EXEC_REGION_WINDOW_ENABLED",    EXEC_REGION_WINDOW_ENABLED);
        exec_region_grid_size         = read_int  ("OPT_EXEC_REGION_GRID_SIZE",         EXEC_REGION_GRID_SIZE);
        exec_region_window_min        = read_int  ("OPT_EXEC_REGION_WINDOW_MIN",        EXEC_REGION_WINDOW_MIN);
        exec_region_window_max        = read_int  ("OPT_EXEC_REGION_WINDOW_MAX",        EXEC_REGION_WINDOW_MAX);
        exec_region_window_default    = read_int  ("OPT_EXEC_REGION_WINDOW_DEFAULT",    EXEC_REGION_WINDOW_DEFAULT);
        exec_region_obs_ticks         = read_int  ("OPT_EXEC_REGION_OBS_TICKS",         EXEC_REGION_OBS_TICKS);
        exec_region_flow_threshold    = read_float("OPT_EXEC_REGION_FLOW_THRESHOLD",    EXEC_REGION_FLOW_THRESHOLD);
        exec_region_congest_threshold = read_float("OPT_EXEC_REGION_CONGEST_THRESHOLD", EXEC_REGION_CONGEST_THRESHOLD);

        if (debug_level >= 1) print_config();
    }

private:
    RuntimeConfig() {
        // 默认用编译期常量初始化
        use_opt_scheduler   = USE_OPT_SCHEDULER;
        score_mode          = SCORE_MODE;
        use_greedy_heap     = USE_GREEDY_HEAP;
        candidate_topk      = CANDIDATE_TOPK;
        congestion_decay    = CONGESTION_DECAY;
        difficulty_weight   = DIFFICULTY_WEIGHT;
        grid_cell_size      = CONGESTION_GRID_CELL;
        grid_radius         = CONGESTION_GRID_RADIUS;
        congestion_use_history = CONGESTION_USE_HISTORY;
        reassign_enabled    = REASSIGN_ENABLED;
        reassign_keep_bias  = REASSIGN_KEEP_BIAS;
        total_steps         = TOTAL_STEPS;
        debug_level         = DEBUG_LEVEL;

        // 全局线程数
        num_threads         = NUM_THREADS;

        // GreedyHeap 参数（use_greedy_heap=true 时生效）
        heap_dist_weight    = HEAP_DIST_WEIGHT;
        heap_rebuild_pct    = HEAP_REBUILD_PCT;
        heap_lns_time_ms    = HEAP_LNS_TIME_MS;
        heap_sort_k         = HEAP_SORT_K;

        // 距离矩阵预计算参数
        precompute_heuristic = PRECOMPUTE_HEURISTIC;
        max_precompute_cells = MAX_PRECOMPUTE_CELLS;

        exec_region_window_enabled    = EXEC_REGION_WINDOW_ENABLED;
        exec_region_grid_size         = EXEC_REGION_GRID_SIZE;
        exec_region_window_min        = EXEC_REGION_WINDOW_MIN;
        exec_region_window_max        = EXEC_REGION_WINDOW_MAX;
        exec_region_obs_ticks         = EXEC_REGION_OBS_TICKS;
        exec_region_flow_threshold    = EXEC_REGION_FLOW_THRESHOLD;
        exec_region_congest_threshold = EXEC_REGION_CONGEST_THRESHOLD;
    }

    // ============ 环境变量读取辅助函数 ============
    static bool read_bool(const char* name, bool default_val) {
        const char* val = std::getenv(name);
        if (!val) return default_val;
        std::string s(val);
        return (s == "1" || s == "true" || s == "True" || s == "TRUE");
    }

    static int read_int(const char* name, int default_val) {
        const char* val = std::getenv(name);
        if (!val) return default_val;
        try { return std::stoi(val); }
        catch (...) { return default_val; }
    }

    static float read_float(const char* name, float default_val) {
        const char* val = std::getenv(name);
        if (!val) return default_val;
        try { return std::stof(val); }
        catch (...) { return default_val; }
    }

    void print_config() const {
        std::cerr << "[optsvr] RuntimeConfig loaded:\n"
                  << "  use_opt_scheduler   = " << use_opt_scheduler << "\n"
                  << "  score_mode          = " << score_mode << "\n"
                  << "  use_greedy_heap     = " << use_greedy_heap << "\n"
                  << "  candidate_topk      = " << candidate_topk << "\n"
                  << "  congestion_decay    = " << congestion_decay << "\n"
                  << "  difficulty_weight   = " << difficulty_weight << "\n"
                  << "  grid_cell_size      = " << grid_cell_size << "\n"
                  << "  grid_radius         = " << grid_radius << "\n"
                  << "  congestion_use_history = " << congestion_use_history << "\n"
                  << "  reassign_enabled    = " << reassign_enabled << "\n"
                  << "  reassign_keep_bias  = " << reassign_keep_bias << "\n"
                  << "  total_steps         = " << total_steps << "\n"
                  << "  debug_level         = " << debug_level << "\n"
                  << "  heap_dist_weight    = " << heap_dist_weight << "\n"
                  << "  num_threads         = " << num_threads << "\n"
                  << "  heap_rebuild_pct    = " << heap_rebuild_pct << "\n"
                  << "  heap_lns_time_ms    = " << heap_lns_time_ms << "\n"
                  << "  heap_sort_k         = " << heap_sort_k << "\n"
                  << "  precompute_heuristic = " << precompute_heuristic << "\n"
                  << "  max_precompute_cells = " << max_precompute_cells << "\n"
                  << "  exec_region_window_enabled = " << exec_region_window_enabled << "\n"
                  << "  exec_region_grid_size = " << exec_region_grid_size << "\n"
                  << "  exec_region_window_min = " << exec_region_window_min << "\n"
                  << "  exec_region_window_max = " << exec_region_window_max << "\n"
                  << "  exec_region_window_default = " << exec_region_window_default << "\n"
                  << "  exec_region_obs_ticks = " << exec_region_obs_ticks << "\n"
                  << "  exec_region_flow_threshold = " << exec_region_flow_threshold << "\n"
                  << "  exec_region_congest_threshold = " << exec_region_congest_threshold << "\n";
    }
};

// 便捷访问宏（使用时类似 optsvr::cfg().hungarian_threshold）
inline RuntimeConfig& cfg() { return RuntimeConfig::instance(); }

} // namespace optsvr
