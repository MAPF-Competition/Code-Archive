// optsvr/Config.h — 编译期默认参数（提交评测时使用这些值）
#pragma once

namespace optsvr {

// ============ 主开关 ============
constexpr bool  USE_OPT_SCHEDULER       = true;    // false = baseline

// ============ 打分模式（决定评分函数，与匹配算法无关） ============
// 0 = score = dist_to_start（只看距离，消融最优）
// 1 = score = dist_to_start + task_length
// 2 = 距离比例评分（新思路：系数 = len/avg_len，后期直接加 len）
// 3 = dist + difficulty_weight * (task_len + congestion)
// 5 = 5*dist + task_length（加权距离公式）
constexpr int   SCORE_MODE              = 5;       // 默认 dist_only（消融最优）

// ============ 匹配算法选择（与打分公式正交） ============
// false = TaskMatcher 路径（小规模匈牙利 / 大规模自动 greedy_topk）
// true  = GreedyHeapMatcher（LORR24 风格：per-robot sorted list + global min-heap 贪心）
constexpr bool  USE_GREEDY_HEAP         = true;    // 默认关闭，由 MapTuner 根据规模自动开启

// ============ 匹配策略 ============
constexpr int   CANDIDATE_TOPK          = 50;      // 大规模时每个 agent 的候选任务数

// ============ 拥塞热力图 ============
constexpr float CONGESTION_DECAY        = 0.9f;    // 衰减因子

// ============ 任务难度 ============
constexpr float DIFFICULTY_WEIGHT       = 0.3f;    // 难度在评分中的权重

// ============ 区域划分（Grid-based 拥塞） ============
constexpr int   CONGESTION_GRID_CELL    = 4;       // Grid 分块大小（4×4 个 cell 为一个 grid）
constexpr int   CONGESTION_GRID_RADIUS  = 1;       // 查询时考虑的 grid 半径（半径=0 → 仅当前 grid，半径=1 → 3×3 grids）
constexpr bool  CONGESTION_USE_HISTORY  = false;   // true=累积历史衰减; false=每轮只用当前 agent 分布（当前最优）

// ============ 任务重分配 ============
constexpr bool  REASSIGN_ENABLED        = true;    // true=允许重分配未打开的任务（idx_next_loc==0）
constexpr float REASSIGN_KEEP_BIAS      = 10.0f;   // 重分配时对原有配对的 score 偏好（减去此值，越大越倾向保留原分配）

// ============ 模拟总步数（用于新思路后期切换） ============
constexpr int   TOTAL_STEPS             = 1000;    // 模拟总步数（从命令行 -s 传入）

// ============ 调试日志级别 ============
// 0 = 静默（仅输出错误/异常，适合提交评测）
// 1 = 概要信息（config 打印、匹配策略选择、reassign summary 等）
// 2 = 逐条细节（reassign 每个 agent 新旧 task 对比等高频日志）
constexpr int   DEBUG_LEVEL             = 0;

// ============ 全局线程数 ============
constexpr int   NUM_THREADS             = 0;       // 并行线程数（heap rebuild + 预计算 BFS 共用），0=自动检测

// ============ GreedyHeap 匹配器参数（use_greedy_heap=true 时生效） ============
constexpr float HEAP_DIST_WEIGHT        = 5.0f;    // dist_to_start 的权重（LORR24 原始值为 5）
constexpr int   HEAP_REBUILD_PCT        = 60;      // rebuild 阶段占总时间预算的百分比（60%）
constexpr int   HEAP_LNS_TIME_MS        = 0;       // LNS 优化阶段时间（ms），0=关闭
constexpr int   HEAP_SORT_K             = 500;     // rebuild 排序前 K 个候选（nth_element + partial_sort）
                                                    // 0 或 >= m 时全量排序；默认 500 覆盖 98%+ skip ratio

// ============ 距离矩阵预计算（多线程 BFS） ============
constexpr bool  PRECOMPUTE_HEURISTIC    = true;    // true=预处理阶段多线程预计算全量距离矩阵
constexpr int   MAX_PRECOMPUTE_CELLS    = 60000;   // n_free 超过此值时跳过预计算
                                                    // 评测环境 128 GB RAM + 30 min 预处理
                                                    // 最大地图 sortation_large n_free=54320 需要 ~5.6 GB，足够

// ============ Executor 区域化动态窗口参数 ============
// 把地图按 grid_size×grid_size 划分区域，每个区域根据最近 obs_ticks 内的
// 成功 pop 比例（move_rate = 成功 pop 次数 / 尝试 FW 的 agent 次数）独立决定 window_size。
// move_rate 范围 [0,1]：1 = 所有尝试 FW 的 agent 都成功移动，0 = 全部被阻塞。
// 通畅区域扩窗到 2（多预约一步减少空转），拥堵区域缩窗到 1（减少 TPG 级联阻塞）。
constexpr bool  EXEC_REGION_WINDOW_ENABLED    = true;   // 区域动态窗口总开关
constexpr int   EXEC_REGION_GRID_SIZE         = 3;      // 区域大小（3×3 cell = 1 region，可配置）
constexpr int   EXEC_REGION_WINDOW_MIN        = 1;      // 区域窗口下限
constexpr int   EXEC_REGION_WINDOW_MAX        = 2;      // 区域窗口上限（TPG 有效步长仅 1-2）
constexpr int   EXEC_REGION_WINDOW_DEFAULT    = 2;      // 每个区域 window_size 的初始默认值（在动态调节前）
constexpr int   EXEC_REGION_OBS_TICKS         = 10;     // 观测窗口（tick 数），1 通信周期 = 10 tick
constexpr float EXEC_REGION_FLOW_THRESHOLD    = 0.60f;  // 成功率 ≥ 60% → 通畅 → window=2
constexpr float EXEC_REGION_CONGEST_THRESHOLD = 0.30f;  // 成功率 ≤ 30% → 拥堵 → window=1

} // namespace optsvr
