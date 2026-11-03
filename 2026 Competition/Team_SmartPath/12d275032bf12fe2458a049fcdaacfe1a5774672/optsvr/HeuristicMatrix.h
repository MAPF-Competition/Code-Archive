// optsvr/HeuristicMatrix.h — 多线程预计算全量距离矩阵
//
// 核心思想（移植自 LORR24 冠军方案）：
//   - 预处理阶段用多线程并行 BFS 预计算所有可通行 cell 之间的距离
//   - 运行时 get() 查询 O(1)，只读，天然线程安全
//   - 用 uint16_t 存储距离（最大 65535，足够覆盖所有合理地图）
//
// 内存估算：n_free² × 2 bytes
//   - warehouse_small (1277 free cells): ~3.1 MB
//   - warehouse_large (38586 free cells): ~2.8 GB
//   - game_brc202d (43151 free cells): ~3.5 GB
//   - city_paris_256 (47240 free cells): ~4.3 GB
//   - sortation_large (54320 free cells): ~5.6 GB （最大的比赛地图）
//
// 评测环境：128 GB RAM + 32 核 CPU + 30 分钟预处理 → 所有比赛地图均可全量预计算
// 安全阈值 MAX_PRECOMPUTE_CELLS=60000，超出的地图回退到 lazy BFS
#pragma once

#include "SharedEnv.h"
#include <vector>
#include <cstdint>
#include <chrono>

namespace optsvr {

// 无效距离标记（对应 uint16_t 最大值）
constexpr uint16_t DIST_UNREACHABLE = 0xFFFF;

class HeuristicMatrix {
public:
    // 构建距离矩阵（在预处理阶段调用，使用多线程 BFS）
    // env: 共享环境
    // n_threads: 线程数，0=自动检测
    // deadline: 预处理截止时间
    void build(SharedEnvironment* env, int n_threads,
               std::chrono::steady_clock::time_point deadline);

    // 查询距离 source → target（O(1)，只读，线程安全）
    // 返回 uint16_t 距离，若不可达返回 DIST_UNREACHABLE
    // source, target 是 map 坐标（0-based cell index）
    uint16_t get(int source, int target) const;

    // 是否已完成预计算
    bool is_ready() const { return ready_; }

    // 可通行 cell 数量
    int n_free_cells() const { return n_free_; }

    // 预计算覆盖的 cell 数量（可能因超时而不完整）
    int n_computed() const { return n_computed_; }

    // 预计算耗时（毫秒）
    int build_time_ms() const { return build_time_ms_; }

private:
    bool ready_ = false;

    // 地图信息
    int map_size_ = 0;
    int n_free_ = 0;

    // cell_index → compressed_index (仅可通行 cell 有映射)
    // 不可通行的 cell 映射到 -1
    std::vector<int> cell_to_idx_;

    // compressed_index → cell_index
    std::vector<int> idx_to_cell_;

    // 距离矩阵 [target_compressed][source_compressed] = dist
    // 存储为一维数组以减少内存碎片
    // 索引方式: matrix_[target_idx * n_free_ + source_idx]
    std::vector<uint16_t> matrix_;

    // 邻居表（复用 global_neighbors 或自建）
    std::vector<std::vector<int>> neighbors_;

    // 统计
    int n_computed_ = 0;
    int build_time_ms_ = 0;

    // 为一个 target cell 做完整 BFS
    void bfs_from(int target_compressed_idx);
};

// ================================================================
// 全局单例 + 便捷接口
// ================================================================

// 全局距离矩阵实例
HeuristicMatrix& heuristic_matrix();

// 便捷查询接口：
// 如果矩阵已就绪，用 O(1) 查询；否则回退到 DefaultPlanner::get_h()
int get_h_fast(SharedEnvironment* env, int source, int target);

} // namespace optsvr
