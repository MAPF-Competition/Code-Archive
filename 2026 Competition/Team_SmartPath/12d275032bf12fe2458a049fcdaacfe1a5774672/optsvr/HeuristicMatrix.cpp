// optsvr/HeuristicMatrix.cpp — 多线程预计算全量距离矩阵实现
//
// BFS 方式：简单四方向无权 BFS（和 DefaultPlanner::get_heuristic 一致）
// 从每个可通行 target cell 出发做反向 BFS，得到所有 source 到该 target 的距离
// 多线程并行：每个线程负责一批 target cell 的 BFS
#include "HeuristicMatrix.h"
#include "heuristics.h"  // DefaultPlanner::get_h 回退
#include "Config.h"

#include <thread>
#include <atomic>
#include <deque>
#include <algorithm>
#include <iostream>
#include <cstdio>

namespace optsvr {

// ================================================================
// 全局单例
// ================================================================
HeuristicMatrix& heuristic_matrix() {
    static HeuristicMatrix instance;
    return instance;
}

// ================================================================
// get_h_fast — 便捷查询接口
// 如果矩阵已就绪，O(1) 查询；否则回退到 lazy BFS
// ================================================================
int get_h_fast(SharedEnvironment* env, int source, int target) {
    auto& hm = heuristic_matrix();
    if (hm.is_ready()) {
        uint16_t d = hm.get(source, target);
        if (d == DIST_UNREACHABLE) return INT_MAX / 2;  // 与 MAX_TIMESTEP 一致
        return static_cast<int>(d);
    }
    // 回退到 DefaultPlanner 的 lazy BFS
    return DefaultPlanner::get_h(env, source, target);
}

// ================================================================
// bfs_from — 从一个 target cell 出发做完整 BFS（反向 BFS）
//
// 填充 matrix_[target_idx * n_free_ + source_idx] 对所有可达的 source
// ================================================================
void HeuristicMatrix::bfs_from(int target_idx) {
    int target_cell = idx_to_cell_[target_idx];

    // 指向矩阵中 target_idx 对应的那一行
    uint16_t* row = &matrix_[static_cast<size_t>(target_idx) * n_free_];

    // BFS 使用线程局部 deque（避免竞态）
    std::deque<std::pair<int, uint16_t>> queue;  // (cell_index, dist)
    queue.push_back({target_cell, 0});
    row[target_idx] = 0;

    while (!queue.empty()) {
        auto [cell, dist] = queue.front();
        queue.pop_front();

        uint16_t next_dist = dist + 1;

        for (int neighbor : neighbors_[cell]) {
            int nidx = cell_to_idx_[neighbor];
            if (nidx < 0) continue;  // 不可通行（不应发生，但防御性检查）

            if (next_dist < row[nidx]) {
                row[nidx] = next_dist;
                queue.push_back({neighbor, next_dist});
            }
        }
    }
}

// ================================================================
// build — 预处理阶段调用，多线程 BFS 预计算距离矩阵
// ================================================================
void HeuristicMatrix::build(SharedEnvironment* env, int n_threads,
                            std::chrono::steady_clock::time_point deadline)
{
    auto start_time = std::chrono::steady_clock::now();

    map_size_ = static_cast<int>(env->map.size());

    // ---- Step 1: 建立 cell ↔ compressed index 的映射 ----
    cell_to_idx_.assign(map_size_, -1);
    idx_to_cell_.clear();
    idx_to_cell_.reserve(map_size_ / 2);  // 预估

    for (int i = 0; i < map_size_; i++) {
        if (env->map[i] == 0) {  // 可通行
            cell_to_idx_[i] = static_cast<int>(idx_to_cell_.size());
            idx_to_cell_.push_back(i);
        }
    }
    n_free_ = static_cast<int>(idx_to_cell_.size());

    // ---- Step 2: 检查 n_free 是否在可计算范围内 ----
    if (n_free_ == 0) {
        fprintf(stderr, "[HeuristicMatrix] No free cells, skipping\n");
        return;
    }

    // 内存需求: n_free² × 2 bytes
    size_t mem_bytes = static_cast<size_t>(n_free_) * n_free_ * sizeof(uint16_t);
    size_t mem_mb = mem_bytes / (1024 * 1024);

    if (n_free_ > MAX_PRECOMPUTE_CELLS) {
        fprintf(stderr,
            "[HeuristicMatrix] n_free=%d exceeds MAX_PRECOMPUTE_CELLS=%d, "
            "skipping precompute (would need ~%zu MB)\n",
            n_free_, MAX_PRECOMPUTE_CELLS, mem_mb);
        return;
    }

    fprintf(stderr,
        "[HeuristicMatrix] n_free=%d, matrix size=%.1f MB, starting build...\n",
        n_free_, static_cast<float>(mem_mb));

    // ---- Step 3: 分配矩阵内存 ----
    try {
        matrix_.assign(static_cast<size_t>(n_free_) * n_free_, DIST_UNREACHABLE);
    } catch (const std::bad_alloc&) {
        fprintf(stderr,
            "[HeuristicMatrix] Failed to allocate %zu MB, skipping\n", mem_mb);
        return;
    }

    // ---- Step 4: 构建邻居表 ----
    neighbors_.resize(map_size_);
    int rows = env->rows;
    int cols = env->cols;
    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < cols; c++) {
            int loc = r * cols + c;
            if (env->map[loc] != 0) continue;  // 障碍物跳过

            neighbors_[loc].clear();
            if (r > 0     && env->map[loc - cols] == 0) neighbors_[loc].push_back(loc - cols);
            if (r < rows-1 && env->map[loc + cols] == 0) neighbors_[loc].push_back(loc + cols);
            if (c > 0     && env->map[loc - 1] == 0)    neighbors_[loc].push_back(loc - 1);
            if (c < cols-1 && env->map[loc + 1] == 0)    neighbors_[loc].push_back(loc + 1);
        }
    }

    // ---- Step 5: 确定线程数 ----
    if (n_threads <= 0) {
        n_threads = static_cast<int>(std::thread::hardware_concurrency());
        if (n_threads <= 0) n_threads = 4;  // fallback
    }
    // 不需要比 n_free 更多的线程
    n_threads = std::min(n_threads, n_free_);

    fprintf(stderr, "[HeuristicMatrix] Using %d threads for BFS\n", n_threads);

    // ---- Step 6: 多线程并行 BFS ----
    std::atomic<int> next_task{0};
    std::atomic<int> completed{0};
    std::atomic<bool> timed_out{false};

    auto worker = [this, &next_task, &completed, &timed_out, &deadline]() {
        while (!timed_out.load(std::memory_order_relaxed)) {
            int idx = next_task.fetch_add(1, std::memory_order_relaxed);
            if (idx >= n_free_) break;

            // 检查时间
            if (std::chrono::steady_clock::now() > deadline) {
                timed_out.store(true, std::memory_order_relaxed);
                break;
            }

            bfs_from(idx);
            completed.fetch_add(1, std::memory_order_relaxed);
        }
    };

    if (n_threads == 1) {
        // 单线程执行
        worker();
    } else {
        std::vector<std::thread> threads;
        threads.reserve(n_threads);
        for (int t = 0; t < n_threads; t++) {
            threads.emplace_back(worker);
        }
        for (auto& th : threads) {
            th.join();
        }
    }

    n_computed_ = completed.load();

    auto end_time = std::chrono::steady_clock::now();
    build_time_ms_ = static_cast<int>(
        std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count());

    // 只有全部 target 都完成了才标记为 ready
    if (n_computed_ >= n_free_) {
        ready_ = true;
        fprintf(stderr,
            "[HeuristicMatrix] Build complete: %d/%d targets in %d ms\n",
            n_computed_, n_free_, build_time_ms_);
    } else {
        // 部分完成也标记 ready（已计算的 target 可用，未计算的回退到 lazy BFS）
        // 但为了安全，只有全部完成才 ready
        fprintf(stderr,
            "[HeuristicMatrix] Build PARTIAL: %d/%d targets in %d ms (timeout)\n",
            n_computed_, n_free_, build_time_ms_);
        // 超时了 → 不标记 ready，释放内存，全回退到 lazy BFS
        matrix_.clear();
        matrix_.shrink_to_fit();
        cell_to_idx_.clear();
        idx_to_cell_.clear();
        neighbors_.clear();
        n_free_ = 0;
    }
}

// ================================================================
// get — O(1) 查询距离
// ================================================================
uint16_t HeuristicMatrix::get(int source, int target) const {
    if (!ready_ || source < 0 || target < 0
        || source >= map_size_ || target >= map_size_) {
        return DIST_UNREACHABLE;
    }

    int si = cell_to_idx_[source];
    int ti = cell_to_idx_[target];

    // 不可通行的 cell → UNREACHABLE
    if (si < 0 || ti < 0) return DIST_UNREACHABLE;

    return matrix_[static_cast<size_t>(ti) * n_free_ + si];
}

} // namespace optsvr
