#pragma once
// ============================================================
// LandmarkOracle: BFS-based landmark distance oracle
//
// Built during preprocessing (30-min budget). Selects uniformly
// distributed landmark cells, runs BFS from each, stores distance
// tables. At query time, estimates distance between any two cells:
//
//   d_est(a, b) = min_L( dist[L][a] + dist[L][b] )
//
// Far more accurate than Manhattan on obstacle-rich maps.
//
// Memory: num_landmarks * map_size * sizeof(int16_t)
// Example: 300 landmarks * 255K cells = ~150MB (fits in 128GB)
// ============================================================

#include <vector>
#include <cstdint>
#include <queue>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <iostream>
#include <climits>

class LandmarkOracle {
public:
    // Build the oracle during preprocessing.
    void build(const std::vector<int>& map, int rows, int cols,
               int target_landmarks, int time_budget_ms)
    {
        using Clock = std::chrono::steady_clock;
        auto t0 = Clock::now();

        rows_ = rows;
        cols_ = cols;
        map_size_ = rows * cols;

        // Select landmarks via uniform grid sampling.
        auto landmarks = select_landmarks(map, rows, cols, target_landmarks);
        num_landmarks_ = static_cast<int>(landmarks.size());

        if (num_landmarks_ == 0) { ready_ = false; return; }

        // Allocate: num_landmarks x map_size.
        dist_.assign(num_landmarks_, std::vector<int16_t>(map_size_, -1));

        int dr[] = {0, 1, 0, -1};
        int dc[] = {1, 0, -1, 0};

        auto deadline = t0 + std::chrono::milliseconds(time_budget_ms);
        int completed = 0;

        for (int li = 0; li < num_landmarks_; li++) {
            if (li % 10 == 0 && Clock::now() > deadline) {
                num_landmarks_ = completed;
                dist_.resize(num_landmarks_);
                break;
            }
            bfs(map, rows, cols, landmarks[li], dist_[li], dr, dc);
            completed++;
        }

        auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            Clock::now() - t0).count();

        std::cerr << "[LandmarkOracle] built " << num_landmarks_
                  << " landmarks, map=" << rows << "x" << cols
                  << ", elapsed=" << elapsed_ms << "ms"
                  << ", mem~=" << (num_landmarks_ * map_size_ * 2 / (1024*1024)) << "MB"
                  << std::endl;

        ready_ = (num_landmarks_ > 0);
    }

    // Estimate distance: min_L(d(L,from) + d(L,to)).
    // Upper bound, but much tighter than Manhattan on obstacle maps.
    inline int estimate_distance(int from, int to) const {
        if (!ready_) return manhattan(from, to);
        int best = INT_MAX;
        for (int li = 0; li < num_landmarks_; li++) {
            int da = dist_[li][from];
            int db = dist_[li][to];
            if (da < 0 || db < 0) continue;
            int sum = static_cast<int>(da) + static_cast<int>(db);
            if (sum < best) best = sum;
        }
        return (best == INT_MAX) ? manhattan(from, to) : best;
    }

    // Lower bound (triangle inequality): max_L |d(L,from) - d(L,to)|.
    // Admissible, tighter than Manhattan.
    inline int lower_bound(int from, int to) const {
        if (!ready_) return manhattan(from, to);
        int best = 0;
        for (int li = 0; li < num_landmarks_; li++) {
            int da = dist_[li][from];
            int db = dist_[li][to];
            if (da < 0 || db < 0) continue;
            int diff = std::abs(static_cast<int>(da) - static_cast<int>(db));
            if (diff > best) best = diff;
        }
        return best;
    }

    bool is_ready() const { return ready_; }
    int num_landmarks() const { return num_landmarks_; }

private:
    int rows_ = 0, cols_ = 0, map_size_ = 0;
    int num_landmarks_ = 0;
    bool ready_ = false;
    std::vector<std::vector<int16_t>> dist_;

    inline int manhattan(int from, int to) const {
        int r1 = from / cols_, c1 = from % cols_;
        int r2 = to / cols_, c2 = to % cols_;
        return std::abs(r1 - r2) + std::abs(c1 - c2);
    }

    std::vector<int> select_landmarks(
        const std::vector<int>& map, int rows, int cols, int target)
    {
        int grid_side = std::max(2, static_cast<int>(std::sqrt(static_cast<double>(target))));
        int grid_r = grid_side, grid_c = grid_side;
        while (grid_r * grid_c < target && grid_r < rows && grid_c < cols) {
            if (grid_r <= grid_c) grid_r++; else grid_c++;
        }

        std::vector<int> landmarks;
        landmarks.reserve(grid_r * grid_c);
        int search_radius = std::max(rows / grid_r, cols / grid_c) + 2;

        for (int gi = 0; gi < grid_r; gi++) {
            int tr = rows * (2 * gi + 1) / (2 * grid_r);
            for (int gj = 0; gj < grid_c; gj++) {
                int tc = cols * (2 * gj + 1) / (2 * grid_c);
                int best_loc = -1, best_dist = INT_MAX;
                for (int dr = -search_radius; dr <= search_radius; dr++) {
                    int r = tr + dr;
                    if (r < 0 || r >= rows) continue;
                    for (int dc = -search_radius; dc <= search_radius; dc++) {
                        int c = tc + dc;
                        if (c < 0 || c >= cols) continue;
                        int loc = r * cols + c;
                        if (map[loc] != 0) continue;
                        int d = std::abs(dr) + std::abs(dc);
                        if (d < best_dist) { best_dist = d; best_loc = loc; }
                    }
                }
                if (best_loc >= 0) {
                    bool dup = false;
                    for (int prev : landmarks)
                        if (prev == best_loc) { dup = true; break; }
                    if (!dup) landmarks.push_back(best_loc);
                }
            }
        }
        return landmarks;
    }

    void bfs(const std::vector<int>& map, int rows, int cols,
             int source, std::vector<int16_t>& dist,
             const int dr[], const int dc[])
    {
        std::queue<int> q;
        dist[source] = 0;
        q.push(source);
        while (!q.empty()) {
            int curr = q.front(); q.pop();
            int r = curr / cols, c = curr % cols;
            int16_t nd = dist[curr] + 1;
            for (int d = 0; d < 4; d++) {
                int nr = r + dr[d], nc = c + dc[d];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                int nloc = nr * cols + nc;
                if (map[nloc] != 0 || dist[nloc] >= 0) continue;
                dist[nloc] = nd;
                q.push(nloc);
            }
        }
    }
};
