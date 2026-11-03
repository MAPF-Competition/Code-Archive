#pragma once
// ============================================================================
// src/dp_fork/preopen_distance_oracle.h -- exact BFS distance oracle for the
// pre-open errand rematch mechanism (docs/PREOPEN_REMATCH_SPEC.md, A1 core).
//
// Faithful port of TaskScheduler::DistanceOracle (ref TaskScheduler.cpp:72-291),
// lifted out of the TaskScheduler class into a standalone, header-only class in
// namespace dp_fork::preopen so it can be built + unit-tested with a plain
// `g++ -std=c++17` against only the framework headers (SharedEnv.h) + STL.
//
// SCOPE FOR maze/room (the only eligible signatures): cells <= 250000 => the
// oracle is ALWAYS in the exact regime (exact_enabled_), so distance() answers
// from a lazily-built, LRU-cached full BFS table per source. The landmark
// approximation path (build_landmarks / approximate_distance / bfs_table_until)
// is ported verbatim for faithfulness but is DEAD on every eligible map -- it
// only arms when cells > 250000, which eligibility already excludes.
//
// This is the shared base header of the three-file split: the pure grid helpers
// (valid_cell / neighbors / manhattan) live here because the oracle is the most
// primitive of the three modules; preopen_topology.h and preopen_rematch.h
// include this header and reuse them (inline + #pragma once => no ODR clash).
//
// Determinism: pure integer BFS, no RNG, no wall-clock branch in the exact path
// (bfs_table has no deadline). Same map + same (source,target) -> same distance.
// ============================================================================

#include "SharedEnv.h"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <deque>
#include <queue>
#include <unordered_map>
#include <vector>

namespace dp_fork::preopen {

// Sentinel "unreachable" distance (ref TaskScheduler.h:29). Fits in int and is
// large enough that summed path costs stay comparable without overflow.
inline constexpr int kInfDistance = 268435455;

// ---- shared grid helpers (the base-module primitives) ----------------------

inline bool valid_cell(const SharedEnvironment* env, int loc) {
    return env != nullptr &&
           loc >= 0 &&
           loc < static_cast<int>(env->map.size()) &&
           env->map[loc] == 0;
}

inline std::vector<int> neighbors(const SharedEnvironment* env, int loc) {
    std::vector<int> out;
    if (!valid_cell(env, loc)) return out;

    const int row = loc / env->cols;
    const int col = loc % env->cols;
    out.reserve(4);

    if (col + 1 < env->cols && valid_cell(env, loc + 1)) out.push_back(loc + 1);
    if (row + 1 < env->rows && valid_cell(env, loc + env->cols)) out.push_back(loc + env->cols);
    if (col > 0 && valid_cell(env, loc - 1)) out.push_back(loc - 1);
    if (row > 0 && valid_cell(env, loc - env->cols)) out.push_back(loc - env->cols);
    return out;
}

inline int manhattan(const SharedEnvironment* env, int a, int b) {
    if (env == nullptr || a < 0 || b < 0) return kInfDistance;
    const int ar = a / env->cols;
    const int ac = a % env->cols;
    const int br = b / env->cols;
    const int bc = b % env->cols;
    return std::abs(ar - br) + std::abs(ac - bc);
}

// Exact reachability predicate for small lock radii. The Manhattan lower bound
// rejects almost every far pickup in O(1); only nearby pairs explore the local
// grid ball. This preserves exact obstacle-aware distance semantics without
// materialising a full-map BFS table for each assigned agent.
inline bool within_grid_distance(const SharedEnvironment* env, int source,
                                 int target, int max_distance) {
    if (max_distance < 0 || !valid_cell(env, source) ||
        !valid_cell(env, target)) {
        return false;
    }
    if (source == target) return true;
    if (manhattan(env, source, target) > max_distance) return false;

    std::vector<int> frontier{source};
    std::vector<int> visited{source};
    for (int depth = 0; depth < max_distance; ++depth) {
        std::vector<int> next_frontier;
        next_frontier.reserve(frontier.size() * 3U);
        for (int location : frontier) {
            for (int next : neighbors(env, location)) {
                if (next == target) return true;
                if (std::find(visited.begin(), visited.end(), next) !=
                    visited.end()) {
                    continue;
                }
                visited.push_back(next);
                next_frontier.push_back(next);
            }
        }
        if (next_frontier.empty()) return false;
        frontier = std::move(next_frontier);
    }
    return false;
}

// ---- DistanceOracle --------------------------------------------------------

class DistanceOracle {
public:
    using ExactTableMap = std::unordered_map<int, std::vector<int>>;

    // Build/reset for a map. `requested_sources` caps the LRU table cache;
    // `preprocess_budget_ms` bounds the landmark build (only for the > 250000
    // approximate regime, which the maze/room eligibility gate never reaches).
    void reset(SharedEnvironment* env,
               std::size_t requested_sources,
               int preprocess_budget_ms) {
        env_ = env;
        frozen_tables_ = nullptr;
        cache_.clear();
        fifo_.clear();
        landmarks_.clear();
        landmark_distances_.clear();

        const std::size_t cells = env_ == nullptr ? 0 : env_->map.size();
        exact_enabled_ = cells > 0 && cells <= 250000;

        const std::size_t memory_budget = 128ULL * 1024ULL * 1024ULL;
        const std::size_t bytes_per_table = std::max<std::size_t>(1, cells * sizeof(int));
        const std::size_t memory_limited = std::max<std::size_t>(1, memory_budget / bytes_per_table);
        max_sources_ = std::max<std::size_t>(1, std::min(requested_sources, memory_limited));

        if (!exact_enabled_ && env_ != nullptr && preprocess_budget_ms > 0) {
            const auto deadline = std::chrono::steady_clock::now() +
                std::chrono::milliseconds(std::max(1, preprocess_budget_ms));
            build_landmarks(deadline);
        }
    }

    int distance(int source, int target) {
        if (!valid_cell(env_, source) || !valid_cell(env_, target)) return kInfDistance;
        if (source == target) return 0;
        if (exact_enabled_) {
            if (const std::vector<int>* table = frozen_table(source)) {
                return (*table)[target];
            }
            const auto& dist = distances_from(source);
            return dist[target];
        }
        return approximate_distance(source, target);
    }

    std::vector<int> shortest_path(int source, int target) {
        std::vector<int> path;
        if (!valid_cell(env_, source) || !valid_cell(env_, target)) return path;
        if (source == target) return {source};

        if (exact_enabled_) {
            const std::vector<int>* frozen = frozen_table(target);
            const std::vector<int>& to_target =
                frozen != nullptr ? *frozen : distances_from(target);
            if (to_target[source] >= kInfDistance) return path;
            int cur = source;
            path.push_back(cur);
            while (cur != target) {
                int best_next = -1;
                int best_dist = to_target[cur];
                for (int nxt : neighbors(env_, cur)) {
                    if (to_target[nxt] < best_dist ||
                        (to_target[nxt] == best_dist && (best_next < 0 || nxt < best_next))) {
                        best_dist = to_target[nxt];
                        best_next = nxt;
                    }
                }
                if (best_next < 0 || best_dist >= to_target[cur]) {
                    path.clear();
                    return path;
                }
                cur = best_next;
                path.push_back(cur);
            }
            return path;
        }

        std::vector<int> parent(env_->map.size(), -1);
        std::queue<int> q;
        parent[source] = source;
        q.push(source);
        std::size_t expanded = 0;
        const std::size_t max_expansions = std::min<std::size_t>(env_->map.size(), 250000);

        while (!q.empty() && expanded++ < max_expansions) {
            const int cur = q.front();
            q.pop();
            if (cur == target) break;
            for (int nxt : neighbors(env_, cur)) {
                if (parent[nxt] != -1) continue;
                parent[nxt] = cur;
                q.push(nxt);
            }
        }

        if (parent[target] == -1) return path;
        for (int cur = target;; cur = parent[cur]) {
            path.push_back(cur);
            if (cur == source) break;
        }
        std::reverse(path.begin(), path.end());
        return path;
    }

    // Compute a full exact BFS distance table FROM `source` WITHOUT touching the
    // LRU cache. Pure and const: it only reads env_ (map/rows/cols) and returns a
    // freshly-allocated vector, so distinct-source calls are safe to run
    // concurrently from many threads (the parallel batch prewarm, Phase A). The
    // batch module OWNS the returned tables (its own goal->table map) so Phase B
    // lookups are lock-free and eviction-free -- it never relies on the mutating
    // LRU distance() path. Unreachable cells hold kInfDistance; an invalid source
    // yields an empty vector (batch_cost then falls back to Manhattan). This is a
    // thin, behaviour-neutral wrapper over the existing private bfs_table (no
    // re-implementation of the BFS).
    std::vector<int> exact_table(int source) const {
        if (!valid_cell(env_, source)) return {};
        return bfs_table(source);
    }

    bool exact_enabled() const { return exact_enabled_; }

    void set_frozen_tables(const ExactTableMap* tables) {
        frozen_tables_ = tables;
    }

private:
    const std::vector<int>* frozen_table(int source) const {
        if (frozen_tables_ == nullptr) return nullptr;
        const auto found = frozen_tables_->find(source);
        return found == frozen_tables_->end() ? nullptr : &found->second;
    }

    std::vector<int> bfs_table(int source) const {
        std::vector<int> dist(env_->map.size(), kInfDistance);
        std::queue<int> q;
        dist[source] = 0;
        q.push(source);

        while (!q.empty()) {
            const int cur = q.front();
            q.pop();
            const int nd = dist[cur] + 1;
            for (int nxt : neighbors(env_, cur)) {
                if (dist[nxt] <= nd) continue;
                dist[nxt] = nd;
                q.push(nxt);
            }
        }
        return dist;
    }

    bool bfs_table_until(int source,
                         std::chrono::steady_clock::time_point deadline,
                         std::vector<int>& dist) const {
        dist.assign(env_->map.size(), kInfDistance);
        std::queue<int> q;
        dist[source] = 0;
        q.push(source);
        std::size_t expanded = 0;

        while (!q.empty()) {
            if ((expanded & 4095U) == 0U &&
                std::chrono::steady_clock::now() >= deadline) {
                dist.clear();
                return false;
            }
            const int cur = q.front();
            q.pop();
            const int nd = dist[cur] + 1;
            for (int nxt : neighbors(env_, cur)) {
                if (dist[nxt] <= nd) continue;
                dist[nxt] = nd;
                q.push(nxt);
            }
            ++expanded;
        }
        return true;
    }

    const std::vector<int>& distances_from(int source) {
        auto found = cache_.find(source);
        if (found != cache_.end()) return found->second;

        if (cache_.size() >= max_sources_ && !fifo_.empty()) {
            cache_.erase(fifo_.front());
            fifo_.pop_front();
        }

        std::vector<int> dist = bfs_table(source);
        fifo_.push_back(source);
        auto inserted = cache_.emplace(source, std::move(dist));
        return inserted.first->second;
    }

    // Landmark preprocessing -- DEAD on every maze/room instance (only reached
    // when cells > 250000). Ported verbatim so the module stays a faithful copy.
    void build_landmarks(std::chrono::steady_clock::time_point deadline) {
        if (env_ == nullptr) return;

        std::vector<int> free_cells;
        free_cells.reserve(env_->map.size());
        for (int loc = 0; loc < static_cast<int>(env_->map.size()); ++loc) {
            if (env_->map[loc] == 0) free_cells.push_back(loc);
        }
        if (free_cells.empty()) return;

        int desired = 8;
        if (env_->map.size() > 500000) desired = 12;
        if (env_->map.size() > 2000000) desired = 16;

        std::vector<int> min_dist(env_->map.size(), kInfDistance);
        int next = free_cells.front();
        for (int k = 0;
             k < desired && std::chrono::steady_clock::now() < deadline;
             ++k) {
            std::vector<int> table;
            if (!bfs_table_until(next, deadline, table)) break;
            landmarks_.push_back(next);
            landmark_distances_.push_back(std::move(table));
            const auto& last = landmark_distances_.back();

            int farthest = -1;
            int farthest_dist = -1;
            for (int loc : free_cells) {
                min_dist[loc] = std::min(min_dist[loc], last[loc]);
                if (min_dist[loc] < kInfDistance && min_dist[loc] > farthest_dist) {
                    farthest_dist = min_dist[loc];
                    farthest = loc;
                }
            }
            if (farthest < 0 || farthest == next) break;
            next = farthest;
        }
    }

    int approximate_distance(int source, int target) const {
        int lower = manhattan(env_, source, target);
        int upper = kInfDistance;
        bool evidence = false;

        for (const auto& table : landmark_distances_) {
            const int ds = table[source];
            const int dt = table[target];
            if (ds >= kInfDistance || dt >= kInfDistance) continue;
            evidence = true;
            lower = std::max(lower, std::abs(ds - dt));
            if (ds <= kInfDistance - dt) upper = std::min(upper, ds + dt);
        }

        if (!evidence) return lower;
        if (upper < kInfDistance) return lower + (upper - lower) / 3;
        return lower;
    }

    SharedEnvironment* env_ = nullptr;
    std::size_t max_sources_ = 1;
    bool exact_enabled_ = true;
    const ExactTableMap* frozen_tables_ = nullptr;
    std::unordered_map<int, std::vector<int>> cache_;
    std::deque<int> fifo_;
    std::vector<int> landmarks_;
    std::vector<std::vector<int>> landmark_distances_;
};

}  // namespace dp_fork::preopen
