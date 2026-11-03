#pragma once
// ============================================================================
// src/dp_fork/preopen_topology.h -- corridor + region topology for the pre-open
// errand rematch mechanism (docs/PREOPEN_REMATCH_SPEC.md, A1 core).
//
// Faithful port of TaskScheduler::{CorridorInfo, CorridorTopology}
// (ref TaskScheduler.cpp:293-486), lifted into namespace dp_fork::preopen as a
// standalone, header-only module. build() decomposes the free space into:
//   * CORRIDORS -- maximal degree-2 chains between two junction endpoints (and
//     degree-2 loops). A corridor is a BOTTLENECK when it is a non-loop chain of
//     at least `min_bottleneck_cells` cells (maze=3, room=1 -- room's doors are
//     1-cell wide, so 3 would leave every door undetected and the head-on
//     externality inert; that per-signature choice is the whole point of the
//     configurable threshold).
//   * REGIONS -- connected components of the NON-bottleneck free space, used by
//     the destination-load externality term.
//
// movement_sign gives a directed +1/-1 traversal sign along a corridor so the
// congestion price can charge the DIRECTIONAL head-on term (7.0 * opposite).
//
// Depends on preopen_distance_oracle.h purely for the shared grid helpers
// (valid_cell / neighbors); it does NOT use the oracle's distances. cell_degree
// lives here because the topology is its only consumer.
//
// Determinism: pure integer graph walks over a fixed cell ordering; no RNG.
// ============================================================================

#include "preopen_distance_oracle.h"

#include <algorithm>
#include <cstddef>
#include <queue>
#include <vector>

namespace dp_fork::preopen {

// Precomputed free-neighbour degree of every cell (blocked cells -> 0).
inline std::vector<int> cell_degree(const SharedEnvironment* env) {
    std::vector<int> degree(env ? env->map.size() : 0, 0);
    if (env == nullptr) return degree;
    for (int loc = 0; loc < static_cast<int>(env->map.size()); ++loc) {
        if (env->map[loc] == 0) degree[loc] = static_cast<int>(neighbors(env, loc).size());
    }
    return degree;
}

struct CorridorInfo {
    int id = -1;
    std::vector<int> cells;
    int endpoint_a = -1;
    int endpoint_b = -1;
    bool loop = false;
};

class CorridorTopology {
public:
    void build(SharedEnvironment* env, int min_bottleneck_cells) {
        env_ = env;
        min_bottleneck_cells_ = std::max(1, min_bottleneck_cells);
        degree_ = cell_degree(env_);
        const std::size_t n = env_ == nullptr ? 0 : env_->map.size();
        corridor_id_.assign(n, -1);
        corridor_pos_.assign(n, -1);
        corridors_.clear();
        region_id_.assign(n, -1);
        if (env_ == nullptr) return;

        for (int node = 0; node < static_cast<int>(n); ++node) {
            if (!valid_cell(env_, node) || degree_[node] == 2) continue;
            for (int first : neighbors(env_, node)) {
                if (degree_[first] != 2 || corridor_id_[first] >= 0) continue;

                CorridorInfo info;
                info.id = static_cast<int>(corridors_.size());
                info.endpoint_a = node;
                int prev = node;
                int cur = first;

                while (true) {
                    corridor_id_[cur] = info.id;
                    corridor_pos_[cur] = static_cast<int>(info.cells.size());
                    info.cells.push_back(cur);

                    const auto nbrs = neighbors(env_, cur);
                    int next = -1;
                    for (int v : nbrs) {
                        if (v != prev) {
                            next = v;
                            break;
                        }
                    }

                    if (next < 0) {
                        info.endpoint_b = cur;
                        break;
                    }
                    if (degree_[next] != 2) {
                        info.endpoint_b = next;
                        break;
                    }
                    if (corridor_id_[next] >= 0) {
                        info.endpoint_b = next;
                        break;
                    }

                    prev = cur;
                    cur = next;
                }
                corridors_.push_back(std::move(info));
            }
        }

        for (int start = 0; start < static_cast<int>(n); ++start) {
            if (!valid_cell(env_, start) ||
                degree_[start] != 2 ||
                corridor_id_[start] >= 0) {
                continue;
            }

            CorridorInfo info;
            info.id = static_cast<int>(corridors_.size());
            info.loop = true;
            int prev = -1;
            int cur = start;

            while (cur >= 0 && corridor_id_[cur] < 0) {
                corridor_id_[cur] = info.id;
                corridor_pos_[cur] = static_cast<int>(info.cells.size());
                info.cells.push_back(cur);

                int next = -1;
                for (int v : neighbors(env_, cur)) {
                    if (v != prev) {
                        next = v;
                        break;
                    }
                }
                prev = cur;
                cur = next;
                if (cur == start) break;
            }
            corridors_.push_back(std::move(info));
        }

        build_regions();
    }

    const std::vector<CorridorInfo>& corridors() const { return corridors_; }

    const std::vector<int>& region_ids() const { return region_id_; }

    int corridor_of(int loc) const {
        return loc >= 0 && loc < static_cast<int>(corridor_id_.size())
            ? corridor_id_[loc]
            : -1;
    }

    int region_of(int loc) const {
        return loc >= 0 && loc < static_cast<int>(region_id_.size())
            ? region_id_[loc]
            : -1;
    }

    bool is_bottleneck(int cid) const {
        return cid >= 0 &&
               cid < static_cast<int>(corridors_.size()) &&
               !corridors_[cid].loop &&
               static_cast<int>(corridors_[cid].cells.size()) >= min_bottleneck_cells_;
    }

    int corridor_length(int cid) const {
        if (cid < 0 || cid >= static_cast<int>(corridors_.size())) return 0;
        return static_cast<int>(corridors_[cid].cells.size());
    }

    int corridor_for_transition(int from, int to) const {
        const int a = corridor_of(from);
        const int b = corridor_of(to);
        if (a >= 0 && a == b) return a;
        if (b >= 0) return b;
        if (a >= 0) return a;
        return -1;
    }

    int movement_sign(int from, int to, int cid) const {
        if (cid < 0 || cid >= static_cast<int>(corridors_.size())) return 0;
        const CorridorInfo& c = corridors_[cid];

        const int pf = from >= 0 &&
                       from < static_cast<int>(corridor_pos_.size()) &&
                       corridor_id_[from] == cid
            ? corridor_pos_[from]
            : -1;
        const int pt = to >= 0 &&
                       to < static_cast<int>(corridor_pos_.size()) &&
                       corridor_id_[to] == cid
            ? corridor_pos_[to]
            : -1;

        if (pf >= 0 && pt >= 0) return pt > pf ? +1 : -1;
        if (from == c.endpoint_a && pt >= 0) return +1;
        if (from == c.endpoint_b && pt >= 0) return -1;
        if (to == c.endpoint_b && pf >= 0) return +1;
        if (to == c.endpoint_a && pf >= 0) return -1;
        return 0;
    }

private:
    void build_regions() {
        if (env_ == nullptr) return;

        int next_region = 0;
        std::queue<int> q;
        for (int start = 0; start < static_cast<int>(env_->map.size()); ++start) {
            if (!valid_cell(env_, start) || region_id_[start] >= 0) continue;
            const int cid = corridor_of(start);
            if (is_bottleneck(cid)) continue;

            region_id_[start] = next_region;
            q.push(start);
            while (!q.empty()) {
                const int cur = q.front();
                q.pop();
                for (int nxt : neighbors(env_, cur)) {
                    if (region_id_[nxt] >= 0) continue;
                    const int ncid = corridor_of(nxt);
                    if (is_bottleneck(ncid)) continue;
                    region_id_[nxt] = next_region;
                    q.push(nxt);
                }
            }
            ++next_region;
        }
    }

    SharedEnvironment* env_ = nullptr;
    int min_bottleneck_cells_ = 3;
    std::vector<int> degree_;
    std::vector<int> corridor_id_;
    std::vector<int> corridor_pos_;
    std::vector<CorridorInfo> corridors_;
    std::vector<int> region_id_;
};

}  // namespace dp_fork::preopen
