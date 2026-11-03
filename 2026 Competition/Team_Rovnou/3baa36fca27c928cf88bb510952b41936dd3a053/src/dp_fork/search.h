
#ifndef DP_FORK_search_hpp
#define DP_FORK_search_hpp

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "Types.h"
#include "utils.h"
#include "Memory.h"
#include "heap.h"
#include "search_node.h"
#include "heuristics.h"
#include "guide_astar_quantum.h"

#include "dp_common.h"

#include <optional>

namespace DPFork{
//a astar minimized the opposide traffic flow with existing traffic flow

// Optional, search-local record of dynamic-flow cells consulted by A*. The
// parallel FW arm uses it after all workers join, so recording needs no locks.
// A cell granularity is conservative for Int4 directed edges: a write to any
// direction at a read cell forces a serial rerun, never a stale commit.
class FlowReadTracker {
public:
    // Records reads at DIRECTED-EDGE granularity (cell,direction). A read of
    // flow[cell].d[dir] only changes when a commit writes that same (cell,dir),
    // so a write to a different direction of the same cell is not a conflict.
    // Cell-granularity was over-conservative and forced ~84% of searches into
    // serial reruns at congestion; edge-granularity keeps them parallel while
    // still never missing a real conflict (Gauss-Seidel byte-equivalence holds).
    //
    // Reset is O(1): a per-thread generation counter invalidates the previous
    // search's marks instead of zeroing a map-sized bitmap (that memset was
    // bandwidth-bound and throttled the workers). `edges` is cells*4; the dedup
    // scratch is thread_local and reused, only the read-edge list is per-result.
    void reset(std::size_t edges) {
        keys_.clear();
        active_size_ = edges;
        scratch_ = &scratch();
        if (scratch_->stamp.size() != edges) {
            scratch_->stamp.assign(edges, 0);
            scratch_->gen = 0;
        }
        if (++scratch_->gen == 0) {  // wrap (never in a real run): reclear
            std::fill(scratch_->stamp.begin(), scratch_->stamp.end(), 0u);
            scratch_->gen = 1;
        }
    }

    void record(int cell, int dir) {
        if (cell < 0) return;
        const std::size_t key =
            static_cast<std::size_t>(cell) * 4u + static_cast<std::size_t>(dir & 3);
        if (key >= active_size_) return;
        std::uint32_t& stamp = scratch_->stamp[key];
        if (stamp == scratch_->gen) return;
        stamp = scratch_->gen;
        keys_.push_back(key);
    }

    bool conflicts_with(const std::vector<unsigned char>& changed) const {
        for (std::size_t key : keys_) {
            if (key < changed.size() && changed[key] != 0) return true;
        }
        return false;
    }

private:
    struct Scratch {
        std::vector<std::uint32_t> stamp;
        std::uint32_t gen = 0;
    };
    static Scratch& scratch() {
        thread_local Scratch s;
        return s;
    }
    std::vector<std::size_t> keys_;  // directed-edge keys: cell*4 + dir
    Scratch* scratch_ = nullptr;
    std::size_t active_size_ = 0;
};

// Sparse additive adjustment to the dynamic (live) flow, keyed by directed edge
// (cell, direction). The parallel FW arm passes one so every worker can share a
// single read-only flow snapshot -- cache-friendly, zero-copy -- while still
// applying the Gauss-Seidel "subtract my own trajectory" delta at read time.
// Empty => no adjustment (at() short-circuits), so the A* hot loop pays nothing
// on the common cell-not-on-own-path read.
class FlowOverlay {
public:
    void clear() { deltas_.clear(); }
    void add(int cell, int dir, int delta) {
        if (delta == 0) return;
        deltas_[key(cell, dir)] += delta;
    }
    int at(int cell, int dir) const {
        if (deltas_.empty()) return 0;
        const auto it = deltas_.find(key(cell, dir));
        return it == deltas_.end() ? 0 : it->second;
    }
    bool empty() const { return deltas_.empty(); }

private:
    static std::int64_t key(int cell, int dir) {
        return (static_cast<std::int64_t>(cell) << 2) |
               static_cast<std::int64_t>(dir & 3);
    }
    std::unordered_map<std::int64_t, int> deltas_;
};

s_node astar(SharedEnvironment* env, std::vector<Int4>& flow,
    HeuristicTable& ht, Traj& traj,
    MemoryPool& mem, int start, int goal, Neighbors* ns,
    const TimePoint* deadline = nullptr,
    const std::vector<Int4>* base_flow = nullptr,
    int agent_id = -1,
    int start_orientation = -1,
    FlowReadTracker* flow_reads = nullptr,
    const guide_astar_quantum::Control* quantum_control = nullptr,
    std::optional<guide_astar_quantum::AttemptReceipt>* attempt_receipt =
        nullptr,
    const FlowOverlay* flow_overlay = nullptr);
}

#endif
