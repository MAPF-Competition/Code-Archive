#pragma once
// F2 --- the ONE reservation authority for the OP5 five-slot engine.
//
// THE ORDER (owner): every committed action heads a 5-slot operation whose whole
// 5-slot outcome was scored and survived JOINT selection. Joint selection needs a
// single, authoritative answer to "does this op's 5-slot footprint collide with
// what other robots have already claimed?" -- this table is that authority. There
// is exactly ONE of these; F3 (greedy joint assignment) and F4 (SA) both route
// every claim through it.
//
// WHAT IT MODELS. A (time, cell) VERTEX reservation plus an UNDIRECTED-EDGE
// reservation over the five depth layers (slots 0..4), epoch-stamped for O(1)
// reset. Semantics are modeled on the reference (pibts.hpp:17-24 used_pos /
// used_edge, pibts.cpp:197-243 add_path / remove_path, get_used /
// get_multi_used) and the epoch-stamp O(1)-reset trick of epibt_core.h:686-739 --
// but this is written FRESH and does NOT include epibt_core.h (the KILLED form).
//
//   * VERTEX: used_pos[slot][cell] = robot. Two robots on the same cell at the
//     same slot collide -- ORIENTATION IS NEVER A KEY, so two robots rotating in
//     the same cell at the same slot is a vertex collision, exactly as the
//     reference reserves by position only.
//   * EDGE: used_edge[slot][edge] = robot, keyed by the undirected edge id of a
//     FW move (op5_pool.h Expansion::edges[d]; 0 == rotate/wait/none). Because
//     the id is undirected, two opposing FW moves across the same edge at the
//     same slot map to the same (slot, edge) key -- that is the swap collision.
//     Same-direction following is caught by the vertex table, not here.
//
// EPOCH STAMPING (O(1) reset). Each cell/edge slot carries a uint32 stamp; a
// stored owner is live iff stamp == epoch_. clear() just bumps epoch_, logically
// wiping the whole table in O(1) (the per-round reset run every planning window).
// reset(GridView) is the O(cells) rebind done once per map. A uint32 epoch wrap
// (~4e9 clears, never reached in an episode) re-baselines the stamps.
//
// FRAMEWORK-FREE. Operates on the injected GridView + canonical Expansion from
// op5_pool.h -- no SharedEnvironment, no boost -- so the unit test (and the F3
// corridor probe) runs on a tiny fixture grid. Determinism (plan L11): the table
// holds no RNG and no float; the only lookups are point queries, and the
// unordered_map is never iterated for an ordering decision.
//
// INCREMENTAL-SCORE SEAM. add_op / remove_op take an optional ScoreHook invoked
// exactly once (+1 on add, -1 on remove). The caller closes over its running
// scalar and its smart_dist cache, so the assignment/SA maintains an incremental
// objective without a full rescan (reference update_score, pibts.cpp:192-195).
// The table itself stays score-agnostic.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <vector>

#include "op5_types.h"
#include "op5_pool.h"

namespace DPFork::Op5 {

class Reservation {
public:
    // Owner sentinels (reference get_used: -1 == none, -2 == multi).
    static constexpr int kNone = -1;   // free / no owner
    static constexpr int kMulti = -2;  // >= 2 distinct blockers (give-up sentinel)

    // The starting pose an op expands from: position + heading. Reservation keys
    // are cells only; `ori` is used solely to expand the op into its cell path.
    struct Node {
        int cell = 0;
        int ori = 0;
    };

    // Incremental-score seam. Invoked once per add_op(+1) / remove_op(-1). The
    // caller owns the running scalar; the table passes only (robot, opid, sign).
    using ScoreHook = std::function<void(int robot, OpId opid, int sign)>;

    Reservation() = default;
    explicit Reservation(const GridView& g) { reset(g); }

    // O(cells): (re)bind the grid and hard-clear. Done once per map.
    void reset(const GridView& g) {
        g_ = g;
        ncells_ = g.cells();
        const std::size_t n =
            static_cast<std::size_t>(kOpLen) * static_cast<std::size_t>(ncells_);
        vowner_.assign(n, kNone);
        vstamp_.assign(n, 0u);
        edges_.clear();
        epoch_ = 1;
    }

    // O(1): logically wipe every reservation (per-round reset). Epoch bump.
    void clear() { bump_epoch_(); }

    // Reserve op `opid`'s 5-slot cell path (vertex per slot) and its edge path
    // (undirected edge per FW move; rotations/waits reserve no edge).
    // Precondition: the caller has checked !collides (the greedy does). An
    // invalid op (wall/off-grid) is a no-op.
    void add_op(int robot, Node node, OpId opid, const ScoreHook& on_score = {}) {
        const Expansion ex = expand_(node, opid);
        if (!ex.valid) return;
        for (int d = 0; d < kOpLen; ++d) {
            const std::size_t vi = vindex_(d, ex.cells[static_cast<std::size_t>(d)]);
            vstamp_[vi] = epoch_;
            vowner_[vi] = robot;
            const std::int64_t e = ex.edges[static_cast<std::size_t>(d)];
            if (e != 0) {
                EdgeSlots& es = edges_[e];
                es.stamp[static_cast<std::size_t>(d)] = epoch_;
                es.owner[static_cast<std::size_t>(d)] = robot;
            }
        }
        if (on_score) on_score(robot, opid, +1);
    }

    // The exact inverse of add_op: add then remove leaves the table byte-
    // identical (observably). Clears only the slots this robot owns (never steals
    // a foreign owner), so a misordered remove cannot corrupt another robot.
    void remove_op(int robot, Node node, OpId opid, const ScoreHook& on_score = {}) {
        const Expansion ex = expand_(node, opid);
        if (!ex.valid) return;
        for (int d = 0; d < kOpLen; ++d) {
            const std::size_t vi = vindex_(d, ex.cells[static_cast<std::size_t>(d)]);
            if (vstamp_[vi] == epoch_ && vowner_[vi] == robot) vowner_[vi] = kNone;
            const std::int64_t e = ex.edges[static_cast<std::size_t>(d)];
            if (e != 0) {
                auto it = edges_.find(e);
                if (it != edges_.end()) {
                    EdgeSlots& es = it->second;
                    const std::size_t sd = static_cast<std::size_t>(d);
                    if (es.stamp[sd] == epoch_ && es.owner[sd] == robot)
                        es.owner[sd] = kNone;
                }
            }
        }
        if (on_score) on_score(robot, opid, -1);
    }

    // True iff any slot-cell is owned by ANOTHER robot (vertex) or any FW edge is
    // owned by another robot at that slot (swap). A robot never collides with its
    // own live reservation. An invalid op reads as blocked (cannot be placed).
    bool collides(int robot, Node node, OpId opid) const {
        const Expansion ex = expand_(node, opid);
        if (!ex.valid) return true;
        for (int d = 0; d < kOpLen; ++d) {
            const int v = owner_at(d, ex.cells[static_cast<std::size_t>(d)]);
            if (v != kNone && v != robot) return true;
            const std::int64_t e = ex.edges[static_cast<std::size_t>(d)];
            if (e != 0) {
                const int eo = edge_owner_at(d, e);
                if (eo != kNone && eo != robot) return true;
            }
        }
        return false;
    }

    // The single-blocker query the assignment node needs (reference get_used):
    // kNone if free, the one owner id if exactly one robot blocks any slot, or
    // kMulti if two or more distinct robots do. An invalid op returns kMulti
    // (unplaceable -- no single displacement can free it).
    int blocker(int robot, Node node, OpId opid) const {
        const Expansion ex = expand_(node, opid);
        if (!ex.valid) return kMulti;
        int first = kNone;
        auto note = [&first](int who) -> bool {  // returns true if kMulti reached
            if (first == kNone)
                first = who;
            else if (who != first)
                return true;
            return false;
        };
        for (int d = 0; d < kOpLen; ++d) {
            const int v = owner_at(d, ex.cells[static_cast<std::size_t>(d)]);
            if (v != kNone && v != robot && note(v)) return kMulti;
            const std::int64_t e = ex.edges[static_cast<std::size_t>(d)];
            if (e != 0) {
                const int eo = edge_owner_at(d, e);
                if (eo != kNone && eo != robot && note(eo)) return kMulti;
            }
        }
        return first;
    }

    // Point query: live owner of `cell` at `slot`, or kNone. Bounds-safe.
    int owner_at(int slot, int cell) const {
        if (slot < 0 || slot >= kOpLen || cell < 0 || cell >= ncells_) return kNone;
        const std::size_t i = vindex_(slot, cell);
        return vstamp_[i] == epoch_ ? vowner_[i] : kNone;
    }

    // Point query: live owner of undirected `edge` at `slot`, or kNone. edge 0
    // (rotate/wait/none) is never owned.
    int edge_owner_at(int slot, std::int64_t edge) const {
        if (slot < 0 || slot >= kOpLen || edge == 0) return kNone;
        const auto it = edges_.find(edge);
        if (it == edges_.end()) return kNone;
        const std::size_t s = static_cast<std::size_t>(slot);
        return it->second.stamp[s] == epoch_ ? it->second.owner[s] : kNone;
    }

    // Introspection (test/debug; O(cells)/O(edges), NOT for hot loops): count of
    // live vertex reservations and live edge reservations under the current epoch.
    std::size_t live_vertex_count() const {
        std::size_t c = 0;
        for (std::size_t i = 0; i < vstamp_.size(); ++i)
            if (vstamp_[i] == epoch_ && vowner_[i] != kNone) ++c;
        return c;
    }
    std::size_t live_edge_count() const {
        std::size_t c = 0;
        for (const auto& kv : edges_)
            for (std::size_t d = 0; d < static_cast<std::size_t>(kOpLen); ++d)
                if (kv.second.stamp[d] == epoch_ && kv.second.owner[d] != kNone) ++c;
        return c;
    }

    const GridView& grid() const { return g_; }
    int cells() const { return ncells_; }

private:
    // Per-edge owner+stamp across the five slots. owner is read only when the
    // matching stamp equals epoch_, so the value-initialized (owner 0) default is
    // never mistaken for robot 0.
    struct EdgeSlots {
        std::array<int, kOpLen> owner{};
        std::array<std::uint32_t, kOpLen> stamp{};
    };

    Expansion expand_(Node n, OpId opid) const {
        return expand_op(g_, n.cell, n.ori, opid);
    }
    std::size_t vindex_(int slot, int cell) const {
        return static_cast<std::size_t>(slot) * static_cast<std::size_t>(ncells_) +
               static_cast<std::size_t>(cell);
    }
    void bump_epoch_() {
        ++epoch_;
        if (epoch_ == 0u) {  // wrap: re-baseline stamps (all live state was cleared)
            std::fill(vstamp_.begin(), vstamp_.end(), 0u);
            edges_.clear();
            epoch_ = 1u;
        }
    }

    GridView g_{};
    int ncells_ = 0;
    std::uint32_t epoch_ = 1u;
    std::vector<int> vowner_;             // slot*ncells + cell -> owner
    std::vector<std::uint32_t> vstamp_;   // parallel epoch stamp
    std::unordered_map<std::int64_t, EdgeSlots> edges_;  // undirected edge id -> slots
};

}  // namespace DPFork::Op5
