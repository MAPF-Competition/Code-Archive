#pragma once
// F1 --- the canonical 129-op depth-5 pool + OperationTable + candidate order.
//
// THE SINGLE SOURCE OF TRUTH for the op vocabulary. The pool is taken VERBATIM
// from the winning submission (Team_No_Man's_Sky, commit 44950d1b,
// Objects/Environment/operations.cpp:71), vendored at
// tests/epibt_ref_test.cpp:241 as kRefPool129. WWWWW is index 0 (the reserved
// default); FFFFF is index 128 (most forward). Index ORDER is load-bearing: the
// ranking key is dist*50 - opid, so a re-ordered or partially-overlapping pool
// silently changes every tie-break (plan L11). The local, DIVERGENT
// src/dp_fork/macro_ops.h pool (FFFFF first, WWWWW at 128, 64/129 overlap) is
// retired -- macro_ops.h now re-exports THIS pool (plan §4.1).
//
// Modeled on operations_map.cpp:5-54 (per-node op expansion) and
// pibts.cpp:121-186 (the smart_dist ranking key). Framework-free: operates on
// the injected GridView + Heuristic from op5_types.h. Integer-only ordering.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "op5_types.h"

namespace DPFork::Op5 {

constexpr int kNumOps = 129;

namespace detail {

// The canonical pool string, VERBATIM from operations.cpp:71 (== kRefPool129 at
// tests/epibt_ref_test.cpp:241). WWWWW first, FFFFF last. Do NOT reorder.
inline const char* canonical_pool_string() {
    return
        "WWWWW RRWWF RRWFW RWWWF CWWWF RRFWW RRWFF RRFRF RRFCF RWWFW CWWFW "
        "RRFWF WWWWF RWFWW RWWFF CWFWW CWWFF RWFRF RWFCF CWFRF CWFCF RRFFW "
        "WWWFW RFRWF RFCWF RFWWW RWFWF CFRWF CFCWF CFWWW CWFWF RRFFF WWFWW "
        "WWWFF RFRFW RFCFW RFWWF RWFFW CFRFW CFCFW CFWWF CWFFW WWFRF WWFCF "
        "WFRWF WFCWF WFWWW WWFWF RFRFF RFCFF RFWFW RWFFF CFRFF CFCFF CFWFW "
        "CWFFF FRWWF FCWWF FWWWW WFRFW WFCFW WFWWF WWFFW RFFWW RFWFF CFFWW "
        "CFWFF FRWFW FCWFW RFFRF RFFCF CFFRF CFFCF FWWWF WFRFF WFCFF WFWFW "
        "WWFFF RFFWF CFFWF FRFWW FRWFF FCFWW FCWFF FRFRF FRFCF FCFRF FCFCF "
        "FWWFW WFFWW WFWFF RFFFW CFFFW WFFRF WFFCF FRFWF FCFWF FWFWW FWWFF "
        "WFFWF FWFRF FWFCF RFFFF CFFFF FRFFW FCFFW FFRWF FFCWF FFWWW FWFWF "
        "WFFFW FRFFF FCFFF FFRFW FFCFW FFWWF FWFFW WFFFF FFRFF FFCFF FFWFW "
        "FWFFF FFFWW FFWFF FFFRF FFFCF FFFWF FFFFW FFFFF";
}

inline std::array<Op, kNumOps> build_pool() {
    std::array<Op, kNumOps> pool{};
    std::stringstream ss(canonical_pool_string());
    std::string tok;
    int i = 0;
    while (ss >> tok) {
        // The pool string is a fixed constant; a malformed token is a build bug.
        pool[static_cast<std::size_t>(i)] = op_from_string(tok);
        ++i;
    }
    // i must be exactly kNumOps; enforced by the byte-match unit test.
    return pool;
}

// Canonical undirected-edge id for a forward step a<->b (a != b), never 0.
// 0 is reserved for "no edge" (rotate / wait / invalid). int64 avoids overflow
// on large maps (cells^2 can exceed int32).
inline std::int64_t undirected_edge_id(int cells, int a, int b) {
    const int lo = a < b ? a : b;
    const int hi = a < b ? b : a;
    return static_cast<std::int64_t>(lo) * cells + hi + 1;
}

}  // namespace detail

// The canonical 129-op pool. pool()[0] == WWWWW, pool()[128] == FFFFF.
inline const std::array<Op, kNumOps>& pool() {
    static const std::array<Op, kNumOps> ops = detail::build_pool();
    return ops;
}

// Effective depth (operations.cpp:171-193): op length with trailing W stripped,
// clamped to >= 3. Buckets over the pool are 17 / 30 / 82 at depth 3 / 4 / 5.
inline int effective_depth(const Op& op) {
    int d = kOpLen;
    while (d > 0 && op[static_cast<std::size_t>(d - 1)] == W) --d;
    return d < 3 ? 3 : d;
}

// The 5-slot expansion of one op through the oriented action model, from a
// starting node (cell, ori). Models operations_map.cpp:5-30.
//   cells[d] = cell after action d      (vertex reservation currency)
//   oris[d]  = orientation after action d
//   edges[d] = undirected edge id of the step, or 0 (rotate/wait/none)
// A wall or map edge in the path makes the whole op invalid (valid == false;
// the reference marks this all-zero and filters it -- here `valid` is the
// authority because cell 0 is a legitimate cell in the injected grid).
struct Expansion {
    bool valid = false;
    std::array<int, kOpLen> cells{};
    std::array<int, kOpLen> oris{};
    std::array<std::int64_t, kOpLen> edges{};
};

// Expand op `id` at node (cell, ori). Framework-free; O(kOpLen).
inline Expansion expand_op(const GridView& g, int cell, int ori, OpId id) {
    Expansion ex;
    if (id < 0 || id >= kNumOps || !g.is_free(cell)) return ex;  // invalid start
    const Op& op = pool()[static_cast<std::size_t>(id)];
    const int cells = g.cells();
    int cur_cell = cell;
    int cur_ori = ori & 3;
    for (int d = 0; d < kOpLen; ++d) {
        std::int64_t edge = 0;
        switch (op[static_cast<std::size_t>(d)]) {
            case FW: {
                const int nc = forward_cell(g, cur_cell, cur_ori);
                if (nc < 0) return ex;  // wall / off-grid -> whole op invalid
                edge = detail::undirected_edge_id(cells, cur_cell, nc);
                cur_cell = nc;
                break;
            }
            case CR:
                cur_ori = (cur_ori + 1) & 3;
                break;
            case CCR:
                cur_ori = (cur_ori + 3) & 3;
                break;
            case W:
            default:
                break;  // hold; reserves no edge
        }
        ex.cells[static_cast<std::size_t>(d)] = cur_cell;
        ex.oris[static_cast<std::size_t>(d)] = cur_ori;
        ex.edges[static_cast<std::size_t>(d)] = edge;
    }
    ex.valid = true;
    return ex;
}

// Precomputed per-(cell, ori) op expansions -- the OperationTable, modeled on
// operations_map.cpp:33-54. lookup(cell, ori, op) returns the same Expansion as
// expand_op. For big maps this is cells*4*kNumOps entries; F1 uses tiny fixture
// grids and downstream nodes decide the production build strategy.
class OperationTable {
public:
    OperationTable() = default;

    explicit OperationTable(const GridView& g)
        : cells_(g.cells()) {
        entries_.reserve(static_cast<std::size_t>(cells_) * 4u *
                         static_cast<std::size_t>(kNumOps));
        for (int cell = 0; cell < cells_; ++cell)
            for (int ori = 0; ori < 4; ++ori)
                for (OpId id = 0; id < kNumOps; ++id)
                    entries_.push_back(expand_op(g, cell, ori, id));
    }

    Expansion lookup(int cell, int ori, OpId id) const {
        if (cell < 0 || cell >= cells_ || id < 0 || id >= kNumOps) return {};
        const std::size_t idx =
            ((static_cast<std::size_t>(cell) * 4u +
              static_cast<std::size_t>(ori & 3)) *
             static_cast<std::size_t>(kNumOps)) +
            static_cast<std::size_t>(id);
        return entries_[idx];
    }

    int cells() const { return cells_; }

private:
    int cells_ = 0;
    std::vector<Expansion> entries_;
};

// The smart_dist ranking key (pibts.cpp:121-186), ported to the injected
// cell-heuristic. Lower is better; the candidate order sorts ascending.
//
//   dist  = h(robot, end_cell)
//   trailing-W rotation credit: if the op ends stationary (last action W), the
//     wasted tail could instead have pivoted the robot toward a better-facing
//     neighbor. The reference measures the ORIENTED h of the pre-tail node after
//     a CR / CCR (and a 180 for two trailing W); with a cell heuristic (which is
//     orientation-blind) the faithful shadow is the lateral forward neighbor the
//     robot would step to if it faced that way -- so we credit min h over those.
//   target-hit bonus [KEK]: if the path passes the goal cell at depth d,
//     dist = -d (last such d wins, exactly as the reference overwrites).
//   key   = dist*50 - opid  (deeper / higher-index op wins ties).
//
// `ex` must be the valid expansion of `id` at (cell, ori). Integer only.
inline std::int64_t smart_dist(const GridView& g, int robot, int /*cell*/,
                               int /*ori*/, int goal_cell, const Heuristic& h,
                               OpId id, const Expansion& ex) {
    const Op& op = pool()[static_cast<std::size_t>(id)];
    const int end_cell = ex.cells[kOpLen - 1];
    std::int64_t dist = h(robot, end_cell);

    if (op[kOpLen - 1] == W) {
        const int c = ex.cells[kOpLen - 2];  // pre-tail cell (after 4 actions)
        const int o = ex.oris[kOpLen - 2];   // pre-tail heading
        for (int rot : {1, 3}) {             // +1 = CR, +3 = CCR
            const int fc = forward_cell(g, c, (o + rot) & 3);
            if (fc >= 0) dist = std::min<std::int64_t>(dist, h(robot, fc));
        }
        if (op[kOpLen - 2] == W) {           // two trailing waits -> allow 180
            const int fc = forward_cell(g, c, (o + 2) & 3);
            if (fc >= 0) dist = std::min<std::int64_t>(dist, h(robot, fc));
        }
    }

    if (goal_cell >= 0) {
        for (int d = 0; d < kOpLen; ++d) {
            if (ex.cells[static_cast<std::size_t>(d)] == goal_cell)
                dist = -static_cast<std::int64_t>(d);
        }
    }

    return dist * 50 - id;
}

// Candidate ORDER: the valid ops for a robot at (cell, ori), sorted ascending by
// the smart_dist key (best first). Deterministic and integer-only. `goal_cell`
// < 0 means "no target" (no [KEK] bonus). include_wait == false drops op 0
// (WWWWW), matching the reference robot_desires which starts at desired = 1 and
// keeps op 0 as the separate default (pibts.cpp:864-888).
inline std::vector<OpId> candidate_order(const GridView& g, int robot, int cell,
                                         int ori, int goal_cell,
                                         const Heuristic& h,
                                         bool include_wait = true) {
    std::vector<std::pair<std::int64_t, OpId>> keyed;
    keyed.reserve(kNumOps);
    for (OpId id = include_wait ? 0 : 1; id < kNumOps; ++id) {
        const Expansion ex = expand_op(g, cell, ori, id);
        if (!ex.valid) continue;
        keyed.emplace_back(smart_dist(g, robot, cell, ori, goal_cell, h, id, ex),
                           id);
    }
    // Ascending by (key, opid): ties in the key (dist differs by 1, opid by 50)
    // break to the smaller opid -- exactly the reference std::sort on
    // pair<priority, desired> (pibts.cpp:881).
    std::sort(keyed.begin(), keyed.end());
    std::vector<OpId> out;
    out.reserve(keyed.size());
    for (const auto& kv : keyed) out.push_back(kv.second);
    return out;
}

}  // namespace DPFork::Op5
