#pragma once
// atlas::OrientedTopology -- an immutable transition graph over the
// 4 * free_cells oriented states (cell, orientation) of a map. Built once, in
// preprocessing, from a validated MapView; it contains NO robots, tasks,
// congestion, delays, or planner generations (PLANNER_FOUNDATION section 4).
// Memory is O(free_cells), never O(free_cells * goals).
//
// A state is packed as `(free_index << 2) | orientation`, so the low two bits
// are the orientation (east=0, south=1, west=2, north=3) and the high bits are
// the dense free-cell index. build() rejects a map whose 4*free_cells does not
// fit the int state-id width.
//
// It stores compact successor descriptors rather than heap objects:
//   * the two turn edges (CR->turn_cw, CCR->turn_ccw) are pure functions of the
//     packed id and need no storage;
//   * the single forward edge (or kInvalidState) is stored per state, computed
//     from forward_legal + forward_delta AND the destination cell being free;
//   * a dense free-index <-> map-cell mapping;
//   * reverse predecessors (CSR) for exact reverse search;
//   * a connected-component id per free cell so unreachable goals are detectable.
//
// The class body stays a compact value/interface: the declaration of build()
// lives in the class, and its (non-trivial) construction is defined once as an
// out-of-class `inline` at the bottom of this header.
//
// Why the construction is header-inline rather than in oriented_topology.cpp:
// the atlas framework-free unit suite compiles each test as a SINGLE translation
// unit and links no library object (atlas/Makefile `unit` rule), so an
// out-of-line build() in a separate .cpp would leave oriented_topology_test with
// an undefined symbol and break `make -C atlas unit`. Defining build() inline
// keeps it visible to that single-TU test while remaining ODR-safe if the unit
// rule is later taught to also link atlas/**/*.cpp (an inline definition may
// appear in every TU that includes this header). See oriented_topology.cpp and
// the M1 open-risk note for the durable Makefile-side fix.
#include <climits>
#include <stdexcept>
#include <vector>

#include "core/orientation.h"  // turn_cw, turn_ccw, kOrientationCount, forward_*
#include "map/map_view.h"

namespace atlas {

class OrientedTopology {
public:
    // Sentinel for an absent edge / non-free cell. Both are -1; kept as named
    // constants so call sites read as "no forward edge" / "no free index".
    static constexpr int kInvalidState = -1;
    static constexpr int kInvalidIndex = -1;

    // Build once from a validated map. O(free_cells) memory. Throws
    // std::invalid_argument if 4*free_cells overflows the int state-id width.
    static OrientedTopology build(const MapView& view);

    // ---- sizes --------------------------------------------------------------
    int rows() const { return rows_; }
    int cols() const { return cols_; }
    int free_cell_count() const { return free_cell_count_; }
    int state_count() const { return free_cell_count_ * kOrientationCount; }
    int forward_edge_count() const { return forward_edge_count_; }
    int component_count() const { return component_count_; }

    // ---- free-index <-> map-cell -------------------------------------------
    // map[cell] != 1. False for an out-of-range or wall cell.
    bool is_free(int cell) const {
        return in_cell_range(cell) && free_of_cell_[cell] != kInvalidIndex;
    }
    // Dense free index for a map cell, or kInvalidIndex when the cell is a wall
    // or out of range.
    int free_index_of(int cell) const {
        return in_cell_range(cell) ? free_of_cell_[cell] : kInvalidIndex;
    }
    // Map cell for a dense free index, or kInvalidIndex when out of range.
    int cell_of_free(int free_index) const {
        return in_free_range(free_index) ? cell_of_free_[free_index] : kInvalidIndex;
    }

    // ---- state packing ------------------------------------------------------
    int state_id(int free_index, int orientation) const {
        return (free_index << 2) | orientation;
    }
    int state_free_index(int state) const { return state >> 2; }
    int state_orientation(int state) const { return state & 3; }
    int state_cell(int state) const { return cell_of_free(state_free_index(state)); }
    // Pack from (cell, orientation), or kInvalidState when the cell is not free.
    int state_of_cell(int cell, int orientation) const {
        const int fi = free_index_of(cell);
        return fi == kInvalidIndex ? kInvalidState : ((fi << 2) | orientation);
    }

    // ---- forward successors (packed state ids) ------------------------------
    // CR / CCR are always present: rotate in place onto turn_cw / turn_ccw.
    int cr_successor(int state) const {
        return in_state_range(state) ? ((state & ~0x3) | turn_cw(state & 0x3))
                                      : kInvalidState;
    }
    int ccr_successor(int state) const {
        return in_state_range(state) ? ((state & ~0x3) | turn_ccw(state & 0x3))
                                      : kInvalidState;
    }
    // The single forward edge, or kInvalidState when the move is a row wrap, off
    // the grid, or into a wall.
    int forward_successor(int state) const {
        return in_state_range(state) ? forward_[state] : kInvalidState;
    }

    // ---- reverse predecessors: exact inverse of the three edges above -------
    // Contiguous slice [begin, end) of predecessor state ids for `state`. Each
    // predecessor p satisfies exactly one of cr/ccr/forward_successor(p) == state.
    // Pointers are valid for this object's lifetime.
    struct PredRange {
        const int* begin;
        const int* end;
        int size() const { return static_cast<int>(end - begin); }
    };
    PredRange predecessors(int state) const {
        if (!in_state_range(state)) {
            return PredRange{nullptr, nullptr};
        }
        const int* base = pred_state_.data();
        return PredRange{base + pred_offset_[state], base + pred_offset_[state + 1]};
    }

    // ---- connected components (undirected 4-adjacency over free cells) ------
    int component_of_free(int free_index) const {
        return in_free_range(free_index) ? component_[free_index] : kInvalidIndex;
    }
    int component_of_cell(int cell) const {
        const int fi = free_index_of(cell);
        return fi == kInvalidIndex ? kInvalidIndex : component_[fi];
    }

private:
    OrientedTopology() = default;

    bool in_cell_range(int cell) const {
        return cell >= 0 && cell < static_cast<int>(free_of_cell_.size());
    }
    bool in_free_range(int fi) const { return fi >= 0 && fi < free_cell_count_; }
    bool in_state_range(int s) const { return s >= 0 && s < state_count(); }

    int rows_ = 0;
    int cols_ = 0;
    int free_cell_count_ = 0;
    int forward_edge_count_ = 0;
    int component_count_ = 0;

    std::vector<int> cell_of_free_;  // [free_cell_count_]   free index -> map cell
    std::vector<int> free_of_cell_;  // [rows*cols]          map cell -> free index / -1
    std::vector<int> forward_;       // [state_count]        forward succ / kInvalidState
    std::vector<int> component_;     // [free_cell_count_]   free index -> component id
    std::vector<int> pred_offset_;   // [state_count + 1]    reverse CSR row offsets
    std::vector<int> pred_state_;    // [total pred edges]   reverse CSR predecessor ids
};

// ---- construction ---------------------------------------------------------
// Everything here is O(free_cells): a dense free-index mapping, one stored
// forward edge per oriented state, connected components over the undirected
// free-cell adjacency, and a reverse-CSR of predecessors. Turn edges are pure
// functions of the packed id (see cr_successor/ccr_successor) and are not
// stored, but they ARE included in the reverse index so predecessors() is the
// exact inverse of the full CR/CCR/FW successor relation.
//
// The forward edge for state (cell, orientation) exists only when the move is
// both legal (forward_legal: on-grid and not a row wrap) AND lands on a free
// cell -- this is the single place row-wrap and wall rejection are decided, and
// it reuses core/orientation.h so the fleet cannot disagree about "forward".
inline OrientedTopology OrientedTopology::build(const MapView& view) {
    OrientedTopology t;
    t.rows_ = view.rows();
    t.cols_ = view.cols();

    // MapView already validated rows*cols == map.size() in 64-bit. Re-derive the
    // cell count and guard that it (and later 4*free_cells) fits int indexing.
    const long long cells_ll = view.cell_count();
    if (cells_ll > static_cast<long long>(INT_MAX)) {
        throw std::invalid_argument("OrientedTopology: cell count overflows int index");
    }
    const int cells = static_cast<int>(cells_ll);
    const std::vector<int>& map = view.map();

    // --- dense free-index mapping (ascending cell order) ---------------------
    t.free_of_cell_.assign(cells, kInvalidIndex);
    t.cell_of_free_.clear();
    for (int cell = 0; cell < cells; ++cell) {
        if (map[cell] != 1) {  // != 1 is FREE (src/Grid.cpp convention)
            t.free_of_cell_[cell] = static_cast<int>(t.cell_of_free_.size());
            t.cell_of_free_.push_back(cell);
        }
    }
    t.free_cell_count_ = static_cast<int>(t.cell_of_free_.size());

    // Packed state id = (free_index << 2) | orientation. Reject a map whose
    // 4*free_cells does not fit the int state-id width.
    if (t.free_cell_count_ > (INT_MAX >> 2)) {
        throw std::invalid_argument(
            "OrientedTopology: 4*free_cells overflows the int state-id width");
    }
    const int state_count = t.free_cell_count_ * kOrientationCount;

    // --- forward edges -------------------------------------------------------
    t.forward_.assign(state_count, kInvalidState);
    t.forward_edge_count_ = 0;
    for (int fi = 0; fi < t.free_cell_count_; ++fi) {
        const int loc = t.cell_of_free_[fi];
        for (int o = 0; o < kOrientationCount; ++o) {
            const int s = (fi << 2) | o;
            if (!forward_legal(loc, o, t.rows_, t.cols_)) continue;  // off-grid / row wrap
            const int nb = loc + forward_delta(o, t.cols_);
            const int nfi = t.free_of_cell_[nb];
            if (nfi == kInvalidIndex) continue;  // destination is a wall
            t.forward_[s] = (nfi << 2) | o;       // forward keeps orientation
            ++t.forward_edge_count_;
        }
    }

    // --- connected components (undirected 4-adjacency over free cells) -------
    // Adjacency is symmetric: if `loc` can step to `nb`, then `nb` can step back,
    // so a DFS from any member labels the whole component. Ids are assigned in
    // ascending free-index order for determinism.
    t.component_.assign(t.free_cell_count_, kInvalidIndex);
    t.component_count_ = 0;
    std::vector<int> stack;
    for (int start = 0; start < t.free_cell_count_; ++start) {
        if (t.component_[start] != kInvalidIndex) continue;
        const int comp = t.component_count_++;
        stack.clear();
        stack.push_back(start);
        t.component_[start] = comp;
        while (!stack.empty()) {
            const int fi = stack.back();
            stack.pop_back();
            const int loc = t.cell_of_free_[fi];
            for (int o = 0; o < kOrientationCount; ++o) {
                if (!forward_legal(loc, o, t.rows_, t.cols_)) continue;
                const int nb = loc + forward_delta(o, t.cols_);
                const int nfi = t.free_of_cell_[nb];
                if (nfi == kInvalidIndex) continue;
                if (t.component_[nfi] != kInvalidIndex) continue;
                t.component_[nfi] = comp;
                stack.push_back(nfi);
            }
        }
    }

    // --- reverse CSR: predecessors of every state ---------------------------
    // Every state contributes its CR and CCR targets (always present) and its
    // forward target (when present). Count per target, prefix-sum into offsets,
    // then fill with a per-row cursor.
    t.pred_offset_.assign(state_count + 1, 0);
    for (int s = 0; s < state_count; ++s) {
        const int base = s & ~0x3;
        const int o = s & 0x3;
        ++t.pred_offset_[(base | turn_cw(o)) + 1];
        ++t.pred_offset_[(base | turn_ccw(o)) + 1];
        if (t.forward_[s] != kInvalidState) ++t.pred_offset_[t.forward_[s] + 1];
    }
    for (int i = 0; i < state_count; ++i) {
        t.pred_offset_[i + 1] += t.pred_offset_[i];
    }
    t.pred_state_.assign(t.pred_offset_[state_count], 0);
    std::vector<int> cursor(t.pred_offset_.begin(), t.pred_offset_.begin() + state_count);
    for (int s = 0; s < state_count; ++s) {
        const int base = s & ~0x3;
        const int o = s & 0x3;
        t.pred_state_[cursor[base | turn_cw(o)]++] = s;
        t.pred_state_[cursor[base | turn_ccw(o)]++] = s;
        if (t.forward_[s] != kInvalidState) t.pred_state_[cursor[t.forward_[s]]++] = s;
    }

    return t;
}

}  // namespace atlas
