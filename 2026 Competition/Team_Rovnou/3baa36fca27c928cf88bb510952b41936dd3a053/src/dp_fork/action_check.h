#pragma once

// action_check.h -- single source of truth for the per-tick vertex/edge/swap
// safety check shared by the L6 bench (tools/bench_exec.cpp) and the executor
// bypass (src/dp_fork/default_executor.cpp).
//
// WHY THIS EXISTS (the 2026-06-11 production incident):
//   Submission 34e1bff shipped the I1 frozen-head TPG bypass (LORR_DELAY_AWARE
//   ON) ship-checked only on random/maxCounter=3. It emitted [Invalid Actions]
//   on ALL 11 eval instances (numPlannerErrors blew up; total tasks collapsed
//   25,255 vs 68,900). Root cause: the bypass MUTATES the TPG visiting order
//   (erase own ghost, push_front), and that order mutation can let TWO agents
//   target the SAME cell THIS tick, or move into a cell another agent is
//   leaving in a way that violates a swap constraint. The TPG's invariant --
//   "a jointly-conflict-free planner plan means the queue front of any cell is
//   the unique legal next occupant" -- is exactly what the order mutation
//   breaks. The framework ActionModel then FORCES the loser to WAIT and pushes
//   one error per occurrence (src/ActionModel.cpp:780). At eval agent counts
//   that is thousands of errors per instance == the incident signature.
//
//   The fix: NEVER trust the mutated TPG order to be conflict-free. Instead,
//   gate every bypass-induced GO through an EXPLICIT vertex+edge+swap check
//   against everyone else's ALREADY-COMMITTED commands this tick. A GO is
//   emitted only if it is PROVABLY safe given what every other agent is doing
//   this tick -- the clairvoyant-safe rule the L6 bench measured. If it would
//   create any conflict, fall back to STOP (the safe default). This makes the
//   bypass safe by CONSTRUCTION, independent of the TPG order, so it cannot
//   reproduce the incident on the untested maxCounter 3-10 x minComm space.
//
// THE MODEL (matches src/ActionModel.cpp's grid MAPF_T conflict rules):
//   Each agent this tick either STAYS (target == current cell) or MOVES to an
//   adjacent cell (target != current). A committed move set is conflict-free
//   iff:
//     (V) VERTEX: no two agents end on the same cell. A mover's target must be
//         free of any other mover's target AND free of any STAYER's cell.
//     (E) EDGE/SWAP: no two agents exchange cells (A: u->v while B: v->u).
//   (Rotations and waits never change the cell, so they are always vertex/edge
//   safe and need no check -- they are not passed to this module.)
//
// Pure logic, header-only, no framework / STL-heavy deps (only <vector>), so
// BOTH the standalone bench (g++ -std=c++17, no framework) and the executor TU
// compile it unchanged. Unit tested by tests/action_check_test.cpp.

#include <vector>

namespace DPFork {
namespace ActionCheck {

// Incremental, allocation-free reservation board for ONE tick. The executor
// commits agent commands one at a time (mcp() is called per agent in id
// order); before granting a bypass GO it asks would_move_conflict() whether
// the move collides with anything committed SO FAR this tick, then -- iff it
// commits the GO -- records it with commit_move(). Stayers (agents that STOP
// or rotate/wait in place) are recorded with commit_stay() so a later mover's
// vertex check sees them. Cells are flat ints (row*cols + col); -1 = none.
//
// Invariant: dest_owner_[c] >= 0 means agent dest_owner_[c] has committed to
// END this tick on cell c (mover target or stayer cell). from_to lookups for
// the swap test use a small parallel array keyed by destination cell.
class Board {
public:
    // Sized once per tick to the number of grid cells. reset() clears it in
    // O(committed) using a generation stamp so the per-tick cost is not O(cells)
    // when the board is large (orz900d is ~96k cells).
    void resize(int num_cells) {
        if (static_cast<int>(stamp_.size()) != num_cells) {
            stamp_.assign(static_cast<std::size_t>(num_cells), 0);
            dest_owner_.assign(static_cast<std::size_t>(num_cells), -1);
            dest_from_.assign(static_cast<std::size_t>(num_cells), -1);
            src_stamp_.assign(static_cast<std::size_t>(num_cells), 0);
            src_owner_.assign(static_cast<std::size_t>(num_cells), -1);
        }
    }

    // Begin a new tick: bump the generation so all prior entries read as stale.
    void reset() { ++gen_; }

    // Record that `agent` ends this tick STAYING on `cell` (STOP, rotate, or
    // planned wait). A later mover must not target this cell (vertex).
    void commit_stay(int agent, int cell) {
        if (cell < 0 || cell >= static_cast<int>(stamp_.size())) return;
        stamp_[uz(cell)] = gen_;
        dest_owner_[uz(cell)] = agent;
        dest_from_[uz(cell)] = cell;  // stayer: from == to
    }

    // Record that `agent` MOVES from `from` to `to` this tick. Caller must have
    // first confirmed !would_move_conflict(agent, from, to). The SOURCE cell is
    // stamped separately so the geometric gate can detect a mover SWEEPING OUT
    // of a neighbour cell (its swept box still occupies `from` during transit).
    void commit_move(int agent, int from, int to) {
        if (to < 0 || to >= static_cast<int>(stamp_.size())) return;
        stamp_[uz(to)] = gen_;
        dest_owner_[uz(to)] = agent;
        dest_from_[uz(to)] = from;
        if (from >= 0 && from < static_cast<int>(src_stamp_.size())) {
            src_stamp_[uz(from)] = gen_;
            src_owner_[uz(from)] = agent;
        }
    }

    // Would `agent` moving `from`->`to` conflict with anything committed so far
    // this tick? Returns true if the move is UNSAFE (=> caller must STOP).
    //   (V) target `to` already claimed by another agent (mover target or
    //       stayer cell).
    //   (E) some committed mover went `to`->`from` (a head-on swap with us).
    // POINT model only (vertex+edge). For the FRAMEWORK's geometric MAPF_T
    // model (agentSize up to 1.0 -> swept boxes wider than a cell) use
    // would_move_conflict_geometric, which is the gate the executor bypass
    // actually applies. This point variant is the L6-bench-equivalent rule and
    // the building block the geometric variant calls per neighbor cell.
    bool would_move_conflict(int agent, int from, int to) const {
        if (to < 0 || to >= static_cast<int>(stamp_.size())) return true;
        // (V) vertex: someone else already ends on `to`.
        if (stamp_[uz(to)] == gen_ && dest_owner_[uz(to)] != agent) return true;
        // (E) edge/swap: a committed mover travelled `to`->`from`. That mover
        // is the one (if any) that ends on `from`; check its source.
        if (from >= 0 && from < static_cast<int>(stamp_.size()) &&
            stamp_[uz(from)] == gen_ && dest_owner_[uz(from)] != agent &&
            dest_from_[uz(from)] == to)
            return true;
        return false;
    }

    // GEOMETRIC-SAFE gate for the FRAMEWORK conflict model (src/ActionModel.cpp,
    // ActionModelWithRotate with agentSize defaulting to 1.0). Each agent is a
    // box of side (1.0 + size), and a MOVING agent sweeps prev->next, so two
    // agents whose boxes come within Chebyshev distance 1 during the tick can
    // collide EVEN WITHOUT sharing a target cell or swapping (the point
    // vertex/edge rule is necessary but NOT sufficient there -- this is exactly
    // what made the original bypass emit [Invalid Actions]).
    //
    // Conservative sufficient condition: a 1-cell straight move from->to is
    // geometrically safe iff NO OTHER agent has a committed motion (as a mover
    // source/target or a stayer) on `to`, on `from`, or on ANY 8-neighbour
    // (Chebyshev<=1) of `to`. Any other agent able to collide with our straight
    // sweep must occupy a cell within Chebyshev 1 of our path {from,to}; since
    // `from` is our own current cell and `to`'s 3x3 neighbourhood encloses
    // `from` (they are 4-adjacent), checking `to`'s 3x3 plus `from` covers the
    // whole swept corridor. Stricter than the framework needs (it forbids some
    // legal parallel traffic), but it can NEVER admit a conflict -> provably
    // incident-free across the whole maxCounter x minComm space.
    bool would_move_conflict_geometric(int agent, int from, int to,
                                       int cols) const {
        if (to < 0 || to >= static_cast<int>(stamp_.size())) return true;
        if (cols <= 0) return true;  // defensive: no geometry -> refuse
        // Point vertex/edge first (covers `to` itself and the head-on swap).
        if (would_move_conflict(agent, from, to)) return true;
        // Any committed occupant on `from` (other than us) blocks: a perpendicular
        // mover passing through our vacated cell could clip our sweep.
        if (from >= 0 && from < static_cast<int>(stamp_.size()) &&
            stamp_[uz(from)] == gen_ && dest_owner_[uz(from)] != agent)
            return true;
        // The 3x3 neighbourhood of `to`: any committed motion there -- another
        // agent ENDING there (dest) OR a mover SWEEPING OUT of there (src, its
        // box still occupies the cell during transit) -- can be within
        // box-overlap range of our sweep into `to`. Rejecting both is the
        // sufficient geometric condition (the source-cell omission is exactly
        // what let a perpendicular stock mover clip a bypass at maxCounter=1).
        const int trow = to / cols, tcol = to % cols;
        const int ncells = static_cast<int>(stamp_.size());
        const int nrows = (cols > 0) ? (ncells + cols - 1) / cols : 0;
        for (int dr = -1; dr <= 1; ++dr) {
            const int nr = trow + dr;
            if (nr < 0 || nr >= nrows) continue;
            for (int dc = -1; dc <= 1; ++dc) {
                const int nc = tcol + dc;
                if (nc < 0 || nc >= cols) continue;
                const int cell = nr * cols + nc;
                if (cell == to) continue;  // handled by the point check above
                if (cell < 0 || cell >= ncells) continue;
                if (stamp_[uz(cell)] == gen_ && dest_owner_[uz(cell)] != agent)
                    return true;  // a neighbour cell is a committed end-position
                if (src_stamp_[uz(cell)] == gen_ && src_owner_[uz(cell)] != agent)
                    return true;  // a neighbour cell is being swept out of
            }
        }
        return false;
    }

private:
    static std::size_t uz(int i) { return static_cast<std::size_t>(i); }
    std::vector<unsigned> stamp_;     // per cell: generation it was committed in
    std::vector<int> dest_owner_;     // per cell: agent ending there this tick
    std::vector<int> dest_from_;      // per cell: that agent's source cell
    std::vector<unsigned> src_stamp_; // per cell: generation a mover vacated it
    std::vector<int> src_owner_;      // per cell: agent sweeping out of it
    unsigned gen_ = 1;                // current tick generation
};

// Batch verifier (the L6 regression-rig assertion): given the full committed
// move set for one tick -- mover_from[k] -> mover_to[k] for k in [0,m), plus
// stayer_cell[s] for each agent that does not move -- count vertex+edge/swap
// conflicts. MUST be 0 for any legal policy. Independent of Board (a from-
// scratch re-check), so a bug in Board cannot hide a conflict from this audit.
//
// `num_cells` bounds the cell ids. `moves` is a flat list of (from,to) pairs;
// `stays` is a flat list of cells occupied by non-movers. Returns the conflict
// count.
inline long long count_conflicts(int num_cells,
                                 const std::vector<std::pair<int, int>>& moves,
                                 const std::vector<int>& stays) {
    long long conflicts = 0;
    std::vector<int> dest(static_cast<std::size_t>(num_cells), -1);
    std::vector<int> src(static_cast<std::size_t>(num_cells), -1);
    auto in = [&](int c) { return c >= 0 && c < num_cells; };

    // Seed destinations with stayers (a non-mover occupies its own cell).
    for (int c : stays)
        if (in(c)) {
            if (dest[static_cast<std::size_t>(c)] != -1)
                ++conflicts;  // two agents on the same stay cell (shouldn't be)
            else
                dest[static_cast<std::size_t>(c)] = -2;  // -2 = occupied by stayer
        }
    // Vertex check for movers: each target hosts at most one mover and no stayer.
    for (const auto& mv : moves) {
        const int to = mv.second;
        if (!in(to)) {
            ++conflicts;
            continue;
        }
        if (dest[static_cast<std::size_t>(to)] != -1)
            ++conflicts;  // vertex double (mover or stayer already there)
        else
            dest[static_cast<std::size_t>(to)] = mv.first;  // store source @ dest
        if (in(mv.first)) src[static_cast<std::size_t>(mv.first)] = to;
    }
    // Edge/swap check: a mover from u->v swaps iff some mover went v->u.
    for (const auto& mv : moves) {
        const int from = mv.first, to = mv.second;
        if (!in(from) || !in(to)) continue;
        if (src[static_cast<std::size_t>(to)] == from && from != to)
            ++conflicts;  // counted once per ordered pair (symmetric -> 2x)
    }
    return conflicts;
}

}  // namespace ActionCheck
}  // namespace DPFork
