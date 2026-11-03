// F2 RED test: the ONE reservation authority for the OP5 five-slot engine.
//
// This test is the executable spec for src/dp_fork/op5_reservation.h. It is
// FRAMEWORK-FREE (no SharedEnvironment, no boost): every fixture is a tiny
// injected GridView (a 1x10 corridor or a 5x5 open grid) plus canonical pool
// ops, so the whole suite is a fast unit test -- the F3 corridor probe will
// reuse the same reservation over the same interfaces.
//
// Compile (the plan's exact minimal command; only src/dp_fork on the path):
//   g++ -std=c++17 -I. -Isrc/dp_fork tests/op5_reservation_test.cpp \
//       -o build/scratch_op5_reservation && ./build/scratch_op5_reservation
// TSan gate: add -fsanitize=thread -g.
//
// Asserts (F2 contract + plan §6 landmines):
//   * add_op / remove_op are exact inverses: add-then-remove leaves the table
//     byte-identical (a full owner fingerprint over every slot/cell/edge).
//   * a VERTEX collision between two ops sharing a slot-cell.
//   * a SWAP collision between opposing FW on the same undirected edge, same
//     slot -- the DIFFERENTIAL: no slot-cell is shared, only the edge is.
//   * rotations and waits reserve NO edge (adjacent waiters/rotators never edge-
//     clash) but DO vertex-clash when they claim the same cell.
//   * clear() wipes everything in O(1) (epoch bump).
//   * blocker(): single owner id, and the kMulti sentinel for >= 2 owners.
//   * an optional score-delta hook fires exactly once per add(+1)/remove(-1).
//   * an invalid op (wall/off-grid) reserves nothing and reads as blocked.
//   * determinism: identical op sequences produce byte-identical tables.
#include <array>
#include <cstdio>
#include <string>
#include <vector>

#include "op5_types.h"
#include "op5_pool.h"
#include "op5_reservation.h"

namespace Op5 = DPFork::Op5;
using Op5::Reservation;
using Node = Reservation::Node;

static int g_pass = 0;
static int g_fail = 0;
#define CHECK(cond)                                                        \
    do {                                                                   \
        if (cond) {                                                        \
            ++g_pass;                                                      \
        } else {                                                           \
            ++g_fail;                                                      \
            std::printf("  FAIL line %d: %s\n", __LINE__, #cond);          \
        }                                                                  \
    } while (0)

// Robust op lookup by string so the test never hardcodes a fragile pool index.
static Op5::OpId op_id(const std::string& s) {
    for (Op5::OpId i = 0; i < Op5::kNumOps; ++i)
        if (Op5::to_string(Op5::pool()[static_cast<std::size_t>(i)]) == s) return i;
    return -1;
}

// A full observable fingerprint of the table: every (slot, cell) vertex owner
// plus every adjacency-edge owner at every slot. Two tables with equal
// fingerprints are byte-identical to every outside observer (owner_at /
// edge_owner_at / collides / blocker all read exactly this state).
static std::vector<long long> snapshot(const Reservation& res,
                                       const Op5::GridView& g) {
    std::vector<long long> fp;
    for (int s = 0; s < Op5::kOpLen; ++s)
        for (int c = 0; c < g.cells(); ++c)
            fp.push_back(res.owner_at(s, c));
    for (int c = 0; c < g.cells(); ++c) {
        const int col = c % g.cols;
        if (col + 1 < g.cols) {
            const long long e = Op5::detail::undirected_edge_id(g.cells(), c, c + 1);
            for (int s = 0; s < Op5::kOpLen; ++s) fp.push_back(res.edge_owner_at(s, e));
        }
        if (c + g.cols < g.cells()) {
            const long long e = Op5::detail::undirected_edge_id(g.cells(), c, c + g.cols);
            for (int s = 0; s < Op5::kOpLen; ++s) fp.push_back(res.edge_owner_at(s, e));
        }
    }
    return fp;
}

int main() {
    const Op5::OpId FFFFF = op_id("FFFFF");
    const Op5::OpId WWWWW = op_id("WWWWW");
    const Op5::OpId FWWWW = op_id("FWWWW");
    const Op5::OpId CWWWF = op_id("CWWWF");
    CHECK(FFFFF == 128);
    CHECK(WWWWW == 0);
    CHECK(FWWWW >= 0);
    CHECK(CWWWF >= 0);

    // 1x10 corridor, open. Heading 0:E 2:W. cells 0..9.
    const Op5::GridView corr{1, 10, nullptr};
    // 5x5 open grid for rotate-then-step tests. Heading 0:E 1:S 2:W 3:N.
    const Op5::GridView grid{5, 5, nullptr};

    // --- Scenario 1: add/remove inversion is a byte-identical inverse --------
    {
        Reservation res(corr);
        res.add_op(1, Node{0, 0}, FFFFF);           // robot 1, cell0 facing East
        const std::vector<long long> s1 = snapshot(res, corr);
        CHECK(res.live_vertex_count() > 0);          // add actually reserved

        // A DISJOINT second op (cell9 via one FW then waits) -- add_op's
        // precondition is !collides, so we pick an op that does not touch
        // robot 1's footprint (cells 1..5); add-then-remove must restore state.
        CHECK(res.collides(2, Node{8, 0}, FWWWW) == false);
        res.add_op(2, Node{8, 0}, FWWWW);
        res.remove_op(2, Node{8, 0}, FWWWW);         // exact inverse
        const std::vector<long long> s2 = snapshot(res, corr);
        CHECK(s1 == s2);                             // remove restored prior state

        res.remove_op(1, Node{0, 0}, FFFFF);
        CHECK(res.live_vertex_count() == 0);
        CHECK(res.live_edge_count() == 0);
    }

    // --- Scenario 2: VERTEX collision (two ops share a slot-cell) ------------
    {
        Reservation res(corr);
        res.add_op(1, Node{0, 0}, FWWWW);            // FW then wait: cell1 slots 0..4
        CHECK(res.owner_at(0, 1) == 1);
        // robot 2 at cell2 facing West, FW then wait -> also cell1 slots 0..4.
        CHECK(res.collides(2, Node{2, 2}, FWWWW) == true);
        CHECK(res.blocker(2, Node{2, 2}, FWWWW) == 1);   // single blocker = robot 1
        // its own reservation is never a self-collision.
        CHECK(res.collides(1, Node{0, 0}, FWWWW) == false);
    }

    // --- Scenario 3: SWAP collision (opposing FW, same edge, same slot) ------
    // The differential gate: no slot-cell is shared; only the undirected edge is.
    {
        Reservation res(corr);
        res.add_op(1, Node{0, 0}, FFFFF);            // 1->2->3->4->5
        const Op5::Expansion bx = Op5::expand_op(corr, 5, 2, FFFFF);  // 4->3->2->1->0
        bool any_vertex_shared = false;
        for (int d = 0; d < Op5::kOpLen; ++d)
            if (res.owner_at(d, bx.cells[static_cast<std::size_t>(d)]) != Reservation::kNone)
                any_vertex_shared = true;
        CHECK(any_vertex_shared == false);           // vertex table alone would MISS it
        CHECK(res.collides(2, Node{5, 2}, FFFFF) == true);   // edge table catches the swap
    }

    // --- Scenario 4: rotations and waits reserve NO edge --------------------
    {
        Reservation res(corr);
        res.add_op(1, Node{5, 0}, WWWWW);            // pure wait
        CHECK(res.live_edge_count() == 0);           // no edge from waits
        CHECK(res.live_vertex_count() == 5);         // cell5 at 5 distinct slots
        CHECK(res.owner_at(0, 5) == 1);
        // adjacent waiter: no clash (different cell, no edge).
        CHECK(res.collides(2, Node{6, 0}, WWWWW) == false);
        // same cell: vertex clash.
        CHECK(res.collides(3, Node{5, 0}, WWWWW) == true);
    }
    {
        Reservation res(grid);                       // 5x5 for a rotate-then-step
        // CWWWF at cell12 facing East: C->North, W,W,W, F(North)-> cell 7.
        res.add_op(1, Node{12, 0}, CWWWF);
        const long long e = Op5::detail::undirected_edge_id(grid.cells(), 7, 12);
        CHECK(res.live_edge_count() == 1);           // only the single FW slot reserves
        CHECK(res.edge_owner_at(4, e) == 1);         // the forward step at slot 4
        CHECK(res.edge_owner_at(3, e) == Reservation::kNone);   // rotation slots: none
        // a robot rotating in the ADJACENT cell 11 (C->North, F-> cell 6) never
        // edge-clashes with robot 1 and never vertex-clashes.
        CHECK(res.collides(2, Node{11, 0}, CWWWF) == false);
        // ORIENTATION IS NEVER A KEY: a robot rotating in the SAME cell 12 but
        // with a DIFFERENT start heading still vertex-collides (both sit on cell
        // 12 through the rotation/wait slots), exactly as the reference.
        CHECK(res.collides(3, Node{12, 1}, CWWWF) == true);
    }

    // --- Scenario 5: epoch reset clears everything in O(1) ------------------
    {
        Reservation res(corr);
        res.add_op(1, Node{0, 0}, FFFFF);
        CHECK(res.collides(2, Node{5, 2}, FFFFF) == true);   // swap present
        res.clear();                                 // O(1) epoch bump
        CHECK(res.live_vertex_count() == 0);
        CHECK(res.live_edge_count() == 0);
        CHECK(res.owner_at(0, 1) == Reservation::kNone);
        CHECK(res.collides(2, Node{5, 2}, FFFFF) == false);  // wiped
    }

    // --- Scenario 6: blocker query -- single owner and the kMulti sentinel ---
    {
        Reservation res(corr);
        res.add_op(1, Node{3, 0}, WWWWW);            // robot 1 owns cell3 (all slots)
        res.add_op(2, Node{5, 0}, WWWWW);            // robot 2 owns cell5 (all slots)
        // query op: robot 9 at cell2 facing East, FFFFF -> 3,4,5,6,7.
        // slot0 cell3 (owner 1), slot2 cell5 (owner 2) -> two distinct owners.
        CHECK(res.blocker(9, Node{2, 0}, FFFFF) == Reservation::kMulti);
        res.remove_op(2, Node{5, 0}, WWWWW);
        CHECK(res.blocker(9, Node{2, 0}, FFFFF) == 1);       // now a single blocker
        res.remove_op(1, Node{3, 0}, WWWWW);
        CHECK(res.blocker(9, Node{2, 0}, FFFFF) == Reservation::kNone);
    }

    // --- Scenario 7: determinism (identical sequences -> identical tables) ---
    {
        Reservation a(corr), b(corr);
        const int ops[][3] = {{1, 0, 0}, {2, 9, 2}, {3, 4, 1}};  // {robot, cell, ori}
        for (const auto& o : ops) {
            a.add_op(o[0], Node{o[1], o[2]}, FWWWW);
            b.add_op(o[0], Node{o[1], o[2]}, FWWWW);
        }
        CHECK(snapshot(a, corr) == snapshot(b, corr));
        CHECK(a.collides(7, Node{0, 0}, FFFFF) == b.collides(7, Node{0, 0}, FFFFF));
        // same table, cleared and rebuilt -> same fingerprint.
        const std::vector<long long> once = snapshot(a, corr);
        a.clear();
        for (const auto& o : ops) a.add_op(o[0], Node{o[1], o[2]}, FWWWW);
        CHECK(snapshot(a, corr) == once);
    }

    // --- Scenario 8: optional score-delta hook fires once per add/remove ----
    {
        Reservation res(corr);
        struct Call { int r; Op5::OpId op; int sign; };
        std::vector<Call> calls;
        long long acc = 0;
        auto hook = [&](int r, Op5::OpId op, int sign) {
            calls.push_back({r, op, sign});
            acc += static_cast<long long>(sign) * (op + 1);
        };
        res.add_op(7, Node{0, 0}, FFFFF, hook);      // +129
        res.add_op(8, Node{5, 2}, WWWWW, hook);      // +1
        res.remove_op(7, Node{0, 0}, FFFFF, hook);   // -129
        CHECK(acc == 1);
        CHECK(calls.size() == 3);
        CHECK(calls[0].r == 7 && calls[0].op == FFFFF && calls[0].sign == +1);
        CHECK(calls[1].r == 8 && calls[1].op == WWWWW && calls[1].sign == +1);
        CHECK(calls[2].r == 7 && calls[2].op == FFFFF && calls[2].sign == -1);
        // no hook -> no crash, still mutates the table.
        res.add_op(9, Node{9, 0}, WWWWW);
        CHECK(res.owner_at(0, 9) == 9);
    }

    // --- Scenario 9: invalid op reserves nothing and reads as blocked -------
    {
        Reservation res(corr);
        // FFFFF at cell9 facing East runs off the grid -> invalid expansion.
        CHECK(Op5::expand_op(corr, 9, 0, FFFFF).valid == false);
        CHECK(res.collides(1, Node{9, 0}, FFFFF) == true);   // unplaceable
        CHECK(res.blocker(1, Node{9, 0}, FFFFF) == Reservation::kMulti);
        res.add_op(1, Node{9, 0}, FFFFF);            // no-op
        CHECK(res.live_vertex_count() == 0);
        CHECK(res.live_edge_count() == 0);
    }

    // --- Scenario 10: direct owner_at / edge_owner_at + out-of-range ---------
    {
        Reservation res(corr);
        res.add_op(1, Node{0, 0}, FFFFF);            // cells 1..5, edges e01@0..e45@4
        CHECK(res.owner_at(0, 1) == 1);
        CHECK(res.owner_at(4, 5) == 1);
        CHECK(res.owner_at(0, 9) == Reservation::kNone);
        CHECK(res.owner_at(-1, 0) == Reservation::kNone);
        CHECK(res.owner_at(0, -1) == Reservation::kNone);
        CHECK(res.owner_at(Op5::kOpLen, 0) == Reservation::kNone);   // slot OOB
        const long long e23 = Op5::detail::undirected_edge_id(corr.cells(), 2, 3);
        const long long e89 = Op5::detail::undirected_edge_id(corr.cells(), 8, 9);
        CHECK(res.edge_owner_at(2, e23) == 1);
        CHECK(res.edge_owner_at(0, 0) == Reservation::kNone);        // edge 0 == none
        CHECK(res.edge_owner_at(2, e89) == Reservation::kNone);
    }

    std::printf("op5_reservation_test: %d passed, %d failed\n", g_pass, g_fail);
    if (g_fail == 0) std::printf("op5_reservation_test: ALL PASS\n");
    return g_fail == 0 ? 0 : 1;
}
