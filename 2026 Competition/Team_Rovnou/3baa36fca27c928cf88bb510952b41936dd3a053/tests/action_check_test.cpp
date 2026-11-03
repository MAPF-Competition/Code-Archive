// Unit tests for src/dp_fork/action_check.h -- the single-source-of-truth
// vertex/edge/swap safety check that gates the executor bypass and audits the
// L6 bench. RED-GREEN: these assert the exact incident class (two agents into
// one cell; a head-on swap) is rejected, and that legal trains pass.
//
// Build: g++ -std=c++17 -O2 tests/action_check_test.cpp -o /tmp/ac && /tmp/ac

#include "../src/dp_fork/action_check.h"

#include <cstdio>
#include <cstdlib>
#include <vector>

using DPFork::ActionCheck::Board;
using DPFork::ActionCheck::count_conflicts;

#define CHECK(cond, msg)                                                    \
    do {                                                                    \
        if (!(cond)) {                                                      \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,    \
                         msg);                                              \
            std::exit(1);                                                   \
        }                                                                   \
    } while (0)

int main() {
    // A 3x3 grid: cell id = r*3 + c. Cells 0..8.
    const int NC = 9;

    // ---- Board (incremental, the executor's per-tick path) ----

    // (1) A clean follow-train: agent 0 stays on 0, agent 1 moves 1->2.
    //     No conflict.
    {
        Board b;
        b.resize(NC);
        b.reset();
        b.commit_stay(0, 0);
        CHECK(!b.would_move_conflict(1, 1, 2), "clean move flagged as conflict");
        b.commit_move(1, 1, 2);
    }

    // (2) VERTEX: agent 0 commits to enter cell 4; agent 1 must NOT also enter
    //     4 (two agents into one cell == the incident's primary failure mode).
    {
        Board b;
        b.resize(NC);
        b.reset();
        b.commit_move(0, 3, 4);  // 0 enters 4 from the left
        CHECK(b.would_move_conflict(1, 5, 4),
              "vertex double into cell 4 not rejected");
    }

    // (3) VERTEX vs a STAYER: agent 0 stays on cell 4; a mover into 4 collides.
    {
        Board b;
        b.resize(NC);
        b.reset();
        b.commit_stay(0, 4);
        CHECK(b.would_move_conflict(1, 5, 4),
              "vertex into a stayer's cell not rejected");
    }

    // (4) EDGE/SWAP: agent 0 moves 3->4; agent 1 moving 4->3 swaps with it.
    {
        Board b;
        b.resize(NC);
        b.reset();
        b.commit_move(0, 3, 4);
        CHECK(b.would_move_conflict(1, 4, 3),
              "head-on swap 3<->4 not rejected");
    }

    // (5) NON-swap shift: agent 0 moves 3->4 (vacating 3); agent 1 moving
    //     0->3 follows into the vacated cell -- legal (not a swap, 0 isn't
    //     going to 0). The cell 3 is now committed as agent0's SOURCE only, so
    //     a follower may enter it.
    {
        Board b;
        b.resize(NC);
        b.reset();
        b.commit_move(0, 3, 4);
        CHECK(!b.would_move_conflict(1, 0, 3),
              "legal follow into a vacated cell wrongly rejected");
        b.commit_move(1, 0, 3);
    }

    // (6) reset() isolates ticks: a commit in tick A must not leak into tick B.
    {
        Board b;
        b.resize(NC);
        b.reset();
        b.commit_move(0, 3, 4);
        b.reset();  // new tick
        CHECK(!b.would_move_conflict(1, 5, 4),
              "stale commit from previous tick leaked across reset");
    }

    // ---- count_conflicts (the L6 batch verifier / regression assertion) ----

    // (7) A jointly-legal set: 0 stays on 0, 1 moves 1->2, 2 moves 4->5.
    {
        std::vector<std::pair<int, int>> moves = {{1, 2}, {4, 5}};
        std::vector<int> stays = {0};
        CHECK(count_conflicts(NC, moves, stays) == 0,
              "legal set reported a conflict");
    }

    // (8) Two movers into the same cell -> exactly one vertex conflict.
    {
        std::vector<std::pair<int, int>> moves = {{3, 4}, {5, 4}};
        std::vector<int> stays = {};
        CHECK(count_conflicts(NC, moves, stays) == 1,
              "two-into-one not counted as one conflict");
    }

    // (9) A head-on swap -> counted (symmetric, 2 ordered hits).
    {
        std::vector<std::pair<int, int>> moves = {{3, 4}, {4, 3}};
        std::vector<int> stays = {};
        CHECK(count_conflicts(NC, moves, stays) >= 1,
              "head-on swap not counted");
    }

    // (10) A mover into a stayer's cell -> one vertex conflict.
    {
        std::vector<std::pair<int, int>> moves = {{5, 4}};
        std::vector<int> stays = {4};
        CHECK(count_conflicts(NC, moves, stays) == 1,
              "mover into stayer not counted");
    }

    // ---- would_move_conflict_geometric (the executor's actual gate) ----
    // Grid is 5x5 (cols=5): cell = r*5 + c. The framework agentSize=1.0 box is
    // wider than a cell, so a bypass into a cell adjacent to ANOTHER agent's
    // committed motion must be rejected even with no shared target / no swap.

    // (11) Geometric: a STAYER on a diagonal neighbour of the target blocks a
    //      bypass (their boxes overlap during our sweep). Point check would PASS
    //      (different cells, no swap) -- the geometric gate must REJECT.
    {
        const int COLS = 5;
        Board b;
        b.resize(25);
        b.reset();
        // stayer agent 0 on cell (2,2)=12; bypass agent 1 wants (2,1)->(1,1)?
        // pick target (1,2)=7 whose 3x3 includes (2,2)=12.
        b.commit_stay(0, 12);
        CHECK(!b.would_move_conflict(1, 6, 7),
              "point check should pass for non-adjacent-by-id move");
        CHECK(b.would_move_conflict_geometric(1, 6, 7, COLS),
              "geometric gate must reject a bypass next to a stayer's box");
    }

    // (12) Geometric SOURCE sweep: a mover sweeping OUT of a neighbour cell of
    //      the bypass target must block it (the mover's box still occupies its
    //      source during transit). This is the maxCounter=1 perpendicular-clip
    //      case the source-cell omission missed.
    {
        const int COLS = 5;
        Board b;
        b.resize(25);
        b.reset();
        // mover agent 0: (2,2)=12 -> (3,2)=17 (sweeps down out of 12).
        b.commit_move(0, 12, 17);
        // bypass agent 1 wants to enter (1,2)=7; its 3x3 includes (2,2)=12,
        // which agent 0 is sweeping OUT of. Must be rejected.
        CHECK(b.would_move_conflict_geometric(1, 6, 7, COLS),
              "geometric gate must reject a bypass next to a mover's source");
    }

    // (13) Geometric clear: a bypass into a cell whose whole 3x3 is empty of
    //      other committed motion is allowed.
    {
        const int COLS = 5;
        Board b;
        b.resize(25);
        b.reset();
        // a far-away stayer at (4,4)=24 cannot reach target (0,0)=0's 3x3.
        b.commit_stay(0, 24);
        CHECK(!b.would_move_conflict_geometric(1, 1, 0, COLS),
              "geometric gate wrongly rejected a clear bypass");
    }

    std::printf("action_check: OK\n");
    return 0;
}
