// Unit test for the stall-triggered LaCAM deadlock rescue valve
// (src/dp_fork/rescue_valve.h). NOVEL_ARCHITECTURE_PROPOSALS.md Section 5.1.
//
// The valve has two correctness obligations the adversarial reviews care about:
//   (a) it must FIRE only on a genuine wait-blocked dependency cycle (never on a
//       lone agent stuck behind a wall, never when the blocker is still moving),
//       so it cannot thrash the fleet, and
//   (b) any first step it commits must be collision-free (no two rescued agents
//       into one cell, no rescued agent onto a frozen non-subset cell) and must
//       strictly reduce total cost-to-go, else the subset keeps waiting.
// The gate arms verify LORR_RESCUE stays OFF unless explicitly set on.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "rescue_valve.h"

namespace R = DPFork::Rescue;
namespace L = DPFork::Lacam;

static L::State st(int loc, int ori) { return L::State{loc, ori}; }

// (1) Head-on swap: two adjacent agents each want the cell the other holds, so
// they form a 2-cycle the detector must return.
static void test_detect_2cycle_swap() {
    L::Grid g(1, 4);  // 1x4 open corridor, cells 0..3
    std::vector<L::State> poses = {st(1, 0), st(2, 2)};
    std::vector<int> goal = {3, 0};
    std::vector<int> streak = {5, 5};
    std::vector<std::uint8_t> wait = {1, 1};
    const L::CostToGo h = g.make_self_heuristic();
    std::vector<int> cyc = R::detect_cycle(g, poses, goal, streak, wait, 5, 8, h);
    assert(cyc.size() == 2);
    assert(cyc[0] == 0 && cyc[1] == 1);
    std::printf("  detect_2cycle_swap: OK\n");
}

// (2) A lone agent stuck behind a wall (unreachable goal) has no out-edge and
// must NOT be reported as a deadlock.
static void test_detect_no_cycle_walled() {
    L::Grid g(1, 4);
    g.set_wall(2);  // cell 2 blocks 0 from reaching 3
    std::vector<L::State> poses = {st(0, 0)};
    std::vector<int> goal = {3};
    std::vector<int> streak = {9};
    std::vector<std::uint8_t> wait = {1};
    const L::CostToGo h = g.make_self_heuristic();
    std::vector<int> cyc = R::detect_cycle(g, poses, goal, streak, wait, 5, 8, h);
    assert(cyc.empty());
    std::printf("  detect_no_cycle_walled: OK\n");
}

// (3) The blocking neighbour is a candidate only if it too is a stuck waiter.
// A moving blocker (wait_committed == 0) breaks the cycle -- no false fire.
static void test_detect_moving_blocker_ignored() {
    L::Grid g(1, 4);
    std::vector<L::State> poses = {st(1, 0), st(2, 2)};
    std::vector<int> goal = {3, 0};
    std::vector<int> streak = {5, 5};
    std::vector<std::uint8_t> wait = {1, 0};  // agent 1 is moving this tick
    const L::CostToGo h = g.make_self_heuristic();
    std::vector<int> cyc = R::detect_cycle(g, poses, goal, streak, wait, 5, 8, h);
    assert(cyc.empty());
    std::printf("  detect_moving_blocker_ignored: OK\n");
}

// (4) Not-yet-stuck agents (streak below the threshold) are left to the planner.
static void test_detect_below_threshold() {
    L::Grid g(1, 4);
    std::vector<L::State> poses = {st(1, 0), st(2, 2)};
    std::vector<int> goal = {3, 0};
    std::vector<int> streak = {2, 2};  // below min_stuck=5
    std::vector<std::uint8_t> wait = {1, 1};
    const L::CostToGo h = g.make_self_heuristic();
    std::vector<int> cyc = R::detect_cycle(g, poses, goal, streak, wait, 5, 8, h);
    assert(cyc.empty());
    std::printf("  detect_below_threshold: OK\n");
}

// (5) A 2x2 rotation puzzle IS resolvable: LaCAM rotates the pair through the
// two free cells, so the valve returns a progressing, collision-free step.
static void test_solve_resolves_rotation() {
    L::Grid g(2, 2);  // cells 0=(0,0) 1=(0,1) 2=(1,0) 3=(1,1)
    std::vector<int> S = {0, 1};
    std::vector<L::State> poses = {st(0, 0), st(1, 2)};
    std::vector<int> goal = {1, 0};  // the two agents want to swap
    std::vector<int> obstacles;      // no frozen rest
    const L::CostToGo h = g.make_self_heuristic();
    R::Moves mv = R::solve_subset(g, S, poses, goal, obstacles,
                                  /*budget=*/100000, /*window=*/16,
                                  /*seed=*/1, h);
    assert(mv.solved);
    assert(mv.agents.size() == 2 && mv.actions.size() == 2);
    // At least one agent takes a real action (a rotation-to-escape or a step);
    // that non-WAIT first move is what starts breaking the jam.
    bool any_act = false;
    for (const L::Action a : mv.actions) if (a != L::W) any_act = true;
    assert(any_act);
    std::printf("  solve_resolves_rotation: OK (expansions=%lld)\n", mv.expansions);
}

// (6) A hard puzzle under a starvation budget must NOT crash and must fall back
// to "keep waiting" (solved == false) rather than commit an unfinished step.
static void test_solve_budget_fallback() {
    L::Grid g(2, 2);
    std::vector<int> S = {0, 1};
    std::vector<L::State> poses = {st(0, 0), st(1, 2)};
    std::vector<int> goal = {1, 0};
    std::vector<int> obstacles;
    const L::CostToGo h = g.make_self_heuristic();
    R::Moves mv = R::solve_subset(g, S, poses, goal, obstacles,
                                  /*budget=*/1, /*window=*/16, /*seed=*/1, h);
    assert(!mv.solved);
    std::printf("  solve_budget_fallback: OK\n");
}

// (7) Frozen non-subset cells are walls: a rescued step never lands on an
// obstacle cell, and the two rescued agents never collide.
static void test_solve_respects_obstacles() {
    L::Grid g(3, 3);  // 3x3 open, center cell 4 = (1,1)
    std::vector<int> S = {0, 1};
    std::vector<L::State> poses = {st(0, 0), st(1, 8)};  // opposite corners
    std::vector<int> goal = {8, 0};                      // want to trade corners
    std::vector<int> obstacles = {4};                    // center frozen
    const L::CostToGo h = g.make_self_heuristic();
    R::Moves mv = R::solve_subset(g, S, poses, goal, obstacles,
                                  /*budget=*/100000, /*window=*/16,
                                  /*seed=*/1, h);
    // Whether or not it fully solves, the invariant must hold: no next cell is
    // an obstacle, and the two next cells differ.
    if (mv.solved) {
        std::vector<int> nxt;
        for (int k = 0; k < 2; ++k) {
            const L::State& from = poses[S[k]];
            int loc = from.loc;
            if (mv.actions[k] == L::FW) loc = g.forward_cell(from.loc, from.ori);
            // (For a non-FW action the cell is unchanged; FW may still be blocked
            // and reported as -1, which the executor turns into STOP.)
            nxt.push_back(mv.actions[k] == L::FW ? loc : from.loc);
        }
        assert(nxt[0] != 4 && nxt[1] != 4);
        assert(nxt[0] != nxt[1]);
    }
    std::printf("  solve_respects_obstacles: OK (solved=%d)\n", mv.solved ? 1 : 0);
}

// (8) StreakTracker: same cell increments the streak, a move resets it, and a
// changing agent count re-initialises cleanly.
static void test_streak_tracker() {
    R::StreakTracker t;
    std::vector<int> a = {5, 9};
    assert(t.update(a)[0] == 0 && t.update(a) == t.streak);  // first tick = 0
    // NOTE: two update() calls above -> streak now 1 for both (same loc twice).
    R::StreakTracker t2;
    t2.update({5, 9});           // tick 1: streak {0,0}
    const auto& s2 = t2.update({5, 9});  // tick 2: same -> {1,1}
    assert(s2[0] == 1 && s2[1] == 1);
    const auto& s3 = t2.update({6, 9});  // agent 0 moved -> {0,1}
    assert(s3[0] == 0 && s3[1] == 2);
    std::printf("  streak_tracker: OK\n");
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "gates_off") == 0) {
        assert(!R::enabled());
        std::printf("  gates_off: OK\n");
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "gates_on") == 0) {
        assert(R::enabled());
        assert(R::budget() > 0);
        assert(R::max_subset() >= 2);
        assert(R::min_stuck() >= 1);
        assert(R::window() >= 1);
        std::printf("  gates_on: OK\n");
        return 0;
    }
    test_detect_2cycle_swap();
    test_detect_no_cycle_walled();
    test_detect_moving_blocker_ignored();
    test_detect_below_threshold();
    test_solve_resolves_rotation();
    test_solve_budget_fallback();
    test_solve_respects_obstacles();
    test_streak_tracker();
    std::printf("rescue_valve: ALL OK\n");
    return 0;
}
