// T3 replayer RED-first tests (docs/MICROSCOPE_PLAN.md §5). Capability A atom: a
// deterministic action->pose forward model (the executor's kinematics), plus a
// single-agent replay + intervention. Multi-agent collision/TPG replay builds on
// this. Build with -UNDEBUG so asserts are live.
#include <cassert>
#include <vector>

#include "../tools/replayer/replayer.h"

using namespace DPFork::Replay;

// t1: step kinematics. ori 0=E(+1) 1=S(+cols) 2=W(-1) 3=N(-cols). 8x8 grid.
static void test_step() {
    assert(step({10, 0}, Act::FW, 8, 8).loc == 11);   // E -> loc+1
    assert(step({10, 1}, Act::FW, 8, 8).loc == 18);   // S -> loc+cols
    assert(step({10, 2}, Act::FW, 8, 8).loc == 9);    // W -> loc-1
    assert(step({10, 3}, Act::FW, 8, 8).loc == 2);    // N -> loc-cols
    assert(step({10, 0}, Act::FW, 8, 8).ori == 0);    // FW keeps heading
    assert(step({10, 0}, Act::CR, 8, 8).ori == 1);    // E -> S
    assert(step({10, 0}, Act::CR, 8, 8).loc == 10);   // rotate in place
    assert(step({10, 0}, Act::CCR, 8, 8).ori == 3);   // E -> N
    assert(step({10, 0}, Act::W, 8, 8).loc == 10);    // wait
    // bounds: FW off the grid holds position (a wall to the atom).
    assert(step({7, 0}, Act::FW, 8, 8).loc == 7);     // col 7 rightmost, E -> stay
    assert(step({0, 3}, Act::FW, 8, 8).loc == 0);     // row 0, N -> stay
}

// t2: replay a recorded action sequence deterministically.
static void test_replay_agent() {
    // From (loc 0, facing E) on 8x8: FW,FW (->2), CR (face S), FW (->10).
    std::vector<Act> acts = {Act::FW, Act::FW, Act::CR, Act::FW};
    std::vector<Pose> traj = replay_agent({0, 0}, acts, 8, 8);
    assert(traj.size() == acts.size() + 1);  // start + one pose per action
    assert(traj.front().loc == 0);
    assert(traj[2].loc == 2);                 // after two FW
    assert(traj[3].ori == 1);                 // after CR, facing S
    assert(traj.back().loc == 10);            // after FW south from cell 2
    // determinism: same inputs -> identical trajectory.
    assert(replay_agent({0, 0}, acts, 8, 8).back().loc == 10);
}

// t3: intervention (capability B atom) -- override one action, replay forward.
static void test_intervene() {
    std::vector<Act> acts = {Act::FW, Act::FW, Act::FW};  // (0,E) -> 1 -> 2 -> 3
    // empty intervention (override with the same action) = identity.
    std::vector<Pose> id = intervene({0, 0}, acts, 1, Act::FW, 8, 8);
    assert(id.back().loc == 3);
    // override action at t=1 to WAIT -> the agent stalls one cell earlier.
    std::vector<Pose> iv = intervene({0, 0}, acts, 1, Act::W, 8, 8);
    assert(iv[2].loc == 1);   // waited at cell 1 instead of advancing to 2
    assert(iv.back().loc == 2);  // ends one cell behind the baseline (3)
}

// t4: fleet step -- simultaneous moves with hold-on-conflict + swap detection.
static void test_step_fleet() {
    const int cols = 8, rows = 8;
    // follow-the-leader: agent0 at 0 facing E (->1), agent1 at 1 facing E (->2).
    // Both advance (the leader vacates the cell the follower takes).
    {
        std::vector<Pose> poses = {{0, 0}, {1, 0}};
        std::vector<Act> acts = {Act::FW, Act::FW};
        std::vector<Pose> nxt = step_fleet(poses, acts, {0, 1}, cols, rows);
        assert(nxt[0].loc == 1);
        assert(nxt[1].loc == 2);
    }
    // head-on: agent0 at 0 facing E (->1), agent1 at 1 facing W (->0). Swap is
    // illegal -> both hold (a deadlock the replayer must represent, not resolve).
    {
        std::vector<Pose> poses = {{0, 0}, {1, 2}};
        std::vector<Act> acts = {Act::FW, Act::FW};
        std::vector<Pose> nxt = step_fleet(poses, acts, {0, 1}, cols, rows);
        assert(nxt[0].loc == 0);
        assert(nxt[1].loc == 1);
    }
    // vertex conflict: agent0 at 0 (E ->1) beats lower-priority agent2 at 2 (W ->1).
    {
        std::vector<Pose> poses = {{0, 0}, {2, 2}};
        std::vector<Act> acts = {Act::FW, Act::FW};
        std::vector<Pose> nxt = step_fleet(poses, acts, {0, 1}, cols, rows);
        assert(nxt[0].loc == 1);   // higher priority takes the cell
        assert(nxt[1].loc == 2);   // lower priority holds
    }
}

// t5: fleet replay is deterministic and start-preserving.
static void test_replay_fleet() {
    const int cols = 8, rows = 8;
    std::vector<Pose> start = {{0, 0}, {1, 0}};
    std::vector<std::vector<Act>> per_tick = {
        {Act::FW, Act::FW}, {Act::FW, Act::W}};
    std::vector<std::vector<Pose>> hist =
        replay_fleet(start, per_tick, {0, 1}, cols, rows);
    assert(hist.size() == per_tick.size() + 1);
    assert(hist.front()[0].loc == 0);
    // tick1: both FW -> agent0 at 1, agent1 at 2. tick2: agent0 FW->2 blocked
    // (agent1 holds at 2) -> agent0 holds at 1.
    assert(hist[1][0].loc == 1 && hist[1][1].loc == 2);
    assert(hist[2][1].loc == 2);   // agent1 waited
    assert(hist[2][0].loc == 1);   // agent0 blocked behind it
}

// t6: intervention -- freeing the blocker lets the follower advance. If agent1
// (the leader) advances at tick2 instead of waiting, agent0 is no longer blocked.
static void test_intervene_fleet() {
    const int cols = 8, rows = 8;
    std::vector<Pose> start = {{0, 0}, {1, 0}};
    std::vector<std::vector<Act>> per_tick = {
        {Act::FW, Act::FW}, {Act::FW, Act::W}};
    // baseline: agent0 stuck at 1 on tick2 (see t5).
    std::vector<std::vector<Pose>> base =
        replay_fleet(start, per_tick, {0, 1}, cols, rows);
    assert(base[2][0].loc == 1);
    // intervene: override agent1's tick2 action W -> FW (it advances 2->3).
    std::vector<std::vector<Pose>> cf =
        intervene_fleet(start, per_tick, /*agent=*/1, /*tick=*/1, Act::FW,
                        {0, 1}, cols, rows);
    assert(cf[2][1].loc == 3);   // leader advanced
    assert(cf[2][0].loc == 2);   // follower is now unblocked (2 instead of 1)
}

// t7: capability C -- realized tasks (goal reaches) + candidate evaluation.
static void test_realized_tasks() {
    const int cols = 8, rows = 8;
    // both FW: hist t0 [(0),(1)], t1 [(1),(2)]. agent0 visits {0,1}, agent1 {1,2}.
    std::vector<std::vector<Pose>> hist =
        replay_fleet({{0, 0}, {1, 0}}, {{Act::FW, Act::FW}}, {0, 1}, cols, rows);
    assert(realized_tasks(hist, {1, 2}) == 2);   // both reach their goal
    assert(realized_tasks(hist, {5, 2}) == 1);   // only agent1
    assert(realized_tasks(hist, {5, 9}) == 0);   // neither
    assert(realized_tasks(hist, {-1, 2}) == 1);  // agent0 has no task

    // candidate evaluation: plan A advances agent0 to its goal, plan B does not.
    // agent1 sits far away (cell 5) so it does not block agent0's goal cell.
    std::vector<std::vector<std::vector<Act>>> cands = {
        {{Act::FW, Act::W}},   // agent0 -> 1
        {{Act::W, Act::W}},    // agent0 stays at 0
    };
    std::vector<int> rt = evaluate_candidates({{0, 0}, {5, 0}}, cands,
                                              /*goals=*/{1, 99}, {0, 1}, cols, rows);
    assert(rt.size() == 2);
    assert(rt[0] == 1);   // plan A reaches goal 1
    assert(rt[1] == 0);   // plan B does not
}

// t8 (audit B1): with a walls map, FW into an obstacle holds -- an arbitrary
// intervention must not walk through a wall (recorded candidates are wall-legal,
// but interventions are not).
static void test_walls() {
    const int cols = 8, rows = 8;
    std::vector<char> walls(cols * rows, 0);
    walls[2] = 1;  // obstacle at cell 2
    std::vector<Act> acts = {Act::FW, Act::FW};  // 0 -> 1 -> 2 (east)
    assert(replay_agent({0, 0}, acts, cols, rows).back().loc == 2);          // no walls
    assert(replay_agent({0, 0}, acts, cols, rows, &walls).back().loc == 1);  // wall holds
    // A fleet intervention that would step into the wall holds instead.
    std::vector<std::vector<Act>> per_tick = {{Act::FW}, {Act::FW}};
    std::vector<std::vector<Pose>> cf = intervene_fleet(
        {{0, 0}}, per_tick, /*agent=*/0, /*tick=*/1, Act::FW, {0}, cols, rows,
        &walls);
    assert(cf.back()[0].loc == 1);  // could not enter the wall at cell 2
}

int main() {
    test_step();
    test_replay_agent();
    test_intervene();
    test_step_fleet();
    test_replay_fleet();
    test_intervene_fleet();
    test_realized_tasks();
    test_walls();
    return 0;
}
