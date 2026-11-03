// ATLAS P0 Truth: what the OFFICIAL simulator actually permits.
//
// This file asserts nothing about ATLAS. It pins `ActionModelWithRotate::step`
// itself, because three plans in this repository were written on top of a wrong
// model of it:
//
//   * "the execution contract is untouchable" -- false for the combined track;
//     `src/Executor.cpp` carries no extra restriction (Evaluation_Environment.md).
//   * "ActionModel forbids only vertex conflicts and swaps, so a multi-robot
//     cycle is legal" -- false; it runs an agent-ID-ordered DFS over
//     requested-vs-wait dependencies and VETOES cycles, forcing W.
//   * "a same-direction column must advance one robot per tick" -- false; the
//     simulator advances the whole column in one tick. The one-per-tick rule is
//     the EXECUTOR's, and the executor is ours to change.
//
// Every expectation below was read off the real simulator, not predicted. If the
// organizers change ActionModel, this file fails first and loudly.
#include <cassert>

#include "oracle.h"

using namespace atlas_test;

namespace {

constexpr int kCols = 6;
constexpr int kRows = 3;

// 3x6 open grid; cell id = row * 6 + col.
Grid open_grid() {
    return make_grid("......\n......\n......\n", kRows, kCols,
                     "/tmp/atlas_official_contract.map");
}

int accepted_forwards(const Decision& d) {
    int n = 0;
    for (Action a : d.decided) n += (a == Action::FW);
    return n;
}

int permitted_forwards(const std::vector<char>& go,
                       const std::vector<Action>& requested) {
    int n = 0;
    for (std::size_t i = 0; i < go.size(); ++i)
        n += (go[i] && requested[i] == Action::FW);
    return n;
}

// --- the headroom ---------------------------------------------------------- #

// A same-direction column advances ENTIRELY in one tick. Boxes stay edge
// adjacent (relative velocity zero), and touching is not overlap.
void a_train_advances_whole() {
    Grid g = open_grid();
    ActionModelWithRotate m(g, 1.0f);
    const std::vector<State> prev = {state_at(0, 0, 1), state_at(1, 0, 1),
                                     state_at(2, 0, 1)};
    const std::vector<Action> req(3, Action::FW);

    const Decision d = official_step(m, prev, req);
    assert(accepted_forwards(d) == 3);
    assert(d.next[0].location == 1 && d.next[1].location == 2 &&
           d.next[2].location == 3);

    // The tick-start occupancy rule -- what the executor applies -- lets exactly
    // the head move. Two of three legal forwards are thrown away every tick.
    const std::vector<char> go = next_cell_free_go(prev, req, kCols);
    assert(permitted_forwards(go, req) == 1);
}

// Multi-tick actions do not change this: mid-action the column is still rigid.
void a_train_advances_whole_mid_action() {
    Grid g = open_grid();
    ActionModelWithRotate m(g, 1.0f);
    const std::vector<State> prev = {
        state_midaction(0, 0, 3, Action::FW, 1),
        state_midaction(1, 0, 3, Action::FW, 1),
        state_midaction(2, 0, 3, Action::FW, 1)};
    const Decision d = official_step(m, prev, std::vector<Action>(3, Action::FW));
    assert(accepted_forwards(d) == 3);
}

// A leader PAUSED mid-forward is already 1/d of a cell out of the way, so its
// follower may enter. The executor blocks this too: the cell still "belongs" to
// the leader in a tick-start occupancy view.
void a_follower_may_enter_a_paused_leaders_cell() {
    Grid g = open_grid();
    ActionModelWithRotate m(g, 1.0f);
    const std::vector<State> prev = {state_midaction(1, 0, 3, Action::FW, 1),
                                     state_at(0, 0, 3)};
    const std::vector<Action> req = {Action::W, Action::FW};

    const Decision d = official_step(m, prev, req);
    assert(d.decided[0] == Action::W);
    assert(d.decided[1] == Action::FW);   // the follower advances

    const std::vector<char> go = next_cell_free_go(prev, req, kCols);
    assert(go[1] == 0);                   // ...and the executor refuses it
}

// --- what really is forbidden ---------------------------------------------- #

// A STATIONARY leader (delayed, parked, at its goal) does block its follower:
// relative velocity is nonzero and the boxes interpenetrate. This hold is
// geometry, not policy.
void a_frozen_leader_blocks_its_follower() {
    Grid g = open_grid();
    ActionModelWithRotate m(g, 1.0f);
    const Decision d = official_step(
        m, {state_at(0, 0, 1), state_at(1, 0, 1)}, {Action::FW, Action::W});
    assert(d.decided[0] == Action::W);
    assert(d.waited[0] == 1);
}

// Head-on swap: an occupancy-chain cycle. Both are vetoed to W.
void a_swap_is_vetoed_as_a_cycle() {
    Grid g = open_grid();
    ActionModelWithRotate m(g, 1.0f);
    const Decision d = official_step(
        m, {state_at(0, 0, 1), state_at(1, 2, 1)}, {Action::FW, Action::FW});
    assert(d.decided[0] == Action::W && d.decided[1] == Action::W);
    assert(d.chatter.find("occupancy-chain cycle") != std::string::npos);
}

// THE RETRACTION. A four-robot rotation around a 2x2 block is NOT legal. The
// resolver detects the cycle and forces every member to wait; geometrically the
// boxes clip at the corners anyway. "Certified simultaneous cycles" was a
// mechanism proposed against a simulator that does not exist.
void a_four_robot_cycle_is_vetoed() {
    Grid g = open_grid();
    ActionModelWithRotate m(g, 1.0f);
    const std::vector<State> prev = {state_at(0, 0, 1), state_at(1, 1, 1),
                                     state_at(7, 2, 1), state_at(6, 3, 1)};
    const Decision d = official_step(m, prev, std::vector<Action>(4, Action::FW));
    for (Action a : d.decided) assert(a == Action::W);
    assert(d.chatter.find("cycle") != std::string::npos);
}

// Two robots entering the same free cell from different directions: the DFS
// runs in AGENT-ID ORDER, so the lower id wins and the other waits. Any kernel
// that claims to predict the simulator must reproduce this tie-break.
void a_contested_cell_is_resolved_in_agent_id_order() {
    Grid g = open_grid();
    ActionModelWithRotate m(g, 1.0f);
    const std::vector<State> prev = {state_at(0, 0, 1), state_at(7, 3, 1)};
    const std::vector<Action> req = {Action::FW, Action::FW};

    const Decision d = official_step(m, prev, req);
    assert(d.decided[0] == Action::FW);
    assert(d.decided[1] == Action::W);

    // The tick-start occupancy rule sees the target as free for BOTH and would
    // permit an illegal pair. It is an approximation of `mcp`, not `mcp`: the
    // real executor serialises them through the plan's TPG visiting order.
    const std::vector<char> go = next_cell_free_go(prev, req, kCols);
    assert(go[0] == 1 && go[1] == 1);
}

// A perpendicular cross clips corners and is refused; again by agent id.
void a_perpendicular_cross_clips() {
    Grid g = open_grid();
    ActionModelWithRotate m(g, 1.0f);
    const Decision d = official_step(
        m, {state_at(0, 0, 1), state_at(6, 3, 1)}, {Action::FW, Action::FW});
    assert(d.decided[0] == Action::FW);
    assert(d.decided[1] == Action::W);
}

// Rotations never translate, so neighbours may rotate simultaneously.
void neighbours_may_rotate_together() {
    Grid g = open_grid();
    ActionModelWithRotate m(g, 1.0f);
    const Decision d = official_step(
        m, {state_at(0, 0, 3), state_at(1, 0, 3)}, {Action::CR, Action::CR});
    assert(d.decided[0] == Action::CR && d.decided[1] == Action::CR);
}

// A started action is committed: only W pauses it, any other command continues
// the in-progress action to completion.
void a_committed_action_cannot_be_replaced() {
    Grid g = open_grid();
    ActionModelWithRotate m(g, 1.0f);
    // Mid-CR (1 of 3 ticks done). Ask for FW; the simulator keeps rotating.
    const std::vector<State> prev = {state_midaction(0, 0, 3, Action::CR, 1)};
    const Decision d = official_step(m, prev, {Action::FW});
    assert(d.next[0].location == 0);              // did not move
    assert(d.next[0].current_action == Action::CR);
    assert(d.next[0].counter.count == 2);

    // W pauses it: the counter does not advance.
    ActionModelWithRotate m2(g, 1.0f);
    const Decision p = official_step(m2, prev, {Action::W});
    assert(p.next[0].counter.count == 1);
    assert(p.next[0].current_action == Action::CR);
}

}  // namespace

int main() {
    a_train_advances_whole();
    a_train_advances_whole_mid_action();
    a_follower_may_enter_a_paused_leaders_cell();
    a_frozen_leader_blocks_its_follower();
    a_swap_is_vetoed_as_a_cycle();
    a_four_robot_cycle_is_vetoed();
    a_contested_cell_is_resolved_in_agent_id_order();
    a_perpendicular_cross_clips();
    neighbours_may_rotate_together();
    a_committed_action_cannot_be_replaced();
    return 0;
}
