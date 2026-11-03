// RED-first tests for the LivePibt plan counters (PR-F1).
//
// `moved` used to count FORWARD actions across the whole 4-step horizon. The
// framework replans every ~10 ticks and each action costs 3 ticks, so the tail
// of the horizon is thrown away: on maze the log read `moved=42` for 300
// consecutive plan calls while the executor received ZERO forward actions in
// the same window. Sum over a 3000-tick maze run: moved=15,996 vs 3,617 forward
// actions actually emitted (4.42x). A livelocked fleet looked alive.
//
// So the counters must separate:
//   committed_moves  -- forwards at step 0, the ONLY step guaranteed to execute
//   planned_moves    -- forwards over the horizon (the old `moved`)
// and must expose the two livelock signatures directly:
//   frozen_agents      -- active agents whose entire horizon is W
//   rotate_oscillation -- active agents that rotate one way and back again
//                         (maze: `C 3, R 3, W 4` repeated for 300 ticks, with
//                          position AND orientation identical 400 ticks later)
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

#include "../core/grid.h"
#include "../fast/goal_heuristic.h"
#include "../fast/live_pibt.h"

using namespace rovnou;

namespace {

Grid parse(const std::string& body) {
    Grid g;
    assert(Grid::parse(body, g));
    return g;
}

using Row = std::vector<ActionKind>;
constexpr ActionKind W = ActionKind::kWait;
constexpr ActionKind F = ActionKind::kForward;
constexpr ActionKind R = ActionKind::kRotateClockwise;
constexpr ActionKind C = ActionKind::kRotateCounterClockwise;

// ---------------------------------------------------------------------------
// The pure summariser: hand-built action arrays, no planner involved.
void committed_counts_only_step_zero_forwards() {
    const std::vector<Row> a = {{F, F, F, F}, {W, F, F, F}, {R, F, F, F}};
    const std::vector<char> active(3, 1);
    const LivePibt::Counters c = LivePibt::summarize(a, active);
    assert(c.committed_moves == 1);  // only agent 0 moves on the executed step
    assert(c.planned_moves == 10);   // 4 + 3 + 3 over the horizon
    assert(c.planned_moves >= c.committed_moves);
}

void frozen_agents_are_active_all_wait_agents() {
    const std::vector<Row> a = {{W, W, W, W}, {W, W, W, W}, {W, F, W, W}};
    const std::vector<char> active = {1, 0, 1};  // agent 1 is parked, not frozen
    const LivePibt::Counters c = LivePibt::summarize(a, active);
    assert(c.frozen_agents == 1);
    assert(c.committed_moves == 0);
}

void rotate_oscillation_detects_rotate_and_undo() {
    // The exact maze signature: rotate CCW, rotate back CW, then wait -- the
    // agent ends where it started. "Both directions appear" is NOT the defect:
    // turning right, WALKING, then turning left is ordinary navigation. Only an
    // undo with no progress between the two turns wastes the 3-tick action.
    const std::vector<Row> a = {
        {C, R, W, W},  // undo, no progress in between -> oscillation
        {C, C, F, W},  // a committed half-turn, then a step -> fine
        {R, W, W, W},  // a single turn -> fine
        {C, F, R, W},  // turn, WALK, turn back -> legitimate navigation
        {R, W, C, W},  // undo across a wait, still no progress -> oscillation
    };
    const std::vector<char> active(5, 1);
    const LivePibt::Counters c = LivePibt::summarize(a, active);
    assert(c.rotate_oscillation == 2);
    assert(c.frozen_agents == 0);
}

void parked_agents_are_never_counted() {
    const std::vector<Row> a = {{W, W, W, W}, {C, R, W, W}};
    const std::vector<char> active(2, 0);
    const LivePibt::Counters c = LivePibt::summarize(a, active);
    assert(c.frozen_agents == 0 && c.rotate_oscillation == 0);
}

// ---------------------------------------------------------------------------
// End to end through plan(): the counters must be attached to the real plan.
void plan_separates_committed_from_planned() {
    const Grid g = parse("type o\nheight 1\nwidth 9\nmap\n.........\n");
    GoalHeuristic h(g);
    const std::vector<Cell> pos = {0}, goal = {8};
    const std::vector<char> active = {1};

    // Facing E (0) -- the agent walks on the executed step.
    LivePibt::Plan facing =
        LivePibt::plan(g, h, pos, {0}, goal, active, 4, 1 << 20);
    assert(facing.committed_moves == 1);
    assert(facing.planned_moves == 4);

    // Facing W (2) -- it must burn the executed step turning around, so the
    // forwards the old counter reported were pure fiction for that step.
    LivePibt::Plan away =
        LivePibt::plan(g, h, pos, {2}, goal, active, 4, 1 << 20);
    assert(away.committed_moves == 0);
    assert(away.planned_moves > 0);
    assert(away.planned_moves > away.committed_moves);
}

// The maze livelock in miniature: a 1-wide corridor whose head sits on its own
// goal. Nobody can push it, so the whole chain freezes -- and the counter must
// say so instead of reporting healthy motion.
void blocked_chain_reports_frozen_and_zero_committed() {
    const Grid g = parse("type o\nheight 1\nwidth 3\nmap\n...\n");
    GoalHeuristic h(g);
    const std::vector<Cell> pos = {0, 1, 2};
    const std::vector<Cell> goal = {0, 0, 0};  // head already home, others queue
    const std::vector<std::int8_t> ori = {2, 2, 2};  // all facing W
    const std::vector<char> active(3, 1);

    const LivePibt::Plan p =
        LivePibt::plan(g, h, pos, ori, goal, active, 4, 1 << 20);
    assert(p.committed_moves == 0 && "head blocks the corridor, nobody advances");
    assert(p.frozen_agents >= 2 && "the queue behind the head is frozen");
    // The old counter's failure mode, pinned: whatever the horizon dreams up,
    // it must never be read as executed motion.
    assert(p.planned_moves >= p.committed_moves);
}

// The executor realises moves SEQUENTIALLY through a TPG: it can only start a
// chain whose head enters a currently EMPTY cell, and it deletes every staged
// action it cannot execute (default_executor.cpp `resize(action_index)`). A
// simultaneous-move plan made only of cycles has no head, so 100% of its
// forwards are deleted -- measured on maze: FW_kept=0, FW_deleted=42,
// empty_queue_after=37/40, on every plan call, forever.
void swap_is_already_forbidden_but_a_cycle_is_not() {
    // A 2-swap is caught (movers==0). A 4-cycle is NOT: PIBT emits four
    // forwards, none of which the sequential executor can start.
    {
        const Grid g = parse("type o\nheight 1\nwidth 2\nmap\n..\n");
        GoalHeuristic h(g);
        const LivePibt::Plan p = LivePibt::plan(g, h, {0, 1}, {0, 2}, {1, 0},
                                                {1, 1}, 4, 1 << 20);
        assert(p.step0_movers == 0 && "swap is already refused");
    }
    {
        const Grid g = parse("type o\nheight 2\nwidth 2\nmap\n..\n..\n");
        GoalHeuristic h(g);
        // 0->1 (E), 1->3 (S), 3->2 (W), 2->0 (N): a rotation with no head.
        const LivePibt::Plan p = LivePibt::plan(
            g, h, {0, 1, 3, 2}, {0, 1, 2, 3}, {1, 3, 2, 0}, {1, 1, 1, 1}, 4,
            1 << 20);
        assert(p.step0_movers == 4);
        assert(p.step0_head_movers == 0 &&
               "a pure cycle: the executor deletes every one of these forwards");
        assert(p.moved == 4 && "...yet the planner reports four committed moves");
    }
}

void chain_with_an_empty_target_has_a_head() {
    const Grid g = parse("type o\nheight 1\nwidth 3\nmap\n...\n");
    GoalHeuristic h(g);
    const LivePibt::Plan p =
        LivePibt::plan(g, h, {0, 1}, {0, 0}, {2, 2}, {1, 1}, 4, 1 << 20);
    assert(p.step0_movers == 2);
    assert(p.step0_head_movers == 1 && "the leader enters an empty cell");
}

// ---------------------------------------------------------------------------
// PR-F3: the executor-compatible step filter. Keep only movers that can reach an
// EMPTY cell by following the chain of movers. A cycle has no such cell, and so
// does every chain that feeds into one -- the executor cannot start any of them
// and deletes the whole staged tail.
LivePibt::Plan plan_exec_compat(const Grid& g, GoalHeuristic& h,
                        const std::vector<Cell>& pos,
                        const std::vector<std::int8_t>& ori,
                        const std::vector<Cell>& goal,
                        const std::vector<char>& active) {
    return LivePibt::plan(g, h, pos, ori, goal, active, 4, 1 << 20, nullptr,
                          /*exec_compatible=*/true);
}

void exec_compat_demotes_a_pure_cycle() {
    const Grid g = parse("type o\nheight 2\nwidth 2\nmap\n..\n..\n");
    GoalHeuristic h(g);
    const LivePibt::Plan p =
        plan_exec_compat(g, h, {0, 1, 3, 2}, {0, 1, 2, 3}, {1, 3, 2, 0}, {1, 1, 1, 1});
    assert(p.step0_movers == 0 && "a headless cycle must not be emitted");
    assert(p.moved == 0);
}

void exec_compat_keeps_a_chain_with_a_head() {
    const Grid g = parse("type o\nheight 1\nwidth 3\nmap\n...\n");
    GoalHeuristic h(g);
    const LivePibt::Plan p = plan_exec_compat(g, h, {0, 1}, {0, 0}, {2, 2}, {1, 1});
    assert(p.step0_movers == 2 && p.step0_head_movers == 1);
    assert(p.moved == 2 && "the executable chain survives untouched");
}

// A tail feeding a cycle inherits the cycle's fate: the executor can never
// start it either, so emitting it only produces deletions.
void exec_compat_demotes_a_tail_that_feeds_a_cycle() {
    //   0 1 2      3-cycle over {1,2,5}? build a 2x3 loop with a feeder at 0.
    //   3 4 5
    const Grid g = parse("type o\nheight 2\nwidth 3\nmap\n...\n...\n");
    GoalHeuristic h(g);
    // cycle: 1->2 (E), 2->5 (S), 5->4 (W), 4->1 (N). feeder: 0->1 (E).
    const std::vector<Cell> pos = {1, 2, 5, 4, 0};
    const std::vector<std::int8_t> ori = {0, 1, 2, 3, 0};
    const std::vector<Cell> goal = {2, 5, 4, 1, 1};
    const std::vector<char> active(5, 1);

    const LivePibt::Plan off =
        LivePibt::plan(g, h, pos, ori, goal, active, 4, 1 << 20);
    assert(off.step0_movers >= 4 && off.step0_head_movers == 0);

    const LivePibt::Plan on = plan_exec_compat(g, h, pos, ori, goal, active);
    assert(on.step0_movers == 0 && "cycle AND its feeder are unexecutable");
}

// The invariant the executor needs: if we emit any move, at least one of them
// can actually start.
void exec_compat_guarantees_a_head_whenever_it_moves() {
    const Grid g = parse("type o\nheight 2\nwidth 3\nmap\n...\n...\n");
    GoalHeuristic h(g);
    // a cycle over {1,2,5,4} plus an independent walker 3->0 (N, cell 0 empty).
    const std::vector<Cell> pos = {1, 2, 5, 4, 3};
    const std::vector<std::int8_t> ori = {0, 1, 2, 3, 3};
    const std::vector<Cell> goal = {2, 5, 4, 1, 0};
    const std::vector<char> active(5, 1);

    const LivePibt::Plan p = plan_exec_compat(g, h, pos, ori, goal, active);
    assert(p.step0_movers >= 1 && "the independent walker survives");
    assert(p.step0_head_movers >= 1);
    assert(p.step0_movers > 0 ? p.step0_head_movers > 0 : true);
}

// ---------------------------------------------------------------------------
// PR-F4: rotation INTENT COMMIT. `step_once` re-samples the target cell every
// horizon step, so a 3-tick turn started toward one cell is abandoned for
// another before it completes and the agent idles in place. Once a turn starts,
// its target orientation is committed until reached.
//
// The e2e effect is freeze reduction, NOT less rotation: maze idle windows
// 422 -> 97 while rot_ticks/F_ticks rose 0.333 -> 0.422. `rotate_oscillation`
// is therefore a diagnostic, not a gate.
LivePibt::Plan plan_rot(const Grid& g, GoalHeuristic& h,
                        const std::vector<Cell>& pos,
                        const std::vector<std::int8_t>& ori,
                        const std::vector<Cell>& goal,
                        const std::vector<char>& active, bool commit) {
    return LivePibt::plan(g, h, pos, ori, goal, active, 4, 1 << 20, nullptr,
                          /*exec_compatible=*/true, /*rot_commit=*/commit);
}

void committed_turn_never_reverses_before_it_completes() {
    // 1x9 corridor, agent facing W (2) with its goal to the E: a 180 turn.
    const Grid g = parse("type o\nheight 1\nwidth 9\nmap\n.........\n");
    GoalHeuristic h(g);
    const LivePibt::Plan p = plan_rot(g, h, {0}, {2}, {8}, {1}, true);
    bool cw = false, ccw = false;
    for (ActionKind k : p.actions[0]) {
        if (k == ActionKind::kRotateClockwise) cw = true;
        if (k == ActionKind::kRotateCounterClockwise) ccw = true;
    }
    assert(!(cw && ccw) && "a committed turn never reverses");
    assert(p.rotate_oscillation == 0);
}

// A 180 turn must be two turns the SAME way, then a forward -- never a turn
// and its undo.
void committed_half_turn_completes_then_walks() {
    const Grid g = parse("type o\nheight 1\nwidth 9\nmap\n.........\n");
    GoalHeuristic h(g);
    const LivePibt::Plan p = plan_rot(g, h, {0}, {2}, {8}, {1}, true);
    assert(p.actions[0][0] == p.actions[0][1] && "same direction twice");
    assert(p.actions[0][2] == ActionKind::kForward &&
           "the turn finished, so the agent walks");
    assert(p.planned_moves >= 2);
}

// A committed turn must not survive its own completion: once the agent faces
// the target it moves, it does not keep spinning.
void committed_turn_releases_once_facing() {
    const Grid g = parse("type o\nheight 1\nwidth 9\nmap\n.........\n");
    GoalHeuristic h(g);
    const LivePibt::Plan p = plan_rot(g, h, {0}, {0}, {8}, {1}, true);
    assert(p.actions[0][0] == ActionKind::kForward && "already facing: no turn");
    assert(p.rotate_oscillation == 0);
}

// ---------------------------------------------------------------------------
// PR-I: an executor-compatible HORIZON. The window simulation advances one
// action step at a time and a chain moves head-first: a follower cannot enter
// a cell until its occupant has vacated it. rovnou's simultaneous model walks
// the whole chain at every step, so steps 1..3 assume positions the executor
// can never reach -- measured on random-64-64-10, rovnou loses 15,514 forwards
// to BLOCKING vs dp_fork's 8,073, while window-exhaustion losses are the same
// (5,920 vs 6,940). Only an agent whose target is EMPTY this step may move.
void head_only_moves_a_chain_one_agent_per_step() {
    const Grid g = parse("type o\nheight 1\nwidth 5\nmap\n.....\n");
    GoalHeuristic h(g);
    const std::vector<Cell> pos = {0, 1};   // agent 1 leads, agent 0 follows
    const std::vector<Cell> goal = {4, 4};
    const std::vector<std::int8_t> ori = {0, 0};
    const std::vector<char> active(2, 1);

    // Simultaneous model: both step forward at step 0 (a train).
    const LivePibt::Plan train =
        LivePibt::plan(g, h, pos, ori, goal, active, 4, 1 << 20);
    assert(train.actions[0][0] == ActionKind::kForward);
    assert(train.actions[1][0] == ActionKind::kForward);

    // Executor-compatible: only the head enters an empty cell this step; the
    // follower waits, then walks once the cell is free.
    const LivePibt::Plan seq =
        LivePibt::plan(g, h, pos, ori, goal, active, 4, 1 << 20, nullptr, true,
                       false, /*head_only=*/true);
    assert(seq.actions[1][0] == ActionKind::kForward && "the head goes");
    assert(seq.actions[0][0] == ActionKind::kWait && "the follower waits a step");
    assert(seq.actions[0][1] == ActionKind::kForward && "...then it walks");
    assert(seq.step0_head_movers == 1 && seq.step0_movers == 1);
}

void head_only_still_lets_an_unblocked_agent_run() {
    const Grid g = parse("type o\nheight 1\nwidth 5\nmap\n.....\n");
    GoalHeuristic h(g);
    const LivePibt::Plan p = LivePibt::plan(g, h, {0}, {0}, {4}, {1}, 4,
                                            1 << 20, nullptr, true, false, true);
    for (int s = 0; s < 4; ++s) assert(p.actions[0][s] == ActionKind::kForward);
    assert(p.planned_moves == 4);
}

// A cycle has no empty target at all, so head-only refuses it for free.
void head_only_subsumes_the_cycle_refusal() {
    const Grid g = parse("type o\nheight 2\nwidth 2\nmap\n..\n..\n");
    GoalHeuristic h(g);
    const LivePibt::Plan p =
        LivePibt::plan(g, h, {0, 1, 3, 2}, {0, 1, 2, 3}, {1, 3, 2, 0},
                       {1, 1, 1, 1}, 4, 1 << 20, nullptr, true, false, true);
    assert(p.step0_movers == 0 && p.moved == 0);
}

// ---------------------------------------------------------------------------
// PR-J: a turn costs what a step costs. `h` scored a candidate as
// `distance * 4 + turns`, so a quarter-turn was worth a quarter of a cell --
// but a turn and a forward BOTH cost `agentCounter` (3) ticks. PIBT therefore
// picked cells behind the agent over cells in front of it, and 22.9% of its
// decisions died in the facing filter (measured: pibt_wants 361 -> movers 278).
void a_turn_costs_as_much_as_a_step() {
    // Agent at (1,1) facing E. Goal is BEHIND it at (1,0): one cell away but a
    // half-turn (2 quarter-turns). Straight ahead (1,2) is 2 cells from goal.
    Grid g;
    assert(Grid::parse("type o\nheight 3\nwidth 3\nmap\n...\n...\n...\n", g));
    GoalHeuristic h(g);
    const std::vector<Cell> pos = {g.at(1, 1)};
    const std::vector<Cell> goal = {g.at(1, 0)};
    const std::vector<std::int8_t> ori = {0};  // facing E, away from the goal
    const std::vector<char> active(1, 1);

    // Legacy: the turn is a tie-break, so PIBT aims backwards and the agent
    // spends the executed step rotating.
    const LivePibt::Plan cheap =
        LivePibt::plan(g, h, pos, ori, goal, active, 4, 1 << 20);
    assert(cheap.actions[0][0] != ActionKind::kForward);

    // Priced: turning twice (6 ticks) to save one cell (3 ticks) is a loss, so
    // the agent must not be told to move onto a cell it cannot enter this step.
    const LivePibt::Plan priced =
        LivePibt::plan(g, h, pos, ori, goal, active, 4, 1 << 20, nullptr, true,
                       false, false, /*turn_cost=*/true);
    assert(priced.step0_pibt_wants <= cheap.step0_pibt_wants &&
           "pricing the turn cannot make PIBT want MORE unreachable cells");
}

// Facing the goal, nothing changes: the turn term is zero either way.
void turn_cost_is_inert_when_already_facing() {
    const Grid g = parse("type o\nheight 1\nwidth 9\nmap\n.........\n");
    GoalHeuristic h(g);
    const LivePibt::Plan off =
        LivePibt::plan(g, h, {0}, {0}, {8}, {1}, 4, 1 << 20);
    const LivePibt::Plan on = LivePibt::plan(g, h, {0}, {0}, {8}, {1}, 4,
                                             1 << 20, nullptr, false, false,
                                             false, true);
    assert(off.actions[0] == on.actions[0]);
    assert(on.planned_moves == 4);
}

}  // namespace

int main() {
    committed_counts_only_step_zero_forwards();
    frozen_agents_are_active_all_wait_agents();
    rotate_oscillation_detects_rotate_and_undo();
    parked_agents_are_never_counted();
    plan_separates_committed_from_planned();
    blocked_chain_reports_frozen_and_zero_committed();
    swap_is_already_forbidden_but_a_cycle_is_not();
    chain_with_an_empty_target_has_a_head();
    exec_compat_demotes_a_pure_cycle();
    exec_compat_keeps_a_chain_with_a_head();
    exec_compat_demotes_a_tail_that_feeds_a_cycle();
    exec_compat_guarantees_a_head_whenever_it_moves();
    committed_turn_never_reverses_before_it_completes();
    committed_half_turn_completes_then_walks();
    committed_turn_releases_once_facing();
    head_only_moves_a_chain_one_agent_per_step();
    head_only_still_lets_an_unblocked_agent_run();
    head_only_subsumes_the_cycle_refusal();
    a_turn_costs_as_much_as_a_step();
    turn_cost_is_inert_when_already_facing();
    std::puts("live_pibt_counters_test ok");
    return 0;
}
