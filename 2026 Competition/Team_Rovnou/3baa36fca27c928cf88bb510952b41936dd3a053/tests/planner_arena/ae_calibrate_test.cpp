// AE-0 RED-first tests (docs/ANNEAL_EXEC_PLAN.md §2 AE-0). ae_calibrate.h is a
// thin adapter over the frozen arena engine (arena_types.h/arena_sim.h/
// arena_grid.h): it does not reimplement multi-tick/conflict physics, only
// (a) a MovingAI .map loader (the real competition benchmark format, which
// arena_grid::parse_grid does not read), (b) a Planner that replays one fixed
// already-decided joint plan for exactly one window, and (c) the oracle
// calibration primitives (potential term, Pearson corr) R-2 needs.
//
//   ae_calibrate_test <real_maze_map_path>
//
// Build with -UNDEBUG so asserts stay live in release configs.
#include <cassert>
#include <cmath>
#include <string>
#include <vector>

#include "../../tests/planner_arena/arena_maps.h"
#include "../../tests/planner_arena/arena_types.h"
#include "ae_calibrate.h"

using arena::Action;

// t1: MovingAI .map format (header "type/height/width/map" + rows) parses
// into the same arena::Grid the frozen engine consumes -- distinct from
// arena_grid::parse_grid, which reads the arena's own header-less format.
static void test_parse_movingai_map() {
    const std::string text =
        "type octile\n"
        "height 3\n"
        "width 4\n"
        "map\n"
        "@@@@\n"
        ".@..\n"
        "....\n";
    arena::Grid g = ae::parse_movingai_map(text);
    assert(g.rows == 3);
    assert(g.cols == 4);
    assert(!g.walkable(g.index(0, 0)));  // row0 all walls
    assert(!g.walkable(g.index(0, 3)));
    assert(g.walkable(g.index(1, 0)));   // '.' at row1 col0
    assert(!g.walkable(g.index(1, 1)));  // '@' at row1 col1
    assert(g.walkable(g.index(1, 2)));
    assert(g.walkable(g.index(2, 0)));
    assert(g.walkable(g.index(2, 3)));
}

// t2: load the real shipped maze map by path and sanity-check its known
// header dimensions (32x32) and a hand-read wall/open cell from row0/row1.
static void test_load_real_maze_map(const std::string& path) {
    arena::Grid g = ae::load_movingai_map_file(path);
    assert(g.rows == 32);
    assert(g.cols == 32);
    assert(!g.walkable(g.index(0, 0)));  // row0 is a solid wall border
    assert(!g.walkable(g.index(1, 0))); // row1 = "@..@..@....." -> col0 '@'
    assert(g.walkable(g.index(1, 1)));  // col1 '.'
    assert(g.walkable(g.index(1, 2)));  // col2 '.'
    assert(!g.walkable(g.index(1, 3))); // col3 '@'
}

// t3: FixedPlanReplayer replays a fixed, already-decided joint plan through
// the real multi-tick/conflict engine (arena::run_sim) for exactly one
// window -- the "T3-C executor replay" AE's E(plan) evaluates. One agent, an
// 8x8 open grid, max_counter=3: two committed FW steps (6 ticks) should move
// the agent from cell 0 two cells east and complete its errand there.
static void test_fixed_plan_replayer_single_agent() {
    arena::Grid g = arena::make_instance_grid("open8");  // 8x8, cols=8
    std::vector<arena::AgentState> start(1);
    start[0].loc = 0;
    start[0].ori = 0;  // east
    std::vector<std::vector<Action>> committed = {{Action::FW, Action::FW}};
    std::vector<int> goals = {2};  // reached exactly when the 2nd FW lands
    const int max_counter = 3;
    const int window_ticks = 2 * max_counter;  // 6: exactly covers both steps

    arena::RunTrace tr = ae::replay_candidate(g, start, committed, goals,
                                              max_counter, window_ticks,
                                              /*seed=*/1);
    assert(tr.final_states.size() == 1);
    assert(tr.final_states[0].loc == 2);   // moved 0 -> 1 -> 2
    assert(tr.fw_done == 2);
    assert(tr.rot_done == 0);
    assert(tr.errands_done == 1);          // goal reached inside the window
    // Determinism: replaying the same fixed plan twice is byte-identical.
    arena::RunTrace tr2 = ae::replay_candidate(g, start, committed, goals,
                                               max_counter, window_ticks,
                                               /*seed=*/1);
    assert(tr2.final_states[0].loc == tr.final_states[0].loc);
    assert(tr2.errands_done == tr.errands_done);
}

// t4: a plan that does not reach the goal within the window scores zero
// completions -- the window must not "credit" motion beyond what actually
// lands (mid-action ticks must not appear as arrived).
static void test_fixed_plan_replayer_incomplete_window() {
    arena::Grid g = arena::make_instance_grid("open8");
    std::vector<arena::AgentState> start(1);
    start[0].loc = 0;
    start[0].ori = 0;
    std::vector<std::vector<Action>> committed = {{Action::FW, Action::FW}};
    std::vector<int> goals = {2};
    const int max_counter = 3;
    // Only 4 of the 6 ticks needed: the 2nd FW is still mid-flight at cutoff.
    arena::RunTrace tr = ae::replay_candidate(g, start, committed, goals,
                                              max_counter, /*window_ticks=*/4,
                                              /*seed=*/1);
    assert(tr.final_states[0].loc == 1);  // 1st FW landed, 2nd still in flight
    assert(tr.errands_done == 0);
}

// t4b (bug regression): once an agent reaches its single window goal with
// ticks still remaining in the window, it must NOT keep re-completing the
// same errand every subsequent tick while it idles there. AE's window has
// exactly one target errand per agent (§1.1: look-ahead beyond the window is
// out of scope) -- a naive lifelong task source that reissues the identical
// goal on refill would double the completions every idle tick after arrival.
static void test_fixed_plan_replayer_no_repeat_completion_after_arrival() {
    arena::Grid g = arena::make_instance_grid("open8");
    std::vector<arena::AgentState> start(1);
    start[0].loc = 0;
    start[0].ori = 0;
    std::vector<std::vector<Action>> committed = {{Action::FW, Action::FW}};
    std::vector<int> goals = {2};
    const int max_counter = 3;
    // Double the ticks actually needed (6): the agent reaches goal at tick6
    // and then idles at that cell for 6 more ticks with no further committed
    // ops -- errands_done must stay at exactly 1, not accumulate per idle tick.
    arena::RunTrace tr = ae::replay_candidate(g, start, committed, goals,
                                              max_counter, /*window_ticks=*/12,
                                              /*seed=*/1);
    assert(tr.final_states[0].loc == 2);
    assert(tr.errands_done == 1);
}

// t4c (delay counterfactual, room TPG x delay experiment): replay_candidate
// accepts an OPTIONAL delay model (arena bernoulli events x uniform
// durations); the defaults keep every existing caller byte-identical. With
// delay_p=1 the agent is re-delayed every tick and never completes; the
// no-delay path on the same inputs still completes -- the difference IS the
// pure delay+conflict cost the counterfactual measures (the arena has no
// TPG, so real-vs-replay residual isolates TPG amplification).
static void test_replay_candidate_delay_model() {
    arena::Grid g = arena::make_instance_grid("open8");
    std::vector<arena::AgentState> start(1);
    start[0].loc = 0;
    start[0].ori = 0;
    std::vector<std::vector<Action>> committed = {{Action::FW, Action::FW}};
    std::vector<int> goals = {2};
    arena::RunTrace off = ae::replay_candidate(g, start, committed, goals,
                                               3, 6, /*seed=*/1);
    assert(off.errands_done == 1);
    arena::RunTrace on = ae::replay_candidate(g, start, committed, goals,
                                              3, 6, /*seed=*/1,
                                              /*delay_p=*/1.0,
                                              /*delay_dur_lo=*/3,
                                              /*delay_dur_hi=*/3);
    assert(on.errands_done == 0);  // permanently delayed: never lands
    // determinism: same seed + same delay params -> same outcome.
    arena::RunTrace on2 = ae::replay_candidate(g, start, committed, goals,
                                               3, 6, 1, 1.0, 3, 3);
    assert(on2.errands_done == on.errands_done);
}

// t5: window_potential -- oracle cell-distance progress made this window.
// open8 is a straight 8-wide row-major grid: loc0 -> loc5 is 5 cells east.
static void test_window_potential() {
    arena::Grid g = arena::make_instance_grid("open8");
    std::vector<arena::AgentState> start(1), end(1);
    start[0].loc = 0;
    end[0].loc = 2;  // advanced 2 cells toward the goal
    std::vector<int> goals = {5};
    const double pot = ae::window_potential(g, start, end, goals);
    assert(std::abs(pot - 2.0) < 1e-9);  // dist(0,5)=5, dist(2,5)=3, progress=2

    // no motion -> zero potential.
    std::vector<arena::AgentState> same = start;
    assert(std::abs(ae::window_potential(g, start, same, goals)) < 1e-9);

    // no task (goal -1) -> excluded, contributes nothing.
    std::vector<int> no_goal = {-1};
    assert(std::abs(ae::window_potential(g, start, end, no_goal)) < 1e-9);
}

// t6: replay_score combines completions + lambda*potential; lambda=0 must
// isolate the completions-only term (R-3's degeneracy ablation needs both in
// isolation).
static void test_replay_score() {
    arena::RunTrace tr;
    tr.errands_done = 3;
    assert(std::abs(ae::replay_score(tr, /*potential=*/10.0, /*lambda=*/0.0) - 3.0) < 1e-9);
    assert(std::abs(ae::replay_score(tr, /*potential=*/10.0, /*lambda=*/0.5) - 8.0) < 1e-9);
}

// t7: Pearson correlation on known series -- exact +1 / -1 / degenerate 0.
static void test_pearson_corr() {
    std::vector<double> x = {1, 2, 3, 4};
    std::vector<double> y_pos = {2, 4, 6, 8};   // perfectly linear, positive
    std::vector<double> y_neg = {8, 6, 4, 2};   // perfectly linear, negative
    std::vector<double> y_flat = {5, 5, 5, 5};  // zero variance: degenerate
    assert(std::abs(ae::pearson_corr(x, y_pos) - 1.0) < 1e-9);
    assert(std::abs(ae::pearson_corr(x, y_neg) - (-1.0)) < 1e-9);
    assert(ae::pearson_corr(x, y_flat) == 0.0);
    assert(ae::pearson_corr({}, {}) == 0.0);      // too few points: degenerate
    assert(ae::pearson_corr({1.0}, {1.0}) == 0.0);
}

// t8: derive_action -- pose-diff classifier (mirrors tools/replayer's
// derive(), retargeted to arena::Action; that function is `static` inside
// replay_main.cpp and not exported, so a tiny, independently-typed
// equivalent here is not a logic duplication across binaries).
static void test_derive_action() {
    assert(ae::derive_action(/*loc_a=*/0, /*ori_a=*/0, /*loc_b=*/1, /*ori_b=*/0)
           == Action::FW);
    assert(ae::derive_action(0, 0, 0, 1) == Action::CR);
    assert(ae::derive_action(0, 0, 0, 3) == Action::CCR);
    assert(ae::derive_action(0, 0, 0, 0) == Action::W);
}

// t9: reconstruct_committed_steps -- group raw per-tick recordings (R-2's
// input: a real [TRACE] exec-layer capture) into the committed-action-per-
// rollout-step sequence a candidate plan is expressed in. counter==0 marks a
// fresh decision tick (State invariant: current_action==NA iff counter==0);
// a run of counter>0 ticks is one still-in-flight FW/CR/CCR, NOT a chain of
// separate waits -- this is exactly the ambiguity R-1's forward-expansion
// model must resolve to replay a real run faithfully.
static void test_reconstruct_committed_steps() {
    // Agent holds at loc0 for 2 ticks (counter ramps 0,1) then completes an
    // FW to loc1 on tick2 (counter resets to 0): ONE committed FW step, not
    // three separate ticks.
    std::vector<ae::TickRecord> ramp = {
        {0, 0, 0, 0, -1},
        {1, 0, 0, 1, -1},
        {2, 1, 0, 0, -1},
    };
    std::vector<ae::CommittedStep> steps = ae::reconstruct_committed_steps(ramp);
    assert(steps.size() == 1);
    assert(steps[0].action == Action::FW);
    assert(steps[0].tick_start == 0);
    assert(steps[0].tick_end == 2);

    // Two standalone 1-tick waits (counter stays 0 throughout, no motion):
    // TWO committed W steps, not one 2-tick step.
    std::vector<ae::TickRecord> waits = {
        {0, 5, 0, 0, -1},
        {1, 5, 0, 0, -1},
        {2, 5, 0, 0, -1},
    };
    std::vector<ae::CommittedStep> wsteps = ae::reconstruct_committed_steps(waits);
    assert(wsteps.size() == 2);
    assert(wsteps[0].action == Action::W && wsteps[0].tick_start == 0 && wsteps[0].tick_end == 1);
    assert(wsteps[1].action == Action::W && wsteps[1].tick_start == 1 && wsteps[1].tick_end == 2);
}

// t10: completion_ticks -- detect the ARRIVAL tick. Ground truth from a real
// LORR_TRACE_OUT capture (maze, agent0): the scheduler/task-manager advances
// goal_locations WITHIN THE SAME TICK the agent arrives -- tick6 of the real
// trace shows loc==973(the OLD goal) and goal==770(the NEW one) together, not
// goal==973 as a naive "loc==current goal" check would assume. The only
// signal that survives is "this tick's location equals LAST tick's goal, and
// the goal just changed" -- checking cur.loc==cur.goal (as tempting as it
// looks) would never fire, since goal has already flipped by the time this
// tick's sample is taken.
static void test_completion_ticks() {
    std::vector<ae::TickRecord> ticks = {
        {0, 0, 0, 0, /*goal=*/2},
        {1, 1, 0, 0, /*goal=*/2},
        {2, 2, 0, 0, /*goal=*/5},   // arrival: loc reaches the OLD goal (2),
                                    // and the goal has already advanced to 5
        {3, 2, 0, 0, /*goal=*/5},   // still parked at 2, now pursuing 5: no
                                    // second completion
        {4, 4, 0, 0, /*goal=*/5},
        {5, 5, 0, 0, /*goal=*/-1},  // 2nd arrival: reaches 5, no further task
    };
    std::vector<int> ev = ae::completion_ticks(ticks);
    assert(ev.size() == 2);
    assert(ev[0] == 2);
    assert(ev[1] == 5);
    assert(ae::count_in_window(ev, 0, 2) == 1);
    assert(ae::count_in_window(ev, 3, 4) == 0);
    assert(ae::count_in_window(ev, 0, 5) == 2);
}

// t11: coalesce_wait_steps -- the real framework strips W from staged plans
// (waits are EMERGENT vetoed/blocked ticks), while the arena charges every
// committed W a full max_counter ticks (arena_types.h sec. 3). Feeding
// per-tick recorded Ws therefore time-dilates the replay ~max_counter-fold
// per stall tick. Idle runs must round to the NEAREST whole step: sub-step
// stalls are dropped (the replay's own conflict model re-derives them),
// full-step holds survive.
static void test_coalesce_wait_steps() {
    using ae::CommittedStep;
    auto W = [](int s, int e) {
        CommittedStep c; c.action = Action::W; c.tick_start = s; c.tick_end = e; return c;
    };
    auto F = [](int s, int e) {
        CommittedStep c; c.action = Action::FW; c.tick_start = s; c.tick_end = e; return c;
    };
    // one 1-tick stall between FWs at M=3: emergent -> dropped entirely.
    std::vector<CommittedStep> out1 =
        ae::coalesce_wait_steps({F(0, 3), W(3, 4), F(4, 7)}, 3);
    assert(out1.size() == 2);
    assert(out1[0].action == Action::FW && out1[1].action == Action::FW);
    // a full-step (3-tick) idle run is exactly one committed W op.
    std::vector<CommittedStep> out2 =
        ae::coalesce_wait_steps({F(0, 3), W(3, 4), W(4, 5), W(5, 6), F(6, 9)}, 3);
    assert(out2.size() == 3);
    assert(out2[1].action == Action::W);
    assert(out2[1].tick_start == 3 && out2[1].tick_end == 6);
    // rounding: 2 ticks -> 1 op, 5 ticks -> 2 ops.
    assert(ae::coalesce_wait_steps({W(0, 1), W(1, 2)}, 3).size() == 1);
    assert(ae::coalesce_wait_steps(
               {W(0, 1), W(1, 2), W(2, 3), W(3, 4), W(4, 5)}, 3).size() == 2);
    // non-W steps pass through untouched.
    assert(ae::coalesce_wait_steps({F(0, 3), F(3, 6)}, 3).size() == 2);
}

// t12: window_potential_rot -- rotation-aware (loc, ori) potential via the
// existing arena::rot_lb_table_to_goal oracle. Orientation is a PERSISTENT
// dimension (it survives the window boundary); the plain BFS potential is
// blind to it. Turning to face the goal must register as progress.
static void test_window_potential_rot() {
    arena::Grid g = arena::make_instance_grid("open8");
    std::vector<arena::AgentState> start(1), end(1);
    start[0].loc = 0; start[0].ori = 2;  // facing W; goal is 2 cells east
    end[0].loc = 0;   end[0].ori = 0;    // turned to face E, not yet moved
    std::vector<int> goals = {2};
    // rot lb: (0,W)->cell2 = 2 turns + 2 FW = 4 steps; (0,E)->cell2 = 2.
    assert(std::abs(ae::window_potential_rot(g, start, end, goals) - 2.0) < 1e-9);
    // the plain BFS potential sees zero progress on the same transition.
    assert(std::abs(ae::window_potential(g, start, end, goals)) < 1e-9);
    // no-task agents contribute nothing.
    std::vector<int> no_goal = {-1};
    assert(std::abs(ae::window_potential_rot(g, start, end, no_goal)) < 1e-9);
}

// t13: spearman_corr -- rank correlation for the zero-heavy completion
// counts (robustness companion to pearson). Average ranks on ties.
static void test_spearman_corr() {
    std::vector<double> x = {1, 2, 3, 4};
    std::vector<double> y_exp = {1, 10, 100, 1000};   // monotone, nonlinear
    assert(std::abs(ae::spearman_corr(x, y_exp) - 1.0) < 1e-9);
    assert(ae::pearson_corr(x, y_exp) < 1.0);         // pearson penalized
    std::vector<double> y_dec = {1000, 100, 10, 1};
    assert(std::abs(ae::spearman_corr(x, y_dec) + 1.0) < 1e-9);
    std::vector<double> y_flat = {5, 5, 5, 5};        // all-tied: degenerate
    assert(ae::spearman_corr(x, y_flat) == 0.0);
    assert(ae::spearman_corr({}, {}) == 0.0);
}

int main(int argc, char** argv) {
    test_parse_movingai_map();
    test_fixed_plan_replayer_single_agent();
    test_fixed_plan_replayer_incomplete_window();
    test_fixed_plan_replayer_no_repeat_completion_after_arrival();
    test_replay_candidate_delay_model();
    test_window_potential();
    test_replay_score();
    test_pearson_corr();
    test_derive_action();
    test_reconstruct_committed_steps();
    test_completion_ticks();
    test_coalesce_wait_steps();
    test_window_potential_rot();
    test_spearman_corr();
    if (argc >= 2) test_load_real_maze_map(argv[1]);
    return 0;
}
