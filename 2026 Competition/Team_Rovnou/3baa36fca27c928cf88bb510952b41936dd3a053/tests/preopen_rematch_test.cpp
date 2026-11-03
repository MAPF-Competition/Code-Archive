// ============================================================================
// tests/preopen_rematch_test.cpp -- TDD RED lock for the maze/room pre-open
// errand rematch (docs/PREOPEN_REMATCH_SPEC.md §"Tests", author A3).
//
// Standalone g++ (mirrors tests/map_config_test.cpp mock style: hand-build a
// SharedEnvironment with env.rows/cols/map/num_of_agents/curr_states and
// env.task_pool[id]=Task{...}). It locks the PIN'd public API only:
//   dp_fork::preopen::PreopenRematch{ensure_init, rematch, externality_weight,
//     min_bottleneck_cells, candidate_k, switch_margin, tail_weight}
//   ::preopen_eligible(env)   (global free function, preopen_eligibility.h)
//
// Every assert carries a message and would FAIL if rematch() were a no-op
// (except #7, whose whole point is a no-op ON THE DEADLINE PATH -- so #7 pairs
// a valid-deadline control that DOES mutate with the expired-deadline run that
// must not). All maps/positions are hand-computed; BFS distance == Manhattan on
// the obstacle-free grids, and the corridor maps use length-3 bottlenecks so
// min_bottleneck_cells=3 makes them bottlenecks while the length-1 room corners
// are not. Deterministic, RNG-free.
// ============================================================================
#include <cassert>
#include <chrono>
#include <list>
#include <vector>

#include "../src/dp_fork/preopen_rematch.h"      // dp_fork::preopen::PreopenRematch
#include "../src/dp_fork/preopen_eligibility.h"  // ::preopen_eligible + ceilings

using dp_fork::preopen::PreopenRematch;

// ---- mock builders ---------------------------------------------------------

// Row-major cell index: loc = y*cols + x  (matches neighbors(): row=loc/cols).
static int L(int cols, int x, int y) { return y * cols + x; }

static SharedEnvironment make_open_env(int rows, int cols, int num_agents) {
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.num_of_agents = num_agents;
    env.map.assign(static_cast<std::size_t>(rows) * cols, 0);  // all walkable
    return env;
}

// Puts agent i at `loc` (orientation 0, timestep 0). Push in agent order.
static void put_agent(SharedEnvironment& env, int loc) {
    env.curr_states.push_back(State(loc, 0, 0));
}

// Unopened errand: idx_next_loc==0, t_completed<0, one pickup location.
static void add_unopened(SharedEnvironment& env, int id, int pickup) {
    Task t(id, std::list<int>{pickup}, /*t_revealed=*/0);
    t.idx_next_loc = 0;
    t.t_completed = -1;
    env.task_pool[id] = t;
}

// Opened errand: idx_next_loc>0 (framework-locked). Route runs current->l1.
static void add_opened(SharedEnvironment& env, int id, int l0, int l1) {
    Task t(id, std::list<int>{l0, l1}, /*t_revealed=*/0);
    t.idx_next_loc = 1;
    t.t_completed = -1;
    env.task_pool[id] = t;
}

// Framework-consumed errand as observed by the scheduler callback: every
// location is consumed, while t_completed has not yet propagated into the
// SharedEnvironment copy. The framework validator already considers it done.
static void add_completed(SharedEnvironment& env, int id, int pickup) {
    Task t(id, std::list<int>{pickup}, /*t_revealed=*/0);
    t.idx_next_loc = static_cast<int>(t.locations.size());
    t.t_completed = -1;
    env.task_pool[id] = t;
}

static TimePoint far_future() {
    return std::chrono::steady_clock::now() + std::chrono::hours(1);
}
static TimePoint already_expired() {
    return std::chrono::steady_clock::now() - std::chrono::hours(1);
}

// Two-room map joined by TWO parallel 1-wide length-3 corridors (top row y=2,
// bottom row y=6, both at x=4,5,6). Rooms: left x in {1,2,3}, right x in {7,8,9},
// both y in 1..7 (21 cells each). Used by behaviors #6/#9/#10.
static SharedEnvironment make_two_corridor_env(int num_agents) {
    const int rows = 9, cols = 11;
    const char* g[9] = {
        "###########",
        "#...###...#",
        "#.........#",   // TOP corridor row (x=4,5,6)
        "#...###...#",
        "#...###...#",
        "#...###...#",
        "#.........#",   // BOTTOM corridor row (x=4,5,6)
        "#...###...#",
        "###########",
    };
    SharedEnvironment env = make_open_env(rows, cols, num_agents);
    for (int y = 0; y < rows; ++y)
        for (int x = 0; x < cols; ++x)
            env.map[L(cols, x, y)] = (g[y][x] == '#') ? 1 : 0;
    return env;
}

// room-64-64-16 wall signature (replica of map_config_test make_wall_signature
// _env(true)): 23 long wall strokes -> has_room_wall_signature()==true.
static SharedEnvironment make_room_signature_env(int num_agents) {
    SharedEnvironment env = make_open_env(64, 64, num_agents);
    for (int x = 0; x < 64; ++x) {
        if (x == 8 || x == 24 || x == 40 || x == 56) continue;
        env.map[16 * 64 + x] = 1;
        env.map[32 * 64 + x] = 1;
        env.map[48 * 64 + x] = 1;
    }
    for (int y = 0; y < 64; ++y) {
        if (y == 8 || y == 24 || y == 40 || y == 56) continue;
        env.map[y * 64 + 16] = 1;
        env.map[y * 64 + 32] = 1;
        env.map[y * 64 + 48] = 1;
    }
    return env;
}

// ---- #1  Unopened-only: opened tasks are never collected/reassigned ---------
// agent1 holds an OPENED task whose remaining target sits 1 cell from agent0;
// agent0 (free) can ONLY receive the single UNOPENED task (dist 8). If opened
// tasks leaked into the candidate pool, greedy agent0 would grab the dist-1
// opened one -- so the assert both proves exclusion and that the holder keeps it.
static void test_unopened_only() {
    const int cols = 9;
    SharedEnvironment env = make_open_env(9, 9, 2);
    put_agent(env, L(cols, 4, 4));   // agent0 (free)
    put_agent(env, L(cols, 0, 4));   // agent1 (holds opened task)
    add_opened(env, /*id=*/50, L(cols, 0, 4), L(cols, 4, 3));  // remaining -> next to a0
    add_unopened(env, /*id=*/51, L(cols, 8, 8));               // the only real candidate

    std::vector<int> sched = {-1, 50};
    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.ensure_init(&env);
    pr.rematch(&env, sched, far_future());

    assert(sched[0] == 51 &&
           "#1 opened tasks are not candidates: free agent takes the unopened errand, not the closer opened one");
    assert(sched[1] == 50 &&
           "#1 opened-task holder is framework-locked and untouched by rematch");
}

// ---- #2  Free agents (task_id==-1) participate ------------------------------
static void test_free_agents_participate() {
    const int cols = 9;
    SharedEnvironment env = make_open_env(9, 9, 2);
    put_agent(env, L(cols, 1, 1));   // agent0
    put_agent(env, L(cols, 7, 7));   // agent1
    add_unopened(env, /*id=*/60, L(cols, 2, 1));  // 1 from a0
    add_unopened(env, /*id=*/61, L(cols, 6, 7));  // 1 from a1

    std::vector<int> sched = {-1, -1};
    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.ensure_init(&env);
    pr.rematch(&env, sched, far_future());

    assert(sched[0] != -1 && sched[1] != -1 &&
           "#2 both free agents are matched by the rematch");
    assert(sched[0] == 60 && sched[1] == 61 &&
           "#2 free agents receive their distance-optimal unopened errands");
}

// ---- #3  3-agent cyclic improvement only the joint Hungarian finds ----------
// Manhattan pickup matrix (all three agents individually nearest to t0=100):
//        t0(100) t1(101) t2(102)
//   a0      1       2       4
//   a1      1       4       2
//   a2      3       6       6
// Greedy-per-agent (order 0,1,2): a0->t0, a1->t2, a2->t1  = 1+2+6 = 9.
// Hungarian optimum: a0->t1, a1->t2, a2->t0 (a true 3-cycle) = 2+2+3 = 7 (unique).
// rematch cost = 1.25*pickup + const (single region) preserves this argmin.
static void test_three_agent_cyclic() {
    const int cols = 11;
    SharedEnvironment env = make_open_env(11, 11, 3);
    put_agent(env, L(cols, 4, 5));   // a0
    put_agent(env, L(cols, 6, 5));   // a1
    put_agent(env, L(cols, 5, 2));   // a2
    add_unopened(env, /*id=*/100, L(cols, 5, 5));  // t0
    add_unopened(env, /*id=*/101, L(cols, 2, 5));  // t1
    add_unopened(env, /*id=*/102, L(cols, 8, 5));  // t2

    std::vector<int> sched = {-1, -1, -1};
    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.ensure_init(&env);
    pr.rematch(&env, sched, far_future());

    assert(sched[0] == 101 && sched[1] == 102 && sched[2] == 100 &&
           "#3 Hungarian finds the joint 3-cycle optimum (cost 7) that greedy-per-agent (cost 9) misses");
}

// ---- #4  candidate_k limits a row to its k nearest (+current) ----------------
// Both agents are individually nearest to t0(30); t1(31) is the far task.
// With candidate_k=1, t1 is in NO agent's candidate window -> t1 stays unassigned.
// With candidate_k=2, t1 becomes a candidate -> it gets assigned. (24 is shipped.)
static void test_candidate_k_gate() {
    const int cols = 9;
    auto build = []() {
        SharedEnvironment env = make_open_env(9, 9, 2);
        put_agent(env, L(9, 2, 1));   // a0: d(t0)=1, d(t1)=5
        put_agent(env, L(9, 3, 1));   // a1: d(t0)=2, d(t1)=4
        add_unopened(env, 30, L(9, 1, 1));  // t0 (both agents' nearest)
        add_unopened(env, 31, L(9, 7, 1));  // t1 (the far task)
        return env;
    };
    (void)cols;

    {  // k=1: the far task t1 is excluded from every candidate window.
        SharedEnvironment env = build();
        std::vector<int> sched = {-1, -1};
        PreopenRematch pr;
        pr.min_bottleneck_cells = 3;
        pr.candidate_k = 1;
        pr.ensure_init(&env);
        pr.rematch(&env, sched, far_future());
        assert(sched[0] != 31 && sched[1] != 31 &&
               "#4 candidate_k=1: the far task (not in any k=1 window) is never assigned");
    }
    {  // k=2: t1 is now a candidate and gets matched.
        SharedEnvironment env = build();
        std::vector<int> sched = {-1, -1};
        PreopenRematch pr;
        pr.min_bottleneck_cells = 3;
        pr.candidate_k = 2;
        pr.ensure_init(&env);
        pr.rematch(&env, sched, far_future());
        assert((sched[0] == 31 || sched[1] == 31) &&
               "#4 candidate_k=2: widening the window admits the far task, which is now assigned");
    }
}

// ---- #5  Hysteresis: a switch pays +switch_margin (=4) -----------------------
// agent0 holds unopened T_old(20); T_new(21) is nearer. Cost = 1.25*pickup(+4 to
// switch). Keep(no margin) vs switch(+4): switch only when 1.25*(d_old-d_new) > 4.
static void test_hysteresis_switch_margin() {
    const int cols = 21;
    {  // improve by 1.25*(5-3)=2.5 (< 4) -> DO NOT switch, keep T_old.
        SharedEnvironment env = make_open_env(21, 21, 1);
        put_agent(env, L(cols, 10, 10));
        add_unopened(env, 20, L(cols, 10, 5));   // T_old: d=5
        add_unopened(env, 21, L(cols, 10, 7));   // T_new: d=3
        std::vector<int> sched = {20};
        PreopenRematch pr;
        pr.min_bottleneck_cells = 3;
        pr.switch_margin = 4.0;
        pr.ensure_init(&env);
        pr.rematch(&env, sched, far_future());
        assert(sched[0] == 20 &&
               "#5 a sub-margin improvement (2.5 < 4) does NOT switch off the current unopened task");
    }
    {  // improve by 1.25*(10-2)=10 (> 4) -> switch to T_new.
        SharedEnvironment env = make_open_env(21, 21, 1);
        put_agent(env, L(cols, 10, 10));
        add_unopened(env, 20, L(cols, 10, 0));   // T_old: d=10
        add_unopened(env, 21, L(cols, 10, 8));   // T_new: d=2
        std::vector<int> sched = {20};
        PreopenRematch pr;
        pr.min_bottleneck_cells = 3;
        pr.switch_margin = 4.0;
        pr.ensure_init(&env);
        pr.rematch(&env, sched, far_future());
        assert(sched[0] == 21 &&
               "#5 an over-margin improvement (10 > 4) DOES switch to the better unopened task");
    }
}

// ---- #6  Externality flips the choice via the 7.0*opposite head-on term ------
// One free agent S=(2,4); task A(id 10, pickup (8,2)) reaches the right room via
// the TOP corridor (dist 8); task B(id 11, pickup (8,7)) via the BOTTOM corridor
// (dist 9). Both cross exactly ONE length-3 bottleneck into the SAME (right)
// region -> identical base corridor + region cost. The ONLY difference is whether
// the background agent's OPENED task loads the TOP corridor with OPPOSING traffic.
//   * loaded (bg heads right->left through TOP): A gets 7.0*opposite*sqrt(3)
//     penalty -> S picks B.
//   * unloaded (bg stays inside the right room): tie broken by distance -> S picks
//     the nearer A.
// The flip A->B is caused solely by the opposing directional load.
static void test_externality_flips() {
    const int cols = 11;
    const int S     = L(cols, 2, 4);
    const int PA    = L(cols, 8, 2);
    const int PB    = L(cols, 8, 7);
    const int BG    = L(cols, 9, 2);
    const int DROP_LOADED   = L(cols, 1, 2);  // left room -> route crosses TOP r->l
    const int DROP_UNLOADED = L(cols, 9, 6);  // right room -> no corridor crossing

    {  // LOADED: opposing traffic in A's corridor -> S picks B.
        SharedEnvironment env = make_two_corridor_env(2);
        put_agent(env, S);    // agent0 (free candidate)
        put_agent(env, BG);   // agent1 (opened background task)
        add_unopened(env, 10, PA);
        add_unopened(env, 11, PB);
        add_opened(env, 99, BG, DROP_LOADED);
        std::vector<int> sched = {-1, 99};
        PreopenRematch pr;
        pr.min_bottleneck_cells = 3;
        pr.externality_weight = 0.25;
        pr.ensure_init(&env);
        pr.rematch(&env, sched, far_future());
        assert(sched[0] == 11 &&
               "#6 loading task A's corridor with OPPOSING traffic (7.0*opposite) makes S pick task B");
    }
    {  // UNLOADED: same map, background stays in-room -> S picks the nearer A.
        SharedEnvironment env = make_two_corridor_env(2);
        put_agent(env, S);
        put_agent(env, BG);
        add_unopened(env, 10, PA);
        add_unopened(env, 11, PB);
        add_opened(env, 99, BG, DROP_UNLOADED);
        std::vector<int> sched = {-1, 99};
        PreopenRematch pr;
        pr.min_bottleneck_cells = 3;
        pr.externality_weight = 0.25;
        pr.ensure_init(&env);
        pr.rematch(&env, sched, far_future());
        assert(sched[0] == 10 &&
               "#6 with no opposing load, S picks the nearer task A -- confirming the flip is the directional term");
    }
}

// ---- #7  Deadline atomicity: an expired endtime leaves sched byte-identical ---
// Uses the #5 over-margin switch case: a valid deadline flips T_old->T_new (the
// control), while an already-expired deadline must leave sched exactly as input.
static void test_deadline_atomicity() {
    const int cols = 21;
    SharedEnvironment env = make_open_env(21, 21, 1);
    put_agent(env, L(cols, 10, 10));
    add_unopened(env, 20, L(cols, 10, 0));   // T_old: d=10
    add_unopened(env, 21, L(cols, 10, 8));   // T_new: d=2
    const std::vector<int> input = {20};

    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.switch_margin = 4.0;
    pr.ensure_init(&env);

    std::vector<int> control = input;
    pr.rematch(&env, control, far_future());
    assert(control[0] == 21 &&
           "#7 control: a valid deadline performs the switch (so the no-op below is non-trivial)");

    std::vector<int> expired = input;
    pr.rematch(&env, expired, already_expired());
    assert(expired == input &&
           "#7 an already-expired endtime leaves sched byte-identical to the input (atomic all-or-nothing)");
}

// ---- #8  Signature gating via preopen_eligible ------------------------------
static void test_signature_gating() {
    {  // room signature + within ceilings -> eligible.
        SharedEnvironment env = make_room_signature_env(100);
        assert(preopen_eligible(&env) &&
               "#8 a room-signature map within the agent/cell ceilings is eligible");
    }
    {  // room signature but agents > 512 -> NOT eligible (ceiling isolates).
        SharedEnvironment env = make_room_signature_env(513);
        assert(!preopen_eligible(&env) &&
               "#8 an agent count above kPreopenAgentCeiling (512) makes it ineligible");
    }
    {  // unknown/open 32x32 (no maze or room wall structure) -> NOT eligible.
        SharedEnvironment env = make_open_env(32, 32, 10);
        assert(!preopen_eligible(&env) &&
               "#8 an unknown open 32x32 map fails the maze/room wall signature and is ineligible");
    }
}

// ---- #9  Determinism: identical input -> identical output --------------------
static void test_determinism() {
    const int cols = 11;
    SharedEnvironment env = make_two_corridor_env(2);
    put_agent(env, L(cols, 2, 4));
    put_agent(env, L(cols, 9, 2));
    add_unopened(env, 10, L(cols, 8, 2));
    add_unopened(env, 11, L(cols, 8, 7));
    add_opened(env, 99, L(cols, 9, 2), L(cols, 1, 2));

    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.externality_weight = 0.25;
    pr.ensure_init(&env);

    std::vector<int> a = {-1, 99};
    std::vector<int> b = {-1, 99};
    pr.rematch(&env, a, far_future());
    pr.rematch(&env, b, far_future());

    assert(a == b &&
           "#9 two rematch runs on identical input produce the identical output vector");
    assert(a[0] == 11 &&
           "#9 the deterministic output actually performed the assignment (not a no-op)");
}

// ---- #10  externality_weight=0 collapses to a pure-distance Hungarian ---------
// Same LOADED map as #6: with the externality off, the opposing corridor load is
// ignored and S picks the distance-nearer task A despite the head-on traffic.
static void test_externality_weight_zero() {
    const int cols = 11;
    SharedEnvironment env = make_two_corridor_env(2);
    put_agent(env, L(cols, 2, 4));
    put_agent(env, L(cols, 9, 2));
    add_unopened(env, 10, L(cols, 8, 2));  // A: dist 8
    add_unopened(env, 11, L(cols, 8, 7));  // B: dist 9
    add_opened(env, 99, L(cols, 9, 2), L(cols, 1, 2));  // loads TOP opposing

    std::vector<int> sched = {-1, 99};
    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.externality_weight = 0.0;   // the measurement switch
    pr.ensure_init(&env);
    pr.rematch(&env, sched, far_future());

    assert(sched[0] == 10 &&
           "#10 externality_weight=0 ignores the loaded corridor and picks the nearer task A (pure distance)");
}

// ---- #11  Completed old tasks are never restored ---------------------------
// Two newly-free holders enter with stale completed task ids, but only one live
// unopened task exists. Hungarian assigns the live task to one row and pads the
// other with a dummy column. The conservative keep-old fallback must leave that
// unmatched row free instead of publishing a completed task id again.
static void test_completed_old_task_is_not_restored() {
    SharedEnvironment env = make_open_env(5, 5, 2);
    put_agent(env, L(5, 1, 2));
    put_agent(env, L(5, 3, 2));
    add_completed(env, 90, L(5, 1, 2));
    add_completed(env, 91, L(5, 3, 2));
    add_unopened(env, 100, L(5, 2, 2));

    std::vector<int> sched = {90, 91};
    PreopenRematch pr;
    pr.min_bottleneck_cells = 3;
    pr.ensure_init(&env);
    pr.rematch(&env, sched, far_future());

    assert(sched[0] != 90 && sched[0] != 91 &&
           sched[1] != 90 && sched[1] != 91 &&
           "#11 a completed old task is never restored to an unmatched row");
    assert((sched[0] == 100) != (sched[1] == 100) &&
           "#11 exactly one row receives the sole live unopened task");
}

int main() {
    test_unopened_only();
    test_free_agents_participate();
    test_three_agent_cyclic();
    test_candidate_k_gate();
    test_hysteresis_switch_margin();
    test_externality_flips();
    test_deadline_atomicity();
    test_signature_gating();
    test_determinism();
    test_externality_weight_zero();
    test_completed_old_task_is_not_restored();
    return 0;
}
