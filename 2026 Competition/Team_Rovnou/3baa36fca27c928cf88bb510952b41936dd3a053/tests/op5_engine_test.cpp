// F5 --- the END-TO-END COMMIT. The op5 engine facade run() decides a fleet of
// 5-slot ops (F3 joint assignment) and commits the leading commit_slots actions
// of each robot's chosen op, COMPLETE-OR-REFUSE.
//
// This test exercises the FRAMEWORK-FREE core run(GridView, Heuristic, robots,
// cfg): a tiny fixture grid + injected BFS heuristic, no SharedEnvironment, no
// boost. It pins the two SEPARATE named variables the mandate lives in:
//   lookahead_slots = max(5, num_steps)   (evaluation horizon; ALWAYS >= 5)
//   commit_slots    = num_steps            (executor contract; the committed depth)
// and the >=5 mandate counter (committed_from_5slot == actions_committed), the
// expired-deadline complete-or-refuse (never a 1-step vector), and OFF identity
// (the gate is not entered by default; run() is deterministic/pure).
//
//   g++ -std=c++17 -O2 -Wall -Wextra -Isrc/dp_fork \
//       tests/op5_engine_test.cpp src/dp_fork/op5_engine.cpp \
//       src/dp_fork/op5_assign.cpp -o build/scratch_op5_engine \
//       && ./build/scratch_op5_engine

#include <cstdio>
#include <cstdlib>
#include <queue>
#include <string>
#include <vector>

#include "op5_contract.h"
#include "op5_engine.h"
#include "op5_gate.h"
#include "op5_pool.h"
#include "op5_types.h"

using namespace DPFork::Op5;

// ----------------------------------------------------------------------------
// test harness
// ----------------------------------------------------------------------------
static int g_pass = 0;
static int g_fail = 0;

static void check(bool cond, const std::string& msg) {
    if (cond) {
        ++g_pass;
    } else {
        ++g_fail;
        std::printf("  FAIL: %s\n", msg.c_str());
    }
}

// ----------------------------------------------------------------------------
// fixture grid + BFS distance heuristic (the injected get_gp_h analog)
// ----------------------------------------------------------------------------
struct Fixture {
    int rows;
    int cols;
    std::vector<int> walls;  // 0 == free, 1 == wall
    GridView view() const { return GridView{rows, cols, &walls}; }
};

static std::vector<int> bfs_field(const Fixture& f, int goal) {
    const int n = f.rows * f.cols;
    std::vector<int> dist(static_cast<std::size_t>(n), 1 << 20);
    if (goal < 0 || goal >= n || f.walls[static_cast<std::size_t>(goal)]) return dist;
    std::queue<int> q;
    dist[static_cast<std::size_t>(goal)] = 0;
    q.push(goal);
    while (!q.empty()) {
        const int c = q.front();
        q.pop();
        const int col = c % f.cols;
        const int nb[4] = {col + 1 < f.cols ? c + 1 : -1, col > 0 ? c - 1 : -1,
                           c + f.cols < n ? c + f.cols : -1,
                           c - f.cols >= 0 ? c - f.cols : -1};
        for (int k = 0; k < 4; ++k) {
            const int t = nb[k];
            if (t < 0 || f.walls[static_cast<std::size_t>(t)]) continue;
            if (dist[static_cast<std::size_t>(t)] > dist[static_cast<std::size_t>(c)] + 1) {
                dist[static_cast<std::size_t>(t)] = dist[static_cast<std::size_t>(c)] + 1;
                q.push(t);
            }
        }
    }
    return dist;
}

// A per-robot goal heuristic built from one shared BFS field per goal cell.
struct FieldHeuristic {
    std::vector<int> goal_of;                 // per robot
    std::vector<std::vector<int>> field_of;   // per robot: BFS field to its goal
    int operator()(int robot, int cell) const {
        const std::vector<int>& fld = field_of[static_cast<std::size_t>(robot)];
        return fld[static_cast<std::size_t>(cell)];
    }
};

static FieldHeuristic make_h(const Fixture& f, const std::vector<int>& goals) {
    FieldHeuristic h;
    h.goal_of = goals;
    for (int g : goals) h.field_of.push_back(bfs_field(f, g));
    return h;
}

// Build a FleetResult (chars) from an EngineResult for the contract predicate.
static FleetResult to_fleet(const EngineResult& r) {
    FleetResult fr;
    fr.outcome = r.funnel.outcome;
    for (const std::vector<Action>& ops : r.actions) {
        std::vector<char> slots;
        for (Action a : ops) slots.push_back(to_char(a));
        fr.per_robot.push_back(slots);
    }
    return fr;
}

// ----------------------------------------------------------------------------
// scenario 1 --- end-to-end: a complete window, every action from a 5-slot op
// ----------------------------------------------------------------------------
// A 1-row open corridor cells 0..7. r0 @0 facing E, goal 7 (must drive east);
// r1 @7 facing E, already at goal (waits). num_steps == 4.
static void scenario_end_to_end() {
    std::printf("scenario: end-to-end complete window\n");
    Fixture f{1, 8, std::vector<int>(8, 0)};
    std::vector<RobotState> robots = {
        RobotState{0, 0, 7},  // r0: cell0 East -> goal 7
        RobotState{7, 0, 7},  // r1: cell7 East, at goal
    };
    FieldHeuristic h = make_h(f, {7, 7});

    EngineConfig cfg;
    cfg.num_steps = 4;
    cfg.seed = 0;
    EngineResult r = run(f.view(), std::ref(h), robots, cfg);

    const int n = static_cast<int>(robots.size());
    // Complete window: exactly n robots, each with commit_slots actions.
    check(static_cast<int>(r.actions.size()) == n, "s1: fleet complete (n robots)");
    check(r.commit_slots == 4, "s1: commit_slots == num_steps (4)");
    check(r.lookahead_slots == 5, "s1: lookahead_slots == 5 (max(5,4))");
    for (int i = 0; i < n; ++i)
        check(static_cast<int>(r.actions[static_cast<std::size_t>(i)].size()) == 4,
              "s1: robot commits exactly commit_slots(4) actions");

    // r0 drives east: first committed action is F (forward).
    check(!r.actions[0].empty() && r.actions[0][0] == FW,
          "s1: eastbound leader commits F first");
    // r1 at goal holds: all W.
    bool r1_all_w = true;
    for (Action a : r.actions[1]) if (a != W) r1_all_w = false;
    check(r1_all_w, "s1: robot at goal commits all-W");

    // complete-or-refuse contract holds, fleet moved -> GreedyComplete.
    check(r.funnel.outcome == Outcome::GreedyComplete, "s1: outcome GreedyComplete");
    check(is_complete_or_refuse(to_fleet(r), n), "s1: is_complete_or_refuse");
    check(r.funnel.motions_staged > 0, "s1: motion staged to executor");
    check(r.funnel.engaged(), "s1: engaged() (executor-reach)");
}

// ----------------------------------------------------------------------------
// scenario 2 --- the >=5 mandate: every committed action from a 5-slot op
// ----------------------------------------------------------------------------
static void scenario_five_slot_mandate() {
    std::printf("scenario: >=5 evaluation mandate\n");
    Fixture f{1, 8, std::vector<int>(8, 0)};
    std::vector<RobotState> robots = {
        RobotState{0, 0, 7}, RobotState{2, 0, 7}, RobotState{4, 0, 7},
    };
    FieldHeuristic h = make_h(f, {7, 7, 7});
    EngineConfig cfg;
    cfg.num_steps = 4;
    EngineResult r = run(f.view(), std::ref(h), robots, cfg);

    const long long total_committed = 3 * 4;  // n * commit_slots
    check(r.funnel.actions_committed == total_committed,
          "s2: actions_committed == n*commit_slots");
    // THE MANDATE COUNTER: every committed action descends from a 5-slot op.
    check(r.funnel.committed_from_5slot == r.funnel.actions_committed,
          "s2: committed_from_5slot == actions_committed (the >=5 mandate)");
    // The per-action eval-depth ledger: one entry per committed action, all >= 5.
    check(static_cast<long long>(r.source_op_eval_slots.size()) == total_committed,
          "s2: one eval-depth entry per committed action");
    for (int n : r.source_op_eval_slots)
        check(n == 5, "s2: each committed action evaluated over 5 slots");
    check(committed_actions_five_slot_backed(r.source_op_eval_slots, 5),
          "s2: committed_actions_five_slot_backed(>=5)");
}

// ----------------------------------------------------------------------------
// scenario 3 --- commit depth tracks num_steps while evaluation stays 5
// ----------------------------------------------------------------------------
// Two SEPARATE variables: change num_steps, commit depth follows, evaluation
// horizon is pinned at 5 (never the shadow's margin=1 over-commit).
static void scenario_commit_vs_lookahead() {
    std::printf("scenario: commit_slots tracks num_steps, lookahead pinned at 5\n");
    Fixture f{1, 8, std::vector<int>(8, 0)};
    std::vector<RobotState> robots = {RobotState{0, 0, 7}};
    FieldHeuristic h = make_h(f, {7});

    for (int ns : {1, 2, 3, 4, 5}) {
        EngineConfig cfg;
        cfg.num_steps = ns;
        EngineResult r = run(f.view(), std::ref(h), robots, cfg);
        check(r.commit_slots == ns, "s3: commit_slots == num_steps");
        check(r.lookahead_slots == 5, "s3: lookahead_slots pinned at 5");
        check(static_cast<int>(r.actions[0].size()) == ns,
              "s3: committed depth == num_steps");
        // never over-commit past the evaluated horizon (no shadow margin=1 bug).
        check(static_cast<int>(r.actions[0].size()) <= r.lookahead_slots,
              "s3: commit depth <= lookahead (no over-commit)");
    }
}

// ----------------------------------------------------------------------------
// scenario 4 --- expired deadline: complete-or-refuse, NEVER a 1-step vector
// ----------------------------------------------------------------------------
static void scenario_expired_deadline() {
    std::printf("scenario: expired deadline complete-or-refuse\n");
    Fixture f{1, 8, std::vector<int>(8, 0)};
    std::vector<RobotState> robots = {
        RobotState{0, 0, 7}, RobotState{3, 0, 7},
    };
    FieldHeuristic h = make_h(f, {7, 7});
    EngineConfig cfg;
    cfg.num_steps = 4;
    cfg.deadline_expired = true;  // the facade sets this from the clock
    EngineResult r = run(f.view(), std::ref(h), robots, cfg);

    const int n = static_cast<int>(robots.size());
    check(static_cast<int>(r.actions.size()) == n, "s4: complete fleet even when expired");
    // NOT a 1-step vector: the committed depth is still commit_slots(4).
    for (int i = 0; i < n; ++i) {
        check(static_cast<int>(r.actions[static_cast<std::size_t>(i)].size()) == 4,
              "s4: still commits commit_slots(4), not a 1-step vector");
        bool all_w = true;
        for (Action a : r.actions[static_cast<std::size_t>(i)])
            if (a != W) all_w = false;
        check(all_w, "s4: expired window is all-W");
    }
    check(r.funnel.outcome == Outcome::AllWRefuse, "s4: outcome all_w_refuse");
    check(r.funnel.motions_staged == 0, "s4: no motion staged");
    check(is_complete_or_refuse(to_fleet(r), n), "s4: is_complete_or_refuse (refuse)");
    // even a refuse is 5-slot-backed (WWWWW is a 5-slot op).
    check(r.funnel.committed_from_5slot == r.funnel.actions_committed,
          "s4: refuse still >=5-slot backed");
}

// ----------------------------------------------------------------------------
// scenario 5 --- OFF identity + determinism (purity of run())
// ----------------------------------------------------------------------------
// The OFF path is proven by the GATE NOT BEING ENTERED: LORR_OP5 unset ->
// enabled()==false, so planner.cpp never calls Op5::plan() and `actions` is the
// incumbent rollout, byte-for-byte. run() itself is a pure function of its
// inputs (no gate read, no global mutation), so two identical calls are
// byte-identical -- the OFF path leaves the incumbent output untouched.
static void scenario_off_identity() {
    std::printf("scenario: OFF identity + determinism\n");
    // Default (LORR_OP5 unset in this test process): the gate is OFF, so the
    // swap branch in planner.cpp is not entered.
    check(!enabled(), "s5: gate OFF by default (swap branch not entered)");

    Fixture f{1, 8, std::vector<int>(8, 0)};
    std::vector<RobotState> robots = {
        RobotState{0, 0, 7}, RobotState{4, 0, 7},
    };
    FieldHeuristic h = make_h(f, {7, 7});
    EngineConfig cfg;
    cfg.num_steps = 4;
    cfg.seed = 12345;

    EngineResult a = run(f.view(), std::ref(h), robots, cfg);
    EngineResult b = run(f.view(), std::ref(h), robots, cfg);
    // Determinism: identical inputs -> byte-identical committed actions + funnel.
    check(off_path_identical(a.actions, b.actions),
          "s5: run() deterministic (identical committed actions)");
    check(a.funnel.actions_committed == b.funnel.actions_committed &&
              a.funnel.motions_staged == b.funnel.motions_staged &&
              a.funnel.committed_from_5slot == b.funnel.committed_from_5slot,
          "s5: run() deterministic (identical funnel)");
    check(a.lookahead_slots == b.lookahead_slots && a.commit_slots == b.commit_slots,
          "s5: run() deterministic (identical slot vars)");
}

int main() {
    scenario_end_to_end();
    scenario_five_slot_mandate();
    scenario_commit_vs_lookahead();
    scenario_expired_deadline();
    scenario_off_identity();

    std::printf("\nop5_engine_test: %d passed, %d failed\n", g_pass, g_fail);
    if (g_fail == 0) std::printf("ALL PASS\n");
    return g_fail == 0 ? 0 : 1;
}
