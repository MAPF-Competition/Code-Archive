// F3 --- the full joint-assignment engine core, including THE CORRIDOR PROBE
// (the differential gate against the killed reconstruction-free greedy, L4).
//
// Framework-free: injected GridView {rows, cols, walls} + injected BFS heuristic
// on a TINY fixture grid. No SharedEnvironment, no boost.
//
//   g++ -std=c++17 -O2 -Wall -Wextra -Isrc/dp_fork \
//       tests/op5_assign_test.cpp src/dp_fork/op5_assign.cpp \
//       -o build/scratch_op5_assign && ./build/scratch_op5_assign

#include <cstdio>
#include <cstdlib>
#include <memory>
#include <queue>
#include <string>
#include <vector>

#include "op5_assign.h"
#include "op5_contract.h"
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
// fixture grid + BFS distance heuristic (the injected `get_gp_h` analog)
// ----------------------------------------------------------------------------
struct Fixture {
    int rows;
    int cols;
    std::vector<int> walls;  // 0 == free, 1 == wall
    GridView view() const { return GridView{rows, cols, &walls}; }
};

// BFS distance from `goal` over the 4-connected free grid (respecting walls);
// unreachable / off-goal cells get a large sentinel. This is the injected
// distance field every robot with that goal shares.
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

// A heuristic over a fleet: each robot maps to the BFS field of its own goal.
static Heuristic make_heuristic(const Fixture& f,
                               const std::vector<RobotState>& robots) {
    auto fields = std::make_shared<std::vector<std::vector<int>>>();
    fields->reserve(robots.size());
    for (const RobotState& s : robots) fields->push_back(bfs_field(f, s.goal_cell));
    return [fields](int robot, int cell) -> int {
        const std::vector<int>& d = (*fields)[static_cast<std::size_t>(robot)];
        if (cell < 0 || cell >= static_cast<int>(d.size())) return 1 << 20;
        return d[static_cast<std::size_t>(cell)];
    };
}

static std::string op_str(OpId id) { return to_string(pool()[static_cast<std::size_t>(id)]); }

static void dump(const char* tag, const std::vector<RobotState>& robots,
                 const AssignResult& r) {
    std::printf("  [%s] ops:", tag);
    for (std::size_t i = 0; i < r.ops.size(); ++i)
        std::printf(" r%zu@%d=%s", i, robots[i].cell, op_str(r.ops[i]).c_str());
    std::printf("  | staged=%lld outcome=%s acc=%.1f%% score=%lld\n",
                r.funnel.motions_staged,
                outcome_token(r.funnel.outcome), r.funnel.acc_pct(),
                static_cast<long long>(r.score));
}

// Re-run collides() over the FINAL assignment: every robot's reserved op must be
// collision-free against the whole fleet's reservations.
static bool collision_free(const AssignResult& r,
                           const std::vector<RobotState>& robots,
                           const GridView& g) {
    Reservation table(g);
    // rebuild from scratch and check each add against those already placed
    for (std::size_t i = 0; i < r.ops.size(); ++i) {
        Reservation::Node nd{robots[i].cell, robots[i].ori};
        if (table.collides(static_cast<int>(i), nd, r.ops[i])) return false;
        table.add_op(static_cast<int>(i), nd, r.ops[i]);
    }
    return true;
}

static FleetResult to_fleet_result(const AssignResult& r) {
    FleetResult fr;
    fr.outcome = r.funnel.outcome;
    for (OpId id : r.ops) {
        const Op& op = pool()[static_cast<std::size_t>(id)];
        std::vector<char> slots;
        for (Action a : op) slots.push_back(to_char(a));
        fr.per_robot.push_back(std::move(slots));
    }
    return fr;
}

// count robots whose chosen op advances them strictly toward goal (progress)
static int advancing(const AssignResult& r, const std::vector<RobotState>& robots,
                     const GridView& g, const Heuristic& h) {
    int adv = 0;
    for (std::size_t i = 0; i < r.ops.size(); ++i) {
        const Expansion ex = expand_op(g, robots[i].cell, robots[i].ori, r.ops[i]);
        if (!ex.valid) continue;
        if (h(static_cast<int>(i), ex.cells[kOpLen - 1]) <
            h(static_cast<int>(i), robots[i].cell))
            ++adv;
    }
    return adv;
}

// ----------------------------------------------------------------------------
// THE CORRIDOR PROBE (L4 differential gate)
// ----------------------------------------------------------------------------
//
// A one-cell-wide horizontal corridor (row 1) with a single passing-place pocket
// (cell 3, north of corridor cell 9). Four robots: three eastbound, one
// westbound head-on. The old (loc,ori) greedy JAMMED here: the eastbound leader's
// forward op is blocked by the oncoming westbound robot, and with no way to move
// it, everyone waits -> all-W gridlock. With single-blocker reconstruction the
// westbound robot is pushed into the pocket and the eastbound fleet advances.
//
//   cols=6, rows=3   (cell = row*6 + col)
//   row0:  #  #  #  .  #  #     cell 3 = the pocket (north of cell 9)
//   row1:  .  .  .  .  .  .     cells 6..11 = the corridor
//   row2:  #  #  #  #  #  #
static Fixture corridor_fixture() {
    Fixture f;
    f.rows = 3;
    f.cols = 6;
    f.walls = {
        1, 1, 1, 0, 1, 1,  // row0: pocket at cell 3
        0, 0, 0, 0, 0, 0,  // row1: corridor 6..11
        1, 1, 1, 1, 1, 1,  // row2
    };
    return f;
}

// Heading: 0:E 1:S 2:W 3:N
static std::vector<RobotState> corridor_robots() {
    return {
        RobotState{7, 0, 11},   // r0: eastbound leader (goal east end 11)
        RobotState{9, 2, 6},    // r1: westbound head-on (goal west end 6); ducks N to pocket 3
        RobotState{8, 0, 11},   // r2: eastbound (behind r0)
        RobotState{6, 0, 11},   // r3: eastbound (west end)
    };
}

static void test_corridor_probe() {
    std::printf("[corridor probe]\n");
    const Fixture f = corridor_fixture();
    const GridView g = f.view();
    const std::vector<RobotState> robots = corridor_robots();
    const Heuristic h = make_heuristic(f, robots);

    // OFF arm: the KILLED reconstruction-free greedy. Expected to jam.
    AssignConfig off_cfg;
    off_cfg.enable_reconstruction = false;
    JointAssigner off(g, h, off_cfg);
    const AssignResult roff = off.assign(robots);
    dump("recon=OFF", robots, roff);

    // ON arm: the F3 joint-assignment engine.
    AssignConfig on_cfg;
    on_cfg.enable_reconstruction = true;
    JointAssigner on(g, h, on_cfg);
    const AssignResult ron = on.assign(robots);
    dump("recon=ON ", robots, ron);

    const int adv_off = advancing(roff, robots, g, h);
    const int adv_on = advancing(ron, robots, g, h);
    std::printf("  advancing: OFF=%d ON=%d\n", adv_off, adv_on);

    // THE GATE: the fleet net-advances under reconstruction (not all-W), and it
    // does STRICTLY better than the reconstruction-free greedy (the differential).
    check(ron.funnel.outcome == Outcome::GreedyComplete,
          "corridor ON must net-advance (GreedyComplete, not all-W refuse)");
    check(adv_on >= 1, "corridor ON: at least one robot advances toward its goal");
    check(ron.funnel.motions_staged > roff.funnel.motions_staged,
          "corridor: reconstruction stages strictly more motion than the killed greedy");
    check(adv_on > adv_off,
          "corridor: reconstruction advances strictly more robots than the killed greedy");

    // outputs are complete-or-refuse and collision-free
    check(is_complete_or_refuse(to_fleet_result(ron), static_cast<int>(robots.size())),
          "corridor ON is complete-or-refuse");
    check(collision_free(ron, robots, g), "corridor ON final assignment is collision-free");
    check(ron.funnel.engaged(), "corridor ON funnel reports engagement");
}

// ----------------------------------------------------------------------------
// basic push: a single idle blocker is pushed aside so a demanding robot advances
// ----------------------------------------------------------------------------
//   A confined 1-wide corridor (no lateral escape for the demanding robot) with a
//   single pocket the blocker can duck into.
//     cols=4, rows=2 (cell = row*4 + col)
//     row0:  #  .  #  #    pocket at cell 1 (north of corridor cell 5)
//     row1:  .  .  .  .    corridor 4,5,6,7
//   r0 at 4 (goal 7) can only reach its goal by pushing r1 (idle at 5) into the
//   pocket; r0 has no way around (walls above cell 4 and 6,7). The killed greedy
//   cannot move r1, so r0 stays put (adv 0); reconstruction pushes r1 out.
static void test_basic_push() {
    std::printf("[basic push]\n");
    Fixture f;
    f.rows = 2;
    f.cols = 4;
    f.walls = {
        1, 0, 1, 1,  // row0: pocket at cell 1
        0, 0, 0, 0,  // row1: corridor 4,5,6,7
    };
    const GridView g = f.view();
    std::vector<RobotState> robots = {
        RobotState{4, 0, 7},  // r0: at 4 facing E, goal 7 (must pass through 5,6,7)
        RobotState{5, 0, 5},  // r1: idle at goal 5, in r0's way; ducks N to pocket 1
    };
    const Heuristic h = make_heuristic(f, robots);

    AssignConfig on_cfg;  // reconstruction ON
    JointAssigner on(g, h, on_cfg);
    const AssignResult ron = on.assign(robots);
    dump("recon=ON ", robots, ron);

    AssignConfig off_cfg;
    off_cfg.enable_reconstruction = false;
    JointAssigner off(g, h, off_cfg);
    const AssignResult roff = off.assign(robots);
    dump("recon=OFF", robots, roff);

    // r0 (index 0) itself must advance under reconstruction, and the killed greedy
    // must fail to advance it (the differential).
    const Expansion ex_on = expand_op(g, robots[0].cell, robots[0].ori, ron.ops[0]);
    const bool r0_adv_on = ex_on.valid && h(0, ex_on.cells[kOpLen - 1]) < h(0, robots[0].cell);
    const Expansion ex_off = expand_op(g, robots[0].cell, robots[0].ori, roff.ops[0]);
    const bool r0_adv_off = ex_off.valid && h(0, ex_off.cells[kOpLen - 1]) < h(0, robots[0].cell);
    check(r0_adv_on, "basic push: the demanding robot advances via reconstruction");
    check(!r0_adv_off, "basic push: the killed greedy cannot advance the demanding robot");
    check(advancing(ron, robots, g, h) > advancing(roff, robots, g, h),
          "basic push: reconstruction advances strictly more robots than the killed greedy");
    check(collision_free(ron, robots, g), "basic push: collision-free");
}

// ----------------------------------------------------------------------------
// chain of three: two idle robots both shift for one demanding robot
// ----------------------------------------------------------------------------
//   A confined 1-wide corridor with one pocket at the far end. The demanding
//   robot pushes a chain of TWO idlers: the head idler advances up the corridor,
//   the far idler ducks into the pocket.
//     cols=5, rows=2 (cell = row*5 + col)
//     row0:  #  #  .  #  #    pocket at cell 2 (north of corridor cell 7)
//     row1:  .  .  .  .  .    corridor 5,6,7,8,9
static void test_chain_of_three() {
    std::printf("[chain of three]\n");
    Fixture f;
    f.rows = 2;
    f.cols = 5;
    f.walls = {
        1, 1, 0, 1, 1,  // row0: pocket at cell 2
        0, 0, 0, 0, 0,  // row1: corridor 5,6,7,8,9
    };
    const GridView g = f.view();
    std::vector<RobotState> robots = {
        RobotState{5, 0, 9},  // r0: at 5 facing E, goal 9 (the demanding robot)
        RobotState{6, 0, 6},  // r1: idle at goal 6, blocks r0
        RobotState{7, 0, 7},  // r2: idle at goal 7, blocks r1; ducks N to pocket 2
    };
    const Heuristic h = make_heuristic(f, robots);

    AssignConfig on_cfg;
    JointAssigner on(g, h, on_cfg);
    const AssignResult ron = on.assign(robots);
    dump("recon=ON ", robots, ron);

    // r0 advances, and the whole chain shifted (all three moved off their holds).
    const Expansion ex0 = expand_op(g, robots[0].cell, robots[0].ori, ron.ops[0]);
    check(ex0.valid && h(0, ex0.cells[kOpLen - 1]) < h(0, robots[0].cell),
          "chain: the demanding robot advances");
    check(ron.funnel.motions_staged == 3, "chain: all three robots shift (chain propagates)");
    check(collision_free(ron, robots, g), "chain: collision-free");
    check(is_complete_or_refuse(to_fleet_result(ron), static_cast<int>(robots.size())),
          "chain: complete-or-refuse");
}

// ----------------------------------------------------------------------------
// multi-blocker pocket is SKIPPED, not recursed (no infinite recursion)
// ----------------------------------------------------------------------------
static void test_multi_blocker_skip() {
    std::printf("[multi-blocker skip]\n");
    // A robot whose only forward op collides with TWO distinct robots at once
    // (a two-abreast wall) must skip that op (blocker == kMulti), never recurse.
    // Open 3x3; r0 at centre-left wants to move into a column occupied by two.
    Fixture f;
    f.rows = 3;
    f.cols = 3;
    f.walls = std::vector<int>(9, 0);
    const GridView g = f.view();
    // r0 at 3 (row1,col0) facing E, goal 5 (row1,col2). Its forward path 4,5 is
    // guarded: r1 sits on 4, r2 on 5 -> the 5-slot op through 4 then 5 touches two
    // owners. r1,r2 idle at their goals. The build must terminate (no hang) and
    // leave a complete collision-free plan.
    std::vector<RobotState> robots = {
        RobotState{3, 0, 5},
        RobotState{4, 0, 4},
        RobotState{5, 0, 5},
    };
    const Heuristic h = make_heuristic(f, robots);
    AssignConfig on_cfg;
    on_cfg.reconstruct_budget = 100000;
    JointAssigner on(g, h, on_cfg);
    const AssignResult ron = on.assign(robots);  // must return (no infinite recursion)
    dump("recon=ON ", robots, ron);
    check(static_cast<int>(ron.ops.size()) == 3, "multi: complete fleet output");
    check(collision_free(ron, robots, g), "multi: collision-free");
    check(is_complete_or_refuse(to_fleet_result(ron), 3), "multi: complete-or-refuse");
}

// ----------------------------------------------------------------------------
// determinism: ten identical calls -> identical ops + identical funnel
// ----------------------------------------------------------------------------
static void test_determinism() {
    std::printf("[determinism]\n");
    const Fixture f = corridor_fixture();
    const GridView g = f.view();
    const std::vector<RobotState> robots = corridor_robots();
    const Heuristic h = make_heuristic(f, robots);

    JointAssigner a0(g, h, AssignConfig{});
    const AssignResult ref = a0.assign(robots);
    bool same = true;
    for (int i = 0; i < 10; ++i) {
        JointAssigner ai(g, h, AssignConfig{});
        const AssignResult r = ai.assign(robots);
        if (r.ops != ref.ops) same = false;
        if (r.funnel.ops_generated != ref.funnel.ops_generated) same = false;
        if (r.funnel.ops_accepted != ref.funnel.ops_accepted) same = false;
        if (r.funnel.motions_staged != ref.funnel.motions_staged) same = false;
        if (r.score != ref.score) same = false;
    }
    check(same, "ten identical calls produce identical ops + funnel + score");

    // Re-using one assigner across calls is also stable (state fully reset).
    JointAssigner reuse(g, h, AssignConfig{});
    const AssignResult r1 = reuse.assign(robots);
    const AssignResult r2 = reuse.assign(robots);
    check(r1.ops == r2.ops && r1.funnel.ops_accepted == r2.funnel.ops_accepted,
          "re-used assigner is stable across calls");
}

// ----------------------------------------------------------------------------
// L7: the funnel acc% must LEAVE the single digits on a healthy fleet
// ----------------------------------------------------------------------------
static void test_acc_leaves_single_digits() {
    std::printf("[acc%% leaves single digits (L7)]\n");
    // An open field where every robot has a clear straight run to its goal: the
    // greedy places each robot on its best (or near-best) candidate, so the
    // placement hit-rate (accepted/generated) is well out of the single digits.
    Fixture f;
    f.rows = 1;
    f.cols = 10;
    f.walls = std::vector<int>(10, 0);
    const GridView g = f.view();
    std::vector<RobotState> robots = {
        RobotState{0, 0, 4},
        RobotState{5, 0, 9},
    };
    const Heuristic h = make_heuristic(f, robots);
    JointAssigner a(g, h, AssignConfig{});
    const AssignResult r = a.assign(robots);
    dump("healthy  ", robots, r);
    std::printf("  generated=%lld valid=%lld considered=%lld accepted=%lld acc=%.2f%%\n",
                r.funnel.ops_generated, r.funnel.ops_valid, r.funnel.ops_considered,
                r.funnel.ops_accepted, r.funnel.acc_pct());
    check(r.funnel.ops_generated > 0, "acc: some ops generated");
    check(r.funnel.acc_pct() >= 10.0,
          "acc: placement hit-rate leaves single digits (>=10%) on a healthy fleet");
    check(r.funnel.outcome == Outcome::GreedyComplete, "acc: healthy fleet advances");
}

// ----------------------------------------------------------------------------
// REGRESSION (findings #1, #2): the funnel is a MONOTONE narrowing pipeline
//   generated (pool offered) >= valid (legal) >= considered (ranked) >= accepted
// and generated / considered name DISTINCT stages (not byte-equal).
//
// Before the fix ops_generated was ++'d per candidate TRY inside build_ (which
// returns on first acceptance), so on a healthy fleet generated collapsed to
// ~accepted -- BELOW valid (the full legal list counted once per robot) -- and the
// documented monotone funnel INVERTED. ops_generated and ops_considered were also
// ++'d on adjacent unconditional lines, forcing them byte-equal on every path and
// collapsing two funnel columns into one. acc_pct then read accepted/generated
// with generated ~= accepted, pinning it near 100% so L7's single-digit kill-gate
// could never fire regardless of generator quality.
// ----------------------------------------------------------------------------
static void test_funnel_monotone_and_distinct() {
    std::printf("[funnel monotone + distinct stages (findings #1,#2)]\n");
    // A 1-row open field: forward runs are legal but every N/S op is off-grid, so
    // valid is strictly BELOW the full pool -- generated > valid must hold.
    Fixture f;
    f.rows = 1;
    f.cols = 12;
    f.walls = std::vector<int>(12, 0);
    const GridView g = f.view();
    std::vector<RobotState> robots = {
        RobotState{0, 0, 5},
        RobotState{6, 0, 11},
    };
    const Heuristic h = make_heuristic(f, robots);
    JointAssigner a(g, h, AssignConfig{});
    const AssignResult r = a.assign(robots);
    const Op5Funnel& fn = r.funnel;
    std::printf("  generated=%lld valid=%lld considered=%lld accepted=%lld acc=%.2f%%\n",
                fn.ops_generated, fn.ops_valid, fn.ops_considered, fn.ops_accepted,
                fn.acc_pct());

    // Finding #1: the funnel is monotone -- generated is the WIDEST stage.
    check(fn.ops_generated >= fn.ops_valid,
          "funnel monotone: generated (pool offered) >= valid (legal)");
    check(fn.ops_valid >= fn.ops_considered,
          "funnel monotone: valid (legal) >= considered (ranked)");
    check(fn.ops_considered >= fn.ops_accepted,
          "funnel monotone: considered (ranked) >= accepted (won)");
    // generated is the raw pool offered per robot: ids 1..128 (WWWWW excluded).
    check(fn.ops_generated ==
              static_cast<long long>(kNumOps - 1) * static_cast<long long>(robots.size()),
          "funnel: generated == (pool-1) per robot (pool offered before legality)");
    // valid is strictly below the pool (N/S ops are off-grid on a 1-row map).
    check(fn.ops_valid < fn.ops_generated, "funnel: some pool ops fail legality");

    // Finding #2: generated and considered are DISTINCT stages, never byte-equal.
    check(fn.ops_generated != fn.ops_considered,
          "funnel: generated and considered are distinct stages (not collapsed)");

    // acc_pct reads accepted/considered (won / tried) -- the L7 single-digit bar's
    // denominator, the quantity the greedy try-loop actually measures. A healthy
    // fleet accepts (near) all it tries, so acc_pct leaves the single digits.
    check(fn.acc_pct() >= 10.0,
          "acc_pct = accepted/considered leaves single digits on a healthy fleet");
}

// ----------------------------------------------------------------------------
// every robot ends with a valid reserved op; empty fleet is a clean no-op
// ----------------------------------------------------------------------------
static void test_completeness_and_edges() {
    std::printf("[completeness + edges]\n");
    const Fixture f = corridor_fixture();
    const GridView g = f.view();
    const std::vector<RobotState> robots = corridor_robots();
    const Heuristic h = make_heuristic(f, robots);
    JointAssigner a(g, h, AssignConfig{});
    const AssignResult r = a.assign(robots);
    check(r.ops.size() == robots.size(), "output has one op per robot");
    for (OpId id : r.ops) check(id >= 0 && id < kNumOps, "each op is a valid pool index");
    check(collision_free(r, robots, g), "final assignment collision-free");

    // empty fleet
    JointAssigner ae(g, h, AssignConfig{});
    const AssignResult re = ae.assign({});
    check(re.ops.empty(), "empty fleet -> empty output");
    check(re.funnel.outcome == Outcome::AllWRefuse, "empty fleet -> all-W refuse tag");
}

int main() {
    test_corridor_probe();
    test_basic_push();
    test_chain_of_three();
    test_multi_blocker_skip();
    test_determinism();
    test_acc_leaves_single_digits();
    test_funnel_monotone_and_distinct();
    test_completeness_and_edges();

    std::printf("\nop5_assign_test: %d passed, %d failed\n", g_pass, g_fail);
    if (g_fail == 0) std::printf("ALL PASS\n");
    return g_fail == 0 ? 0 : 1;
}
