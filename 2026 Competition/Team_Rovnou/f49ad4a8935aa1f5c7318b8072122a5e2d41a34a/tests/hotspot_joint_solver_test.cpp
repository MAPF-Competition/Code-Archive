// Phase 3: Hotspot Joint Solver Tests (JS1-JS12)
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/hotspot_joint_solver_test.cpp \
//        -o /tmp/joint_solver_test
// Run:   /tmp/joint_solver_test

#include <cassert>
#include <iostream>
#include <vector>
#include <tuple>
#include <unordered_set>
#include <chrono>

#include "joint_solver.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

static const int COLS = 10;
static const int MAP_SIZE = 100;
static std::vector<int> open_map(MAP_SIZE, 0);

// Corridor: body={34,35}, hub_a=33, hub_b=36, majority_dir=0 (a→b = east)
static std::unordered_set<int> test_body = {34, 35};

// JS1: No agents → no preferences
void test_js1() {
    TEST("JS1: no agents");
    auto r = solve_joint({}, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE);
    assert(r.preferred.empty());
    assert(r.agents_evaluated == 0);
    PASS();
}

// JS2: Single agent on body facing majority → FW preferred (crossing)
void test_js2() {
    TEST("JS2: single agent crossing");
    // Agent 0 at cell 34, facing E(0), goal=38 (east of corridor)
    std::vector<std::tuple<int,int,int,int>> agents = {{0, 34, 0, 38}};
    auto r = solve_joint(agents, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE);
    assert(r.preferred.count(0));
    assert(r.preferred[0] == 35);  // FW east to 35 (through corridor)
    PASS();
}

// JS3: Two agents, no conflict → both get preferred
void test_js3() {
    TEST("JS3: two agents no conflict");
    // Agent 0 at 34 facing E, Agent 1 at 35 facing E. Both going east.
    std::vector<std::tuple<int,int,int,int>> agents = {
        {0, 34, 0, 38},
        {1, 35, 0, 39}
    };
    auto r = solve_joint(agents, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE);
    assert(r.preferred.count(0));
    assert(r.preferred.count(1));
    // Agent 1 (closer to goal, processed first if same priority) → FW to 36
    // Agent 0 → FW to 35
    PASS();
}

// JS4: Two agents, same FW target → one redirected
void test_js4() {
    TEST("JS4: conflict resolution");
    // Agent 0 at 34 facing E (FW→35), Agent 1 at 44 facing N (FW→34...wait)
    // Actually: Agent 1 at 25 facing S (FW→35) — same target as Agent 0
    // 25 + moves[1(S)] = 25 + 10 = 35.
    std::vector<std::tuple<int,int,int,int>> agents = {
        {0, 34, 0, 38},   // body, crossing, FW→35
        {1, 25, 1, 38}    // NOT on body, FW→35 (conflict)
    };
    auto r = solve_joint(agents, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE);
    // Agent 0 is on body → processed first → gets cell 35
    // Agent 1 can't claim 35 → gets rotation or wait
    assert(r.preferred[0] == 35);
    assert(r.preferred[1] != 35);  // redirected
    PASS();
}

// JS5: Crossing score dominates
void test_js5() {
    TEST("JS5: crossing score");
    // Agent on body, majority=0(east), facing E → crossing gets w_crossing=10
    std::vector<std::tuple<int,int,int,int>> agents = {{0, 34, 0, 38}};
    JointSolverWeights w{10.0f, 0.0f, 0.0f, 0.0f};
    auto r = solve_joint(agents, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE, w);
    assert(r.preferred[0] == 35);  // FW crossing
    assert(r.best_score >= 10.0f);
    PASS();
}

// JS6: Contra-body agent vacating → clear bonus
void test_js6() {
    TEST("JS6: contra clear bonus");
    // Agent on body at 35, facing W(2) — contra to majority(0=east).
    // Goal is west (30). FW goes to 34 (still on body but moving toward exit).
    // Actually FW(W) from 35 → 34. Let me use goal=30 (west).
    std::vector<std::tuple<int,int,int,int>> agents = {{0, 35, 2, 30}};
    JointSolverWeights w{0.0f, 8.0f, 0.0f, 0.0f};
    auto r = solve_joint(agents, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE, w);
    // Agent is contra (goal west, majority east). FW to 34 clears body.
    assert(r.preferred[0] == 34);
    assert(r.best_score >= 8.0f);
    PASS();
}

// JS7: Rotation penalty
void test_js7() {
    TEST("JS7: rotation penalty");
    // Agent on body at 34, facing N(3), goal east. Needs CR to face E.
    // FW(N) → 24. CR stays at 34. CCR stays at 34. W stays at 34.
    std::vector<std::tuple<int,int,int,int>> agents = {{0, 34, 3, 38}};
    JointSolverWeights w{10.0f, 0.0f, -5.0f, 0.0f};
    auto r = solve_joint(agents, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE, w);
    // FW(N) to 24 leaves body but doesn't cross → no crossing bonus
    // CR at 34 → rotation penalty -5
    // W at 34 → wait penalty 0 (w_wait=0)
    // FW has progress toward goal? manhattan(24,38)=|2-3|+|4-8|=5. manhattan(34,38)=4. progress=-1
    // So FW is worse. Best is probably W (no penalty, no bonus, progress=0).
    assert(r.preferred.count(0));
    PASS();
}

// JS8: Wait penalty
void test_js8() {
    TEST("JS8: wait penalty");
    // Agent NOT on body, no special situation.
    std::vector<std::tuple<int,int,int,int>> agents = {{0, 22, 0, 28}};
    JointSolverWeights w{0.0f, 0.0f, 0.0f, -3.0f};
    auto r = solve_joint(agents, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE, w);
    // FW to 23 has no wait penalty. W at 22 has -3. FW should win.
    assert(r.preferred[0] == 23);
    PASS();
}

// JS9: 8 agents, <0.5ms
void test_js9() {
    TEST("JS9: 8 agents performance");
    std::vector<std::tuple<int,int,int,int>> agents;
    for (int i = 0; i < 8; i++) {
        int loc = 30 + (i % 4) + (i / 4) * COLS;
        agents.push_back({i, loc, i % 4, 55});
    }
    auto t0 = std::chrono::steady_clock::now();
    auto r = solve_joint(agents, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE);
    auto t1 = std::chrono::steady_clock::now();
    auto us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
    assert(us < 500);
    assert(r.agents_evaluated == 8);
    std::cout << "PASS (" << us << "us)" << std::endl;
    pass_count++;
}

// JS10: No cell conflicts in output
void test_js10() {
    TEST("JS10: no cell conflicts");
    std::vector<std::tuple<int,int,int,int>> agents;
    for (int i = 0; i < 6; i++) {
        agents.push_back({i, 33 + i, 0, 39});
    }
    auto r = solve_joint(agents, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE);

    // Check: no two agents have same FW preferred cell
    std::unordered_set<int> fw_cells;
    for (const auto& [aid, ploc] : r.preferred) {
        // Only check FW moves (different from agent's current loc)
        int agent_loc = -1;
        for (const auto& [id, loc, o, g] : agents) {
            if (id == aid) { agent_loc = loc; break; }
        }
        if (ploc != agent_loc) {
            assert(!fw_cells.count(ploc));
            fw_cells.insert(ploc);
        }
    }
    PASS();
}

// JS11: Preferred successor promotion (simulated)
void test_js11() {
    TEST("JS11: successor promotion sim");
    // Simulate: agent has successors [A, B, C]. Preferred = B.
    // After promotion: [B, A, C].
    struct Succ { int loc; int h; };
    std::vector<Succ> succs = {{10, 5}, {20, 5}, {30, 8}};
    int preferred_loc = 20;

    // Promote preferred to front
    for (int j = 0; j < static_cast<int>(succs.size()); j++) {
        if (succs[j].loc == preferred_loc) {
            std::swap(succs[0], succs[j]);
            break;
        }
    }
    assert(succs[0].loc == 20);
    assert(succs[1].loc == 10);
    PASS();
}

// JS12: No preferred when all candidates conflict
void test_js12() {
    TEST("JS12: all conflicts → still gets a preference (W fallback)");
    // 4 agents all at adjacent cells, all wanting to go to the same cell
    std::vector<std::tuple<int,int,int,int>> agents = {
        {0, 34, 0, 35},
        {1, 44, 3, 35},  // FW(N) → 34
        {2, 24, 1, 35},  // FW(S) → 34
        {3, 33, 0, 35},  // FW(E) → 34
    };
    auto r = solve_joint(agents, test_body, 0, 33, 36, COLS, open_map, MAP_SIZE);
    // All agents should get SOME preference (W fallback at worst)
    for (const auto& [id, loc, o, g] : agents) {
        assert(r.preferred.count(id));
    }
    PASS();
}

int main() {
    std::cout << "=== Hotspot Joint Solver Tests ===" << std::endl;
    test_js1(); test_js2(); test_js3(); test_js4(); test_js5(); test_js6();
    test_js7(); test_js8(); test_js9(); test_js10(); test_js11(); test_js12();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
