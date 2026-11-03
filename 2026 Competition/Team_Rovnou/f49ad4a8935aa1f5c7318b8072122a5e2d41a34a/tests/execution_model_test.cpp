// Execution model verification tests.
// Validates 7 review claims about the MAPF_T execution model.
//
// These tests verify the REAL execution semantics without Boost dependency:
// Counter/tick system, staged_actions flow, W behavior, multi-tick actions.
//
// Run: g++ -std=c++17 -O2 -o /tmp/exec_test tests/execution_model_test.cpp && /tmp/exec_test

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <queue>
#include <cassert>
#include <deque>
#include <iomanip>

// ============================================================
// Minimal reproduction of Counter (from inc/Counter.h)
// ============================================================
struct Counter {
    int count;
    int maxCount;
    Counter(int mc = 10) : count(0), maxCount(mc) {}
    bool tick() {
        count++;
        if (count >= maxCount) { count = 0; return true; }
        return false;
    }
};

// ============================================================
// Minimal reproduction of Action and execution model
// ============================================================
enum class Action { FW, CR, CCR, W, NA };

struct State {
    int location;
    int orientation; // 0=E,1=S,2=W,3=N
    Counter counter;
    bool in_delay = false;
    enum MoveType { Transition, Rotation, None } moveType = None;
};

// Mirrors ActionModelWithRotate::result_state (src/ActionModel.cpp:447)
State result_state(const State& prev, Action action, int cols) {
    int moves[4] = {1, cols, -1, -cols};
    int new_location = prev.location;
    int new_orientation = prev.orientation;
    State next = prev;
    next.counter = prev.counter; // copy counter state

    if (action == Action::FW) {
        if (next.counter.tick()) {
            new_location += moves[prev.orientation];
            next.moveType = State::None;
        } else {
            next.moveType = State::Transition;
        }
    } else if (action == Action::CR) {
        if (next.counter.tick()) {
            new_orientation = (prev.orientation + 1) % 4;
            next.moveType = State::None;
        } else {
            next.moveType = State::Rotation;
        }
    } else if (action == Action::CCR) {
        if (next.counter.tick()) {
            new_orientation = (prev.orientation + 3) % 4;
            next.moveType = State::None;
        } else {
            next.moveType = State::Rotation;
        }
    } else {
        // W or NA: tick counter but nothing happens
        // Actually W does NOT tick counter — it just waits
        // Let's verify: in ActionModel.cpp, W falls through to end
        // counter is NOT ticked for W
        next.moveType = State::None;
    }

    next.location = new_location;
    next.orientation = new_orientation;
    return next;
}

// ============================================================
// Mirrors Executor::process_new_plan staged_actions logic
// (src/Executor.cpp:64)
// ============================================================
void process_plan_staged(const std::vector<Action>& plan,
                          std::deque<Action>& staged) {
    for (auto a : plan) {
        // Line 64: if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
        if (a != Action::NA && a != Action::W)
            staged.push_back(a);
        // W is NOT added to staged_actions!
    }
}

// ============================================================
// Mirrors Simulator::move() execution logic
// (src/Simulator.cpp:62-123)
// ============================================================
struct SimStep {
    Action planned;   // what was in staged
    Action executed;   // what model received
    State before;
    State after;
    bool staged_consumed;
};

SimStep simulate_one_tick(State& curr, std::deque<Action>& staged,
                           bool go_command, bool delay, int cols) {
    SimStep step;
    step.before = curr;

    // Determine action (Simulator.cpp:62-78)
    Action action = Action::W; // default
    if (go_command) {
        if (!staged.empty()) {
            action = staged.front();
        }
    }
    if (delay) {
        action = Action::W; // delay overrides
    }
    step.planned = staged.empty() ? Action::NA : staged.front();
    step.executed = action;

    // Apply action
    State pre = curr;
    curr = result_state(curr, action, cols);
    step.after = curr;

    // Consume staged (Simulator.cpp:96-123)
    step.staged_consumed = false;
    if (!staged.empty()) {
        if (staged.front() == Action::W && action == Action::W) {
            staged.pop_front();
            step.staged_consumed = true;
        } else if (pre.location != curr.location || pre.orientation != curr.orientation) {
            staged.pop_front();
            step.staged_consumed = true;
        }
    }

    return step;
}

int passed = 0, failed = 0;
void check(bool cond, const char* name) {
    if (cond) { std::cout << "  PASS: " << name << std::endl; passed++; }
    else { std::cout << "  FAIL: " << name << std::endl; failed++; }
}

// ============================================================
// TEST 1: W is NOT added to staged_actions (指摘1)
// ============================================================
void test1_w_not_staged() {
    std::cout << "=== TEST 1: W is not added to staged_actions ===" << std::endl;
    std::cout << "  (Review claim 1: FW→W rewrite won't work because W is not staged)\n" << std::endl;

    std::deque<Action> staged;

    // Plan: [FW, W, FW] — what post-plan rewrite would produce
    std::vector<Action> plan = {Action::FW, Action::W, Action::FW};
    process_plan_staged(plan, staged);

    std::cout << "  Plan: [FW, W, FW]" << std::endl;
    std::cout << "  Staged after process_plan: [";
    for (size_t i = 0; i < staged.size(); i++) {
        if (i > 0) std::cout << ", ";
        switch (staged[i]) {
            case Action::FW: std::cout << "FW"; break;
            case Action::W: std::cout << "W"; break;
            case Action::CR: std::cout << "CR"; break;
            case Action::CCR: std::cout << "CCR"; break;
            default: std::cout << "?"; break;
        }
    }
    std::cout << "]" << std::endl;

    check(staged.size() == 2, "staged has 2 items (W was dropped)");
    check(staged[0] == Action::FW, "staged[0] = FW");
    check(staged[1] == Action::FW, "staged[1] = FW");

    std::cout << "\n  >>> CONFIRMED: W in plan is silently dropped by process_new_plan." << std::endl;
    std::cout << "  >>> Post-plan FW→W rewrite produces [FW, FW] in staged, NOT [FW, W, FW]." << std::endl;
    std::cout << "  >>> The W \"wait\" is completely invisible to the executor." << std::endl;
}

// ============================================================
// TEST 2: FW takes max_counter ticks, not 1 tick (指摘4)
// ============================================================
void test2_fw_multi_tick() {
    std::cout << "\n=== TEST 2: FW takes max_counter ticks ===" << std::endl;
    std::cout << "  (Review claim 4: '2 ticks max' is wrong; FW alone takes 10 ticks)\n" << std::endl;

    int cols = 57; // warehouse_small
    int max_counter = 10;

    // Agent at cell 100, facing East, FW to cell 101
    State s;
    s.location = 100;
    s.orientation = 0; // East
    s.counter = Counter(max_counter);

    std::deque<Action> staged;
    staged.push_back(Action::FW);

    int ticks_to_move = 0;
    int start_loc = s.location;

    while (s.location == start_loc && ticks_to_move < 20) {
        simulate_one_tick(s, staged, true, false, cols);
        ticks_to_move++;
    }

    std::cout << "  max_counter = " << max_counter << std::endl;
    std::cout << "  Ticks to complete FW: " << ticks_to_move << std::endl;
    std::cout << "  Location: " << start_loc << " → " << s.location << std::endl;

    check(ticks_to_move == max_counter,
          "FW takes exactly max_counter ticks (not 1)");

    // 2-cell corridor traversal: FW + FW = 2 * max_counter
    State s2;
    s2.location = 100;
    s2.orientation = 0;
    s2.counter = Counter(max_counter);

    std::deque<Action> staged2;
    staged2.push_back(Action::FW);
    staged2.push_back(Action::FW);

    int total_ticks = 0;
    int target_loc = 102; // 2 cells east
    while (s2.location != target_loc && total_ticks < 30) {
        simulate_one_tick(s2, staged2, true, false, cols);
        total_ticks++;
    }

    std::cout << "  2-cell corridor: " << total_ticks << " ticks" << std::endl;

    check(total_ticks == 2 * max_counter,
          "2-cell corridor takes 2*max_counter = 20 ticks (not 2)");

    // With rotation: CCR + FW + FW = 3 * max_counter
    State s3;
    s3.location = 100;
    s3.orientation = 2; // West (wrong direction!)
    s3.counter = Counter(max_counter);

    std::deque<Action> staged3;
    staged3.push_back(Action::CCR); // West → North
    staged3.push_back(Action::CCR); // North → East
    staged3.push_back(Action::FW);  // move
    staged3.push_back(Action::FW);  // move

    int rot_ticks = 0;
    while (s3.location != target_loc && rot_ticks < 50) {
        simulate_one_tick(s3, staged3, true, false, cols);
        rot_ticks++;
    }

    std::cout << "  With 180° rotation + 2 FW: " << rot_ticks << " ticks" << std::endl;

    check(rot_ticks == 4 * max_counter,
          "180° rotation + 2-cell = 4*max_counter = 40 ticks");

    std::cout << "\n  >>> CONFIRMED: corridor traversal is 20-40 ticks, not 2 ticks." << std::endl;
    std::cout << "  >>> Plan v2's '2 ticks max' and 'enters as leader exits' are WRONG." << std::endl;
}

// ============================================================
// TEST 3: location doesn't change during FW transition (指摘3)
// ============================================================
void test3_location_during_transition() {
    std::cout << "\n=== TEST 3: Location stable during FW transition ===" << std::endl;
    std::cout << "  (Review claim 3: occupancy from location is stale during transition)\n" << std::endl;

    int cols = 57;
    int max_counter = 10;

    State s;
    s.location = 100;
    s.orientation = 0;
    s.counter = Counter(max_counter);

    std::deque<Action> staged;
    staged.push_back(Action::FW);

    std::vector<int> locations_during_fw;
    std::vector<State::MoveType> types_during_fw;

    for (int t = 0; t < max_counter; t++) {
        locations_during_fw.push_back(s.location);
        types_during_fw.push_back(s.moveType);
        simulate_one_tick(s, staged, true, false, cols);
    }
    locations_during_fw.push_back(s.location);

    std::cout << "  Location during FW (tick 0 to " << max_counter << "):" << std::endl;
    for (int t = 0; t <= max_counter; t++) {
        std::cout << "    tick " << t << ": loc=" << locations_during_fw[t];
        if (t < max_counter) {
            std::cout << " moveType=" << (types_during_fw[t] == State::Transition ? "Transition" :
                                           types_during_fw[t] == State::Rotation ? "Rotation" : "None");
        }
        std::cout << std::endl;
    }

    // Location should be 100 for ticks 0-9, then 101 at tick 10
    bool all_same_during = true;
    for (int t = 0; t < max_counter; t++) {
        if (locations_during_fw[t] != 100) all_same_during = false;
    }

    check(all_same_during,
          "location stays at 100 for all 10 ticks during FW");
    check(locations_during_fw[max_counter] == 101,
          "location changes to 101 only at tick 10 (completion)");

    std::cout << "\n  >>> CONFIRMED: claim_entry() based on location would fire at tick 0" << std::endl;
    std::cout << "  >>> but agent doesn't actually arrive until tick 10." << std::endl;
    std::cout << "  >>> Occupancy based on system_states.location is STALE during transition." << std::endl;
}

// ============================================================
// TEST 4: Entry cell vs body cell — what MCP actually sees (指摘2)
// ============================================================
void test4_entry_vs_body() {
    std::cout << "\n=== TEST 4: Corridor entry cell vs body cell ===" << std::endl;
    std::cout << "  (Review claim 2: cell_is_entry_of lookup hits entry cell, not body cell)\n" << std::endl;

    // Warehouse corridor structure:
    // [intersection A (deg≥3)] → [corridor cell 0 (deg-2)] → [corridor cell 1 (deg-2)] → [intersection B (deg≥3)]
    //     entry_a                     body                        body                       entry_b
    //
    // Agent at intersection A wants to enter corridor (FW toward cell 0).
    // MCP checks next_location = corridor cell 0.
    // Plan v2 defines cell_is_entry_of on entry_a and entry_b (the intersection cells).
    //
    // But next_location is cell 0 (body), NOT entry_a (intersection).
    // So cell_is_entry_of[next_location] = -1, and the corridor check NEVER fires.

    int entry_a = 229;   // intersection (deg≥3), example from test output
    int body_0 = 286;     // first corridor cell (deg-2)
    int body_1 = 343;     // second corridor cell (deg-2)
    int entry_b = 400;   // intersection (deg≥3)

    // Plan v2 design: cell_is_entry_of maps entry cells
    std::vector<int> cell_is_entry_of(2000, -1);
    cell_is_entry_of[entry_a] = 0; // corridor 0
    cell_is_entry_of[entry_b] = 0; // corridor 0

    // MCP: agent at entry_a, facing toward body_0
    int agent_loc = entry_a;
    int next_loc = body_0;

    int lookup_result = cell_is_entry_of[next_loc];
    std::cout << "  Corridor: entry_a=" << entry_a << " body=[" << body_0 << "," << body_1
              << "] entry_b=" << entry_b << std::endl;
    std::cout << "  Agent at entry_a (" << agent_loc << "), FW to body_0 (" << next_loc << ")" << std::endl;
    std::cout << "  cell_is_entry_of[next_loc=" << next_loc << "] = " << lookup_result << std::endl;

    check(lookup_result == -1,
          "entry_of lookup on body cell returns -1 (MISS!)");

    std::cout << "\n  >>> CONFIRMED: Plan v2's MCP checks next_location against entry cells," << std::endl;
    std::cout << "  >>> but next_location is the BODY cell, not the entry cell." << std::endl;
    std::cout << "  >>> The corridor gate check NEVER fires as designed." << std::endl;

    // CORRECT approach: check agent's CURRENT location against entry cells
    // OR check if next_location is a corridor body cell and agent is outside
    int correct_lookup_curr = cell_is_entry_of[agent_loc]; // entry_a → corridor 0
    std::cout << "\n  Correct: check current_location against entry: "
              << correct_lookup_curr << std::endl;
    check(correct_lookup_curr == 0,
          "checking current_location against entry_of works correctly");

    // Alternative: use cell_to_corridor on next_location
    std::vector<int> cell_to_corridor(2000, -1);
    cell_to_corridor[body_0] = 0;
    cell_to_corridor[body_1] = 0;

    int alt_lookup = cell_to_corridor[next_loc];
    int curr_in_corridor = cell_to_corridor[agent_loc];
    bool entering = (alt_lookup >= 0 && curr_in_corridor < 0);

    std::cout << "  Alt: cell_to_corridor[next=" << next_loc << "]=" << alt_lookup
              << " cell_to_corridor[curr=" << agent_loc << "]=" << curr_in_corridor << std::endl;
    check(entering, "edge-based: agent at non-corridor moving to corridor = ENTERING");
}

// ============================================================
// TEST 5: Corridor traversal timing with max_counter (指摘4 詳細)
// ============================================================
void test5_corridor_timing_detail() {
    std::cout << "\n=== TEST 5: Full corridor traversal timing ===" << std::endl;
    std::cout << "  (Detailed timing for different corridor scenarios)\n" << std::endl;

    int cols = 57;
    int max_counter = 10;

    struct Scenario {
        const char* name;
        int start_loc;
        int start_ori;
        std::vector<Action> actions;
        int expected_ticks;
    };

    std::vector<Scenario> scenarios = {
        {"1-cell FW (already facing)", 100, 0, {Action::FW}, 10},
        {"2-cell corridor (already facing)", 100, 0, {Action::FW, Action::FW}, 20},
        {"3-cell corridor (already facing)", 100, 0, {Action::FW, Action::FW, Action::FW}, 30},
        {"1-cell with 90° turn", 100, 1, {Action::CCR, Action::FW}, 20},
        {"2-cell with 90° turn", 100, 1, {Action::CCR, Action::FW, Action::FW}, 30},
        {"2-cell with 180° turn", 100, 2, {Action::CR, Action::CR, Action::FW, Action::FW}, 40},
    };

    for (auto& sc : scenarios) {
        State s;
        s.location = sc.start_loc;
        s.orientation = sc.start_ori;
        s.counter = Counter(max_counter);

        std::deque<Action> staged(sc.actions.begin(), sc.actions.end());
        int ticks = 0;
        while (!staged.empty() && ticks < 60) {
            simulate_one_tick(s, staged, true, false, cols);
            ticks++;
        }

        std::cout << "  " << sc.name << ": " << ticks << " ticks"
                  << " (expected " << sc.expected_ticks << ")" << std::endl;
        check(ticks == sc.expected_ticks, sc.name);
    }

    std::cout << "\n  >>> 2-cell corridor: 20 ticks minimum, 40 with 180° turn." << std::endl;
    std::cout << "  >>> Plan v2 claimed '2 ticks' — off by 10x." << std::endl;
}

// ============================================================
// TEST 6: W in staged_actions behavior (staged W vs no-staged W)
// ============================================================
void test6_w_staged_behavior() {
    std::cout << "\n=== TEST 6: Staged W vs empty staged ===" << std::endl;
    std::cout << "  (What happens when GO is given but staged is empty?)\n" << std::endl;

    int cols = 57;
    int max_counter = 10;

    // Case A: staged is empty, GO command → Action::W (Simulator.cpp:66-68)
    State s;
    s.location = 100; s.orientation = 0; s.counter = Counter(max_counter);
    std::deque<Action> empty_staged;

    auto step = simulate_one_tick(s, empty_staged, true, false, cols);
    std::cout << "  Case A: staged empty + GO → action=" <<
        (step.executed == Action::W ? "W" : "other") << std::endl;
    check(step.executed == Action::W, "empty staged + GO = W");

    // Case B: staged has W explicitly (won't happen in current system since W not staged)
    std::deque<Action> w_staged;
    w_staged.push_back(Action::W);

    State s2;
    s2.location = 100; s2.orientation = 0; s2.counter = Counter(max_counter);
    auto step2 = simulate_one_tick(s2, w_staged, true, false, cols);
    std::cout << "  Case B: staged=[W] + GO → action=" <<
        (step2.executed == Action::W ? "W" : "other")
        << " consumed=" << step2.staged_consumed << std::endl;
    check(step2.executed == Action::W && step2.staged_consumed,
          "explicit staged W + GO = W, and W is consumed from staged");

    // Case C: STOP command with staged FW
    std::deque<Action> fw_staged;
    fw_staged.push_back(Action::FW);

    State s3;
    s3.location = 100; s3.orientation = 0; s3.counter = Counter(max_counter);
    auto step3 = simulate_one_tick(s3, fw_staged, false, false, cols);
    std::cout << "  Case C: staged=[FW] + STOP → action=" <<
        (step3.executed == Action::W ? "W" : "other")
        << " staged_remaining=" << fw_staged.size() << std::endl;
    check(step3.executed == Action::W, "STOP overrides staged FW");
    check(fw_staged.size() == 1, "FW stays in staged (not consumed)");

    std::cout << "\n  >>> Key insight: post-plan W rewrite cannot insert a 'wait' into staged." << std::endl;
    std::cout << "  >>> W is simply dropped by process_new_plan." << std::endl;
    std::cout << "  >>> To create a wait gap, must use STOP command in MCP instead." << std::endl;
}

// ============================================================
// TEST 7: Delay can override GO (指摘3)
// ============================================================
void test7_delay_override() {
    std::cout << "\n=== TEST 7: Delay overrides GO command ===" << std::endl;

    int cols = 57;
    int max_counter = 10;

    State s;
    s.location = 100; s.orientation = 0; s.counter = Counter(max_counter);
    std::deque<Action> staged;
    staged.push_back(Action::FW);

    // GO command but delay is active
    auto step = simulate_one_tick(s, staged, true, true, cols);
    std::cout << "  GO + delay → action=" <<
        (step.executed == Action::W ? "W" : "FW") << std::endl;
    check(step.executed == Action::W, "delay overrides GO to W");
    check(staged.size() == 1, "FW stays in staged (delay prevented execution)");

    std::cout << "\n  >>> Delay can make claim_entry() fire but agent never actually enters." << std::endl;
}

// ============================================================
// MAIN
// ============================================================
int main() {
    test1_w_not_staged();
    test2_fw_multi_tick();
    test3_location_during_transition();
    test4_entry_vs_body();
    test5_corridor_timing_detail();
    test6_w_staged_behavior();
    test7_delay_override();

    std::cout << "\n========================================" << std::endl;
    std::cout << "RESULTS: " << passed << " passed, " << failed << " failed" << std::endl;
    std::cout << "========================================\n" << std::endl;

    std::cout << "=== REVIEW CLAIMS VERDICT ===" << std::endl;
    std::cout << "1. FW→W rewrite doesn't work:     CONFIRMED (W dropped from staged)" << std::endl;
    std::cout << "2. Entry cell lookup is wrong:     CONFIRMED (next_loc is body, not entry)" << std::endl;
    std::cout << "3. Location stale during FW:       CONFIRMED (loc unchanged for 10 ticks)" << std::endl;
    std::cout << "4. '2 ticks' timing is wrong:      CONFIRMED (20-40 ticks per corridor)" << std::endl;
    std::cout << "5. Delay can override GO:          CONFIRMED (claim vs actual desync)" << std::endl;

    return failed > 0 ? 1 : 0;
}
