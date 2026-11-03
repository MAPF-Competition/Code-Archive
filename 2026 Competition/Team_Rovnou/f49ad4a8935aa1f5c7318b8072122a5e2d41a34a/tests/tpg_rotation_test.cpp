// TPG suspect-front queue rotation tests (Stage 2).
// Validates rotate_suspect_fronts() correctness and known limitations.
//
// Tests R1-R11: rotation logic, mid-action guards, downstream inversion
//
// Run: g++ -std=c++17 -O2 -o /tmp/tpg_rot tests/tpg_rotation_test.cpp && /tmp/tpg_rot

#include <iostream>
#include <deque>
#include <cmath>
#include <algorithm>
#include <vector>
#include <list>

// ============================================================
// Minimal reproduction of Counter / State / Action
// ============================================================
struct Counter {
    int count;
    int maxCount;
    Counter(int mc = 10) : count(0), maxCount(mc) {}
};

enum class Action { FW, CR, CCR, W, NA };

struct State {
    int location;
    int orientation; // 0=E, 1=S, 2=W, 3=N
    Counter counter;
    bool in_delay = false;
    enum MoveType { Transition, Rotation, None } moveType = None;
};

// ============================================================
// Helpers from Stage 1 (identical to tpg_drift_test.cpp)
// ============================================================
int manhattan(int loc_a, int loc_b, int cols) {
    int ra = loc_a / cols, ca = loc_a % cols;
    int rb = loc_b / cols, cb = loc_b % cols;
    return std::abs(ra - rb) + std::abs(ca - cb);
}

bool staged_approaches_target(const State& blocker, const std::deque<Action>& staged,
                               int target_loc, int cols, int max_steps = 5) {
    int moves[4] = {1, cols, -1, -cols};
    int sim_loc = blocker.location;
    int sim_ori = blocker.orientation;
    int start_dist = manhattan(sim_loc, target_loc, cols);
    int steps = std::min(max_steps, static_cast<int>(staged.size()));
    for (int s = 0; s < steps; s++) {
        if (staged[s] == Action::FW) sim_loc += moves[sim_ori];
        else if (staged[s] == Action::CR) sim_ori = (sim_ori + 1) % 4;
        else if (staged[s] == Action::CCR) sim_ori = (sim_ori + 3) % 4;
    }
    return manhattan(sim_loc, target_loc, cols) < start_dist;
}

// ============================================================
// Simulation environment for rotation tests
// ============================================================
const int COLS = 57;
const int MAP_SIZE = 2000;

struct RotationEnv {
    std::vector<std::list<int>> tpg;
    std::vector<std::pair<int,int>> tpg_front_tracker; // (front_id, tick)
    std::vector<State> system_states;
    std::vector<std::deque<Action>> staged_actions;
    std::vector<int> previous_locations;
    int num_agents;
    int max_counter = 10;
    int current_tick = 0;

    void init(int n) {
        num_agents = n;
        tpg.resize(MAP_SIZE);
        tpg_front_tracker.resize(MAP_SIZE, {-1, 0});
        system_states.resize(n);
        staged_actions.resize(n);
        previous_locations.resize(n, -1);
    }

    // Place agent at location, set as front of tpg[loc]
    void place_agent(int id, int loc, int ori, int counter_val = 0,
                     State::MoveType mt = State::None) {
        system_states[id].location = loc;
        system_states[id].orientation = ori;
        system_states[id].counter = Counter(max_counter);
        system_states[id].counter.count = counter_val;
        system_states[id].moveType = mt;
        previous_locations[id] = loc;
        tpg[loc].push_back(id);
        tpg_front_tracker[loc] = {id, 0}; // became front at tick 0
    }

    // Add agent to a TPG queue (not at physical location — ghost/future entry)
    void add_tpg_entry(int loc, int agent_id, int became_front_tick = 0) {
        bool was_empty = tpg[loc].empty();
        tpg[loc].push_back(agent_id);
        if (was_empty) {
            tpg_front_tracker[loc] = {agent_id, became_front_tick};
        }
    }

    // Set staged actions for an agent
    void set_staged(int id, std::deque<Action> actions) {
        staged_actions[id] = std::move(actions);
    }
};

// ============================================================
// rotate_suspect_fronts() — the function under test
// Mirrors the implementation that will go in Executor.cpp
// ============================================================
struct RotationResult {
    int rotations = 0;
    int fp_avoided = 0; // would have rotated by age-only, but staged prefix saved
};

RotationResult rotate_suspect_fronts(RotationEnv& env) {
    RotationResult result;
    int moves[4] = {1, COLS, -1, -COLS};

    for (int loc = 0; loc < MAP_SIZE; loc++) {
        if (env.tpg[loc].size() < 2) continue;

        int front_agent = env.tpg[loc].front();

        // Guard: do NOT rotate at agent's physical cell
        if (loc == env.previous_locations[front_agent]) continue;

        // Criterion 0: mid-action exclusion (counter > 0)
        if (env.system_states[front_agent].counter.count > 0) continue;

        // Criterion 1: head_age > expected travel + slack
        int head_age = env.current_tick - env.tpg_front_tracker[loc].second;
        int bloc_loc = env.system_states[front_agent].location;
        int mdist = manhattan(bloc_loc, loc, COLS);
        int expected = mdist * env.max_counter + 2 * env.max_counter;
        if (head_age <= expected) continue;

        // Criterion 2: staged prefix does not approach
        bool approaching = staged_approaches_target(
            env.system_states[front_agent],
            env.staged_actions[front_agent],
            loc, COLS);
        if (approaching) {
            result.fp_avoided++;
            continue;
        }

        // Rotate: move front to back
        int suspect_id = env.tpg[loc].front();
        env.tpg[loc].pop_front();
        env.tpg[loc].push_back(suspect_id);
        env.tpg_front_tracker[loc] = {env.tpg[loc].front(), env.current_tick};

        result.rotations++;
    }
    return result;
}

// ============================================================
// MCP decision (simplified)
// ============================================================
enum class Cmd { GO, STOP };
Cmd mcp(int agent_id, const RotationEnv& env) {
    if (env.staged_actions[agent_id].empty()) return Cmd::STOP;
    if (env.staged_actions[agent_id].front() != Action::FW) return Cmd::GO;
    int moves[4] = {1, COLS, -1, -COLS};
    int next_loc = env.system_states[agent_id].location +
                   moves[env.system_states[agent_id].orientation];
    if (env.tpg[next_loc].empty() || env.tpg[next_loc].front() == agent_id)
        return Cmd::GO;
    return Cmd::STOP;
}

// ============================================================
// Test harness
// ============================================================
int passed = 0, failed = 0;
void check(bool cond, const char* name) {
    if (cond) { std::cout << "  PASS: " << name << std::endl; passed++; }
    else { std::cout << "  FAIL: " << name << std::endl; failed++; }
}

// ============================================================
// R1: Suspect front rotated to back
// ============================================================
void test_R1() {
    std::cout << "\n=== R1: Suspect front rotated to back ===" << std::endl;

    RotationEnv env;
    env.init(2);
    env.current_tick = 500;

    // Agent A (suspect) at loc 300=(5,15), far from cell 100=(1,43)
    env.place_agent(0, 300, 1); // South, idle → FW goes to row 6 (away from row 1)
    // Agent B at loc 50
    env.place_agent(1, 50, 0);

    // tpg[100] = [A, B] — A is a ghost entry at cell 100
    env.tpg[100].clear();
    env.add_tpg_entry(100, 0, 0);  // A became front at tick 0 → age=500
    env.add_tpg_entry(100, 1);

    // A's staged goes South (away from 100)
    env.set_staged(0, {Action::FW, Action::FW});

    auto r = rotate_suspect_fronts(env);

    check(r.rotations == 1, "1 rotation performed");
    check(env.tpg[100].front() == 1, "B is now front of tpg[100]");
    check(env.tpg[100].back() == 0, "A pushed to back");
}

// ============================================================
// R2: Live front NOT rotated (adjacent, in transit)
// ============================================================
void test_R2() {
    std::cout << "\n=== R2: Live front NOT rotated ===" << std::endl;

    RotationEnv env;
    env.init(2);
    env.current_tick = 500;

    // Agent A at loc 99, facing East → next FW = 100. Mid-action (counter=5).
    env.place_agent(0, 99, 0, 5, State::Transition);
    env.place_agent(1, 50, 0);

    env.tpg[100].clear();
    env.add_tpg_entry(100, 0, 0);  // age=500, but A is mid-action
    env.add_tpg_entry(100, 1);

    env.set_staged(0, {Action::FW});

    auto r = rotate_suspect_fronts(env);

    check(r.rotations == 0, "no rotation (mid-action, counter=5)");
    check(env.tpg[100].front() == 0, "A stays at front");
}

// ============================================================
// R3: Young front NOT rotated (head_age < expected)
// ============================================================
void test_R3() {
    std::cout << "\n=== R3: Young front NOT rotated ===" << std::endl;

    RotationEnv env;
    env.init(2);
    env.current_tick = 50; // low tick

    // Agent A at loc 200, far from cell 100. But front is young.
    env.place_agent(0, 200, 3);
    env.place_agent(1, 50, 0);

    env.tpg[100].clear();
    env.add_tpg_entry(100, 0, 40); // became front at tick 40 → age=10
    env.add_tpg_entry(100, 1);

    auto r = rotate_suspect_fronts(env);

    // manhattan(200,100,57)=~big. expected = big*10+20. age=10 < expected.
    check(r.rotations == 0, "no rotation (young front, age=10)");
    check(env.tpg[100].front() == 0, "A stays at front");
}

// ============================================================
// R4: Single-element queue NOT rotated
// ============================================================
void test_R4() {
    std::cout << "\n=== R4: Single-element queue NOT rotated ===" << std::endl;

    RotationEnv env;
    env.init(1);
    env.current_tick = 500;

    env.place_agent(0, 300, 3);

    // tpg[100] = [A] — only 1 element
    env.tpg[100].clear();
    env.add_tpg_entry(100, 0, 0);

    auto r = rotate_suspect_fronts(env);

    check(r.rotations == 0, "no rotation (queue size < 2)");
    check(env.tpg[100].front() == 0, "A stays");
}

// ============================================================
// R5: previous_locations guard
// ============================================================
void test_R5() {
    std::cout << "\n=== R5: previous_locations guard ===" << std::endl;

    RotationEnv env;
    env.init(2);
    env.current_tick = 500;

    // Agent A physically at cell 100. previous_locations[0] = 100.
    env.place_agent(0, 100, 0); // this sets previous_locations[0]=100 and tpg[100]=[0]
    env.place_agent(1, 50, 0);

    // tpg[100] = [0, 1]
    env.tpg[100].push_back(1);
    env.tpg_front_tracker[100] = {0, 0}; // old front

    auto r = rotate_suspect_fronts(env);

    // Even though A could match suspect criteria, loc == previous_locations[A]
    check(r.rotations == 0, "no rotation (previous_locations guard)");
    check(env.tpg[100].front() == 0, "A stays at front (physical cell)");
}

// ============================================================
// R6: Multiple suspects in same queue (2 calls)
// ============================================================
void test_R6() {
    std::cout << "\n=== R6: Multiple suspects, 2 calls ===" << std::endl;

    RotationEnv env;
    env.init(3);
    env.current_tick = 600; // must exceed expected travel for agents at 400/500

    // All agents far from cell 100, facing away (South → row increases, away from row 1)
    env.place_agent(0, 400, 1); // South
    env.place_agent(1, 500, 1); // South
    env.place_agent(2, 99, 0);  // East, adjacent → live

    // tpg[100] = [Suspect_0, Suspect_1, Live_2]
    env.tpg[100].clear();
    env.add_tpg_entry(100, 0, 0); // suspect
    env.add_tpg_entry(100, 1, 0); // suspect (behind 0)
    env.add_tpg_entry(100, 2, 0); // live (adjacent)

    // Suspects staged: going North (away from 100)
    env.set_staged(0, {Action::FW, Action::FW});
    env.set_staged(1, {Action::FW, Action::FW});
    // Live agent staged: approaching 100
    env.set_staged(2, {Action::FW});

    // Call 1
    auto r1 = rotate_suspect_fronts(env);
    check(r1.rotations == 1, "call 1: 1 rotation (front suspect rotated)");

    // After call 1: tpg[100] = [Suspect_1, Live_2, Suspect_0]
    check(env.tpg[100].front() == 1, "call 1: agent 1 is new front");

    // Call 2: agent 1 is now front (also suspect)
    env.current_tick = 601; // advance tick so tracker registers new front
    env.tpg_front_tracker[100] = {1, 0}; // 1 has been front since tick 0

    auto r2 = rotate_suspect_fronts(env);
    check(r2.rotations == 1, "call 2: 1 more rotation");

    // After call 2: tpg[100] = [Live_2, Suspect_0, Suspect_1]
    check(env.tpg[100].front() == 2, "call 2: live agent 2 is now front");
    std::cout << "  >>> Both suspects pushed behind live agent." << std::endl;
}

// ============================================================
// R7: Legitimate future front NOT misclassified
// ============================================================
void test_R7() {
    std::cout << "\n=== R7: Legitimate future front NOT misclassified ===" << std::endl;

    RotationEnv env;
    env.init(2);
    env.current_tick = 60;

    // Agent A at loc 150 (8 cells from 100). expected = 8*10+20=100. age=60 < 100.
    int agent_loc = 100 + 8; // loc 108, r=1, c=51
    // Actually let's pick more clearly: A at (4,0)=228, target=100=(1,43)
    // manhattan=|4-1|+|0-43|=3+43=46, expected=46*10+20=480. age=60 < 480.
    env.place_agent(0, 228, 0);
    env.place_agent(1, 50, 0);

    env.tpg[100].clear();
    env.add_tpg_entry(100, 0, 0); // age = 60
    env.add_tpg_entry(100, 1);

    auto r = rotate_suspect_fronts(env);

    check(r.rotations == 0, "no rotation (head_age=60 < expected=480)");
}

// ============================================================
// R8: Downstream order inversion (KNOWN LIMITATION)
// ============================================================
void test_R8() {
    std::cout << "\n=== R8: Downstream order inversion (known limitation) ===" << std::endl;

    // Setup: Agent A (suspect) planned path X → Y.
    // tpg[X] = [A, B], tpg[Y] = [A, B]
    // Rotate A to back at X. B passes X. B arrives at Y: blocked by A.

    RotationEnv env;
    env.init(2);
    env.current_tick = 600; // must exceed expected travel for agent at 400

    int X = 100, Y = 101; // adjacent cells

    // Agent A: suspect. Far from X=100 at loc 400=(7,1), facing South (away).
    env.place_agent(0, 400, 1); // South → row 8, increasing distance from row 1
    env.set_staged(0, {Action::FW, Action::FW});

    // Agent B: at loc 99, facing East → wants to go through X then Y.
    env.place_agent(1, 99, 0);
    env.set_staged(1, {Action::FW, Action::FW}); // 99→100(X)→101(Y)

    // tpg[X] = [A, B]
    env.tpg[X].clear();
    env.add_tpg_entry(X, 0, 0);
    env.add_tpg_entry(X, 1);

    // tpg[Y] = [A, B] — A at Y is "young" (recently added) so rotation skips Y
    env.tpg[Y].clear();
    env.add_tpg_entry(Y, 0, 590); // became front at tick 590 → age=10 < expected → no rotation
    env.add_tpg_entry(Y, 1);

    // Before rotation: B blocked at X
    Cmd before = mcp(1, env);
    check(before == Cmd::STOP, "before rotation: B blocked at X (A is front)");

    // Rotate at X
    auto r = rotate_suspect_fronts(env);
    check(r.rotations == 1, "rotation at X performed");
    check(env.tpg[X].front() == 1, "B is now front at X");

    // B can now pass X
    Cmd after_x = mcp(1, env);
    check(after_x == Cmd::GO, "after rotation: B can pass X");

    // But tpg[Y] still has [A, B]. If B arrives at Y:
    // B checks tpg[Y].front() == A (not B) → STOP
    // Simulate: B moves to X=100. Now B wants to go to Y=101.
    env.system_states[1].location = X;
    env.staged_actions[1].pop_front(); // consumed first FW
    Cmd at_y = mcp(1, env);
    check(at_y == Cmd::STOP, "B blocked at Y (A still front at Y — order inversion)");

    std::cout << "  >>> KNOWN LIMITATION: 1-cell rotation does not fix downstream." << std::endl;
    std::cout << "  >>> B made partial progress (X unblocked) but stuck at Y." << std::endl;
    std::cout << "  >>> Full SES would re-evaluate the entire dependency chain." << std::endl;
}

// ============================================================
// R9: Mid-action agent NOT rotated (counter > 0, FW in progress)
// ============================================================
void test_R9() {
    std::cout << "\n=== R9: Mid-action agent NOT rotated ===" << std::endl;

    RotationEnv env;
    env.init(2);
    env.current_tick = 500;

    // Agent A at loc 99, counter=5 (mid-FW toward 100)
    env.place_agent(0, 99, 0, 5, State::Transition);
    env.place_agent(1, 50, 0);

    env.tpg[100].clear();
    env.add_tpg_entry(100, 0, 0); // old front
    env.add_tpg_entry(100, 1);

    env.set_staged(0, {Action::FW});

    auto r = rotate_suspect_fronts(env);
    check(r.rotations == 0, "no rotation (counter=5, mid-action)");
}

// ============================================================
// R10: Counter-frozen agent NOT rotated (moveType=None, counter>0)
// ============================================================
void test_R10() {
    std::cout << "\n=== R10: Counter-frozen agent NOT rotated ===" << std::endl;

    RotationEnv env;
    env.init(2);
    env.current_tick = 500;

    // Agent A at loc 98, counter=7, moveType=None (W interrupted FW)
    env.place_agent(0, 98, 0, 7, State::None);
    env.place_agent(1, 50, 0);

    env.tpg[100].clear();
    env.add_tpg_entry(100, 0, 0);
    env.add_tpg_entry(100, 1);

    env.set_staged(0, {Action::FW, Action::FW});

    auto r = rotate_suspect_fronts(env);
    check(r.rotations == 0, "no rotation (counter-frozen, counter=7, moveType=None)");
    std::cout << "  >>> moveType=None but counter=7 → still mid-action." << std::endl;
}

// ============================================================
// R11: Orientation-only suspect IS rotated
// ============================================================
void test_R11() {
    std::cout << "\n=== R11: Orientation-only suspect IS rotated ===" << std::endl;

    RotationEnv env;
    env.init(2);
    env.current_tick = 200;

    // Agent A at loc 100, facing East (ori=0). Ghost entry at loc 157 (South of 100).
    // A was predicted to face South, so plan FW went to 100+57=157.
    // But A actually faces East → staged FW goes to 101, not 157.
    env.place_agent(0, 100, 0); // East, idle (counter=0)
    env.place_agent(1, 50, 0);

    // Ghost entry at 157: A planned to go South from 100
    env.tpg[157].clear();
    env.add_tpg_entry(157, 0, 0); // A became front at tick 0 → age=200
    env.add_tpg_entry(157, 1);

    // A's staged: FW East (101), not South (157)
    env.set_staged(0, {Action::FW, Action::FW});

    auto r = rotate_suspect_fronts(env);

    // manhattan(100, 157) = 1 (adjacent!). expected = 1*10+20 = 30. age=200 > 30 → crit 1 pass.
    // staged FW East: 100→101→102. manhattan to 157 increases. → not approaching → crit 2 pass.
    check(r.rotations == 1, "rotation performed (orientation ghost at adjacent cell)");
    check(env.tpg[157].front() == 1, "B is now front at 157");
    std::cout << "  >>> Location-only check (manhattan=1) would have missed this." << std::endl;
    std::cout << "  >>> Staged prefix check caught it: FW goes East, not South." << std::endl;
}

// ============================================================
// MAIN
// ============================================================
int main() {
    std::cout << "=== TPG Suspect-Front Rotation Tests (Stage 2) ===" << std::endl;
    std::cout << "Feature-flagged experimental heuristic.\n" << std::endl;

    test_R1();
    test_R2();
    test_R3();
    test_R4();
    test_R5();
    test_R6();
    test_R7();
    test_R8();
    test_R9();
    test_R10();
    test_R11();

    std::cout << "\n=== RESULTS: " << passed << " passed, " << failed << " failed ===" << std::endl;

    std::cout << "\n=== KEY FINDINGS ===" << std::endl;
    std::cout << "R1:     Suspect front rotated to back" << std::endl;
    std::cout << "R2:     Mid-action (Transition, counter>0) excluded" << std::endl;
    std::cout << "R3:     Young front excluded (head_age < expected)" << std::endl;
    std::cout << "R4:     Single-element queue excluded" << std::endl;
    std::cout << "R5:     previous_locations guard prevents physical cell rotation" << std::endl;
    std::cout << "R6:     Multiple suspects: both pushed behind live agent" << std::endl;
    std::cout << "R7:     Legitimate future front not misclassified" << std::endl;
    std::cout << "R8:     KNOWN LIMITATION: downstream order inversion persists" << std::endl;
    std::cout << "R9:     Mid-action (FW in progress) excluded" << std::endl;
    std::cout << "R10:    Counter-frozen (moveType=None, counter>0) excluded" << std::endl;
    std::cout << "R11:    Orientation ghost at adjacent cell IS rotated" << std::endl;

    return (failed > 0) ? 1 : 0;
}
