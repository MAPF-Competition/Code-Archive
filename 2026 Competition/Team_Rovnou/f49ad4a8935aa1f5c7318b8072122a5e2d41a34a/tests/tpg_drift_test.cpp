// TPG drift & suspect-front detection tests.
// Defines the drift model and suspect classification used by Stage 1 metrics.
//
// Tests D1-D7: DriftInfo computation (location, orientation, counter-frozen)
// Tests S1-S7: Suspect-front classification (head_age, staged prefix, mid-action)
//
// Run: g++ -std=c++17 -O2 -o /tmp/tpg_drift tests/tpg_drift_test.cpp && /tmp/tpg_drift

#include <iostream>
#include <deque>
#include <cmath>
#include <algorithm>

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
// Minimal reproduction of State (from inc/States.h)
// ============================================================
enum class Action { FW, CR, CCR, W, NA };

struct State {
    int location;
    int orientation; // 0=E, 1=S, 2=W, 3=N
    Counter counter;
    bool in_delay = false;
    enum MoveType { Transition, Rotation, None } moveType = None;
};

// ============================================================
// DriftInfo — the drift model under test
// ============================================================
struct DriftInfo {
    int location_dist;    // manhattan(predicted.loc, system.loc)
    bool ori_match;       // predicted.ori == system.ori
    bool is_mid_action;   // system.counter.count > 0 (ANY partial action, including frozen)
    bool full_match;      // location + orientation both match AND not mid-action

    bool is_drifted() const {
        return !full_match && !is_mid_action;
    }
};

// Compute manhattan distance on grid
int manhattan(int loc_a, int loc_b, int cols) {
    int ra = loc_a / cols, ca = loc_a % cols;
    int rb = loc_b / cols, cb = loc_b % cols;
    return std::abs(ra - rb) + std::abs(ca - cb);
}

// Compute DriftInfo for a single agent
DriftInfo compute_drift(const State& predicted, const State& system, int cols) {
    DriftInfo d;
    d.location_dist = manhattan(predicted.location, system.location, cols);
    d.ori_match = (predicted.orientation == system.orientation);
    d.is_mid_action = (system.counter.count > 0);
    d.full_match = (d.location_dist == 0 && d.ori_match && !d.is_mid_action);
    return d;
}

// ============================================================
// Suspect-front detection
// ============================================================
struct SuspectResult {
    bool is_suspect;
    int head_age;
    int expected_travel;
    bool approaching;       // staged prefix approaches target
    bool excluded_mid_action; // was excluded because blocker is mid-action
};

// Compute next FW cell from a state
int next_fw_cell(const State& s, int cols) {
    int moves[4] = {1, cols, -1, -cols};
    return s.location + moves[s.orientation];
}

// Simulate staged prefix to check if agent approaches target
bool staged_approaches_target(const State& blocker, const std::deque<Action>& staged,
                               int target_loc, int cols, int max_steps = 5) {
    int moves[4] = {1, cols, -1, -cols};
    int sim_loc = blocker.location;
    int sim_ori = blocker.orientation;
    int start_dist = manhattan(sim_loc, target_loc, cols);

    int steps = std::min(max_steps, (int)staged.size());
    for (int s = 0; s < steps; s++) {
        if (staged[s] == Action::FW) {
            sim_loc = sim_loc + moves[sim_ori];
        } else if (staged[s] == Action::CR) {
            sim_ori = (sim_ori + 1) % 4;
        } else if (staged[s] == Action::CCR) {
            sim_ori = (sim_ori + 3) % 4;
        }
    }
    int end_dist = manhattan(sim_loc, target_loc, cols);
    return end_dist < start_dist;
}

// Classify a TPG queue front as suspect or live
SuspectResult classify_front(const State& blocker, const std::deque<Action>& blocker_staged,
                              int target_loc, int head_age, int cols, int max_counter = 10) {
    SuspectResult r;
    r.head_age = head_age;
    r.excluded_mid_action = false;
    r.approaching = false;

    // Criterion 0: mid-action exclusion (counter > 0)
    if (blocker.counter.count > 0) {
        r.is_suspect = false;
        r.excluded_mid_action = true;
        r.expected_travel = 0;
        return r;
    }

    // Criterion 1: head_age > expected travel time + slack
    int dist = manhattan(blocker.location, target_loc, cols);
    int action_ticks = std::max(1, max_counter);
    r.expected_travel = dist * action_ticks + 2 * action_ticks; // + slack for 2 rotations
    if (head_age <= r.expected_travel) {
        r.is_suspect = false;
        return r;
    }

    // Criterion 2: staged prefix does not approach target
    r.approaching = staged_approaches_target(blocker, blocker_staged, target_loc, cols);
    if (r.approaching) {
        r.is_suspect = false;
        return r;
    }

    r.is_suspect = true;
    return r;
}

// ============================================================
// Test harness
// ============================================================
int passed = 0, failed = 0;
void check(bool cond, const char* name) {
    if (cond) { std::cout << "  PASS: " << name << std::endl; passed++; }
    else { std::cout << "  FAIL: " << name << std::endl; failed++; }
}

const int COLS = 57;

// ============================================================
// D1: Location drift — basic case
// ============================================================
void test_D1() {
    std::cout << "\n=== D1: Location drift — basic ===" << std::endl;
    State predicted, system;
    predicted.location = 102; predicted.orientation = 0; predicted.counter = Counter(10);
    system.location = 100; system.orientation = 0; system.counter = Counter(10);

    auto d = compute_drift(predicted, system, COLS);
    check(d.location_dist == 2, "location_dist = 2");
    check(d.ori_match == true, "orientation matches");
    check(d.full_match == false, "full_match = false (location differs)");
    check(d.is_mid_action == false, "not mid-action (counter=0)");
    check(d.is_drifted() == true, "IS drifted");
}

// ============================================================
// D2: Orientation-only drift
// ============================================================
void test_D2() {
    std::cout << "\n=== D2: Orientation-only drift ===" << std::endl;
    State predicted, system;
    predicted.location = 100; predicted.orientation = 1; // South
    predicted.counter = Counter(10);
    system.location = 100; system.orientation = 0; // East
    system.counter = Counter(10);

    auto d = compute_drift(predicted, system, COLS);
    check(d.location_dist == 0, "location_dist = 0 (same cell)");
    check(d.ori_match == false, "orientation DIFFERS (South vs East)");
    check(d.full_match == false, "full_match = false");
    check(d.is_drifted() == true, "IS drifted (orientation drift)");

    // Critical: next FW goes to different cells
    int pred_next = next_fw_cell(predicted, COLS);
    int sys_next = next_fw_cell(system, COLS);
    check(pred_next == 100 + COLS, "predicted next FW = South (100+57=157)");
    check(sys_next == 101, "system next FW = East (101)");
    check(pred_next != sys_next, "DIFFERENT next FW cell → ghost TPG entry");
}

// ============================================================
// D3: No drift — full match
// ============================================================
void test_D3() {
    std::cout << "\n=== D3: No drift — full match ===" << std::endl;
    State predicted, system;
    predicted.location = 100; predicted.orientation = 0; predicted.counter = Counter(10);
    system.location = 100; system.orientation = 0; system.counter = Counter(10);

    auto d = compute_drift(predicted, system, COLS);
    check(d.location_dist == 0, "location_dist = 0");
    check(d.ori_match == true, "orientation matches");
    check(d.full_match == true, "full_match = true");
    check(d.is_drifted() == false, "NOT drifted");
}

// ============================================================
// D4: Counter mid-transit (FW in progress)
// ============================================================
void test_D4() {
    std::cout << "\n=== D4: Counter mid-transit (FW in progress) ===" << std::endl;
    State predicted, system;
    predicted.location = 101; predicted.orientation = 0; predicted.counter = Counter(10);
    system.location = 100; system.orientation = 0;
    system.counter = Counter(10); system.counter.count = 5; // halfway
    system.moveType = State::Transition;

    auto d = compute_drift(predicted, system, COLS);
    check(d.location_dist == 1, "location_dist = 1");
    check(d.is_mid_action == true, "IS mid-action (counter=5 > 0)");
    check(d.is_drifted() == false, "NOT drifted (mid-action excluded)");
    std::cout << "  >>> Agent is heading to 101, just hasn't arrived. Not a ghost." << std::endl;
}

// ============================================================
// D5: Mid-rotation counter drift
// ============================================================
void test_D5() {
    std::cout << "\n=== D5: Mid-rotation (CR in progress) ===" << std::endl;
    State predicted, system;
    predicted.location = 100; predicted.orientation = 1; // already rotated to South
    predicted.counter = Counter(10);
    system.location = 100; system.orientation = 0; // still East
    system.counter = Counter(10); system.counter.count = 3; // 3/10 through rotation
    system.moveType = State::Rotation;

    auto d = compute_drift(predicted, system, COLS);
    check(d.ori_match == false, "orientation differs (predicted=S, system=E)");
    check(d.is_mid_action == true, "IS mid-action (counter=3 > 0)");
    check(d.is_drifted() == false, "NOT drifted (mid-rotation excluded)");
    std::cout << "  >>> Agent rotating to South, will arrive in 7 ticks. Not a ghost." << std::endl;
}

// ============================================================
// D6: Counter-frozen state (W/delay interrupted partial action)
// ============================================================
void test_D6() {
    std::cout << "\n=== D6: Counter-frozen (W/delay interrupted FW) ===" << std::endl;
    State predicted, system;
    predicted.location = 101; predicted.orientation = 0; predicted.counter = Counter(10);
    system.location = 100; system.orientation = 0;
    system.counter = Counter(10); system.counter.count = 5; // was mid-FW
    system.moveType = State::None; // W or delay reset moveType to None

    auto d = compute_drift(predicted, system, COLS);
    check(d.location_dist == 1, "location_dist = 1");
    check(d.is_mid_action == true, "IS mid-action (counter=5 > 0, despite moveType=None)");
    check(d.is_drifted() == false, "NOT drifted (counter-frozen excluded)");

    // Verify: moveType alone would miss this
    bool moveType_check_only = (system.moveType == State::Transition ||
                                 system.moveType == State::Rotation);
    check(moveType_check_only == false, "moveType==None would MISS this case");
    check(system.counter.count > 0, "counter.count > 0 catches it correctly");

    std::cout << "  >>> moveType=None BUT counter=5. Agent has partial progress." << std::endl;
    std::cout << "  >>> This is the counter-frozen state from W/delay interruption." << std::endl;
    std::cout << "  >>> Must NOT be flagged as suspect or reanchored." << std::endl;
}

// ============================================================
// D7: Truly idle agent (counter=0, moveType=None) IS drifted
// ============================================================
void test_D7() {
    std::cout << "\n=== D7: Truly idle agent IS drifted ===" << std::endl;
    State predicted, system;
    predicted.location = 102; predicted.orientation = 0; predicted.counter = Counter(10);
    system.location = 100; system.orientation = 0;
    system.counter = Counter(10); // count=0 (default)
    system.moveType = State::None;

    auto d = compute_drift(predicted, system, COLS);
    check(d.location_dist == 2, "location_dist = 2");
    check(d.is_mid_action == false, "NOT mid-action (counter=0)");
    check(d.is_drifted() == true, "IS drifted (genuinely idle, location diverged)");
    std::cout << "  >>> counter=0, moveType=None → truly idle. Drift is real." << std::endl;
}

// ============================================================
// S1: Suspect front — blocker far, not mid-action, not approaching
// ============================================================
void test_S1() {
    std::cout << "\n=== S1: Suspect front (far, idle, not approaching) ===" << std::endl;
    State blocker;
    blocker.location = 200; blocker.orientation = 3; // North
    blocker.counter = Counter(10); // count=0
    blocker.moveType = State::None;

    // target at (7,1)=400, blocker at (3,29)=200 facing North.
    // FW North: 200→143→86→29. Manhattan to 400 INCREASES (going away).
    int target = 400;
    std::deque<Action> staged = {Action::FW, Action::FW, Action::FW}; // goes North, away from target
    int head_age = 500; // well past expected travel

    auto r = classify_front(blocker, staged, target, head_age, COLS);

    int dist = manhattan(200, target, COLS);
    std::cout << "  blocker@200 facing North, target=400, manhattan=" << dist << std::endl;
    std::cout << "  expected_travel=" << r.expected_travel << ", head_age=" << head_age << std::endl;

    check(r.is_suspect == true, "IS suspect (far, old, not approaching)");
    check(r.excluded_mid_action == false, "not excluded by mid-action");
    check(head_age > r.expected_travel, "head_age > expected_travel");
    check(r.approaching == false, "not approaching target (going North, target is South)");
}

// ============================================================
// S2: NOT suspect — blocker mid-action toward target
// ============================================================
void test_S2() {
    std::cout << "\n=== S2: NOT suspect (mid-action, counter>0) ===" << std::endl;

    int target = 120;
    State blocker;
    blocker.location = 119; // adjacent to target
    blocker.orientation = 0; // East → next FW = 120 = target
    blocker.counter = Counter(10); blocker.counter.count = 5; // mid-FW
    blocker.moveType = State::Transition;

    std::deque<Action> staged = {Action::FW};
    int head_age = 5;

    auto r = classify_front(blocker, staged, target, head_age, COLS);
    check(r.is_suspect == false, "NOT suspect");
    check(r.excluded_mid_action == true, "excluded by mid-action (counter=5)");
}

// ============================================================
// S3: NOT suspect — head_age within expected travel
// ============================================================
void test_S3() {
    std::cout << "\n=== S3: NOT suspect (head_age < expected travel) ===" << std::endl;

    int target = 120;
    State blocker;
    blocker.location = 150; blocker.orientation = 0;
    blocker.counter = Counter(10); // count=0

    int dist = manhattan(150, 120, COLS);
    int expected = dist * 10 + 20;
    int head_age = 60; // less than expected

    std::deque<Action> staged = {};
    auto r = classify_front(blocker, staged, target, head_age, COLS);

    std::cout << "  manhattan=" << dist << ", expected=" << expected << ", head_age=" << head_age << std::endl;
    check(head_age <= expected, "head_age <= expected (precondition)");
    check(r.is_suspect == false, "NOT suspect (within travel time)");
}

// ============================================================
// S4: NOT suspect — staged prefix approaches target
// ============================================================
void test_S4() {
    std::cout << "\n=== S4: NOT suspect (staged prefix approaches) ===" << std::endl;

    // blocker at (2,0)=114, target at (2,4)=118. blocker faces East.
    // staged = [FW, FW, FW, FW] → moves 114→115→116→117, approaching 118
    int target = 118;
    State blocker;
    blocker.location = 114; blocker.orientation = 0; // East
    blocker.counter = Counter(10);

    std::deque<Action> staged = {Action::FW, Action::FW, Action::FW, Action::FW};
    int head_age = 200; // well past expected travel

    auto r = classify_front(blocker, staged, target, head_age, COLS);
    check(r.approaching == true, "staged prefix approaches target");
    check(r.is_suspect == false, "NOT suspect (approaching via staged)");
}

// ============================================================
// S5: FALSE POSITIVE — 6+ action approach missed by 5-action window
// ============================================================
void test_S5() {
    std::cout << "\n=== S5: FALSE POSITIVE (5-action window limitation) ===" << std::endl;

    // blocker at (2,0)=114, faces South. target at (2,5)=119.
    // staged = [FW,FW,FW,FW,FW, CR, FW] — first 5 go South, then turn East at action 6
    // 5-action window: 114→171→228→285→342→399 (all going South, AWAY from target)
    // Action 6: CR → face East. Action 7: FW → closer to target row
    // The 5-action prefix misses the eventual approach

    int target = 119;
    State blocker;
    blocker.location = 114; blocker.orientation = 1; // South
    blocker.counter = Counter(10);

    std::deque<Action> staged = {Action::FW, Action::FW, Action::FW, Action::FW, Action::FW,
                                  Action::CR, Action::FW};
    int head_age = 300;

    auto r = classify_front(blocker, staged, target, head_age, COLS);

    // 5-action window: simulate South from 114
    // 114 → 171 → 228 → 285 → 342 (all going South, manhattan to 119 increases)
    check(r.approaching == false, "5-action window does NOT detect eventual approach");
    check(r.is_suspect == true, "classified as suspect (FALSE POSITIVE)");

    std::cout << "  >>> KNOWN LIMITATION: 5-action window misses approach at action 6+." << std::endl;
    std::cout << "  >>> This false positive is accepted and measured by fp_window_limit." << std::endl;
}

// ============================================================
// S6: Orientation-only ghost at front
// ============================================================
void test_S6() {
    std::cout << "\n=== S6: Orientation-only ghost at front ===" << std::endl;

    // Agent A: predicted ori=South, system ori=East. Same cell 100.
    // Predicted FW → 100+57=157 (South). System FW → 101 (East).
    // tpg[157] has ghost entry for A.
    // Another agent blocked at tpg[157]. blocker = A.
    // A is at loc=100. manhattan(100, 157) = 1 (adjacent!).
    // Location-only check would say "blocker is adjacent, not ghost".
    // But A faces East, not South → A's staged goes to 101, not 157.

    int target = 157; // the ghost cell (South of 100)
    State blocker;
    blocker.location = 100; blocker.orientation = 0; // East (NOT South!)
    blocker.counter = Counter(10); // idle

    // A's staged: FW goes East (to 101), not South (to 157)
    std::deque<Action> staged = {Action::FW, Action::FW};
    int head_age = 100;

    auto r = classify_front(blocker, staged, target, head_age, COLS);

    int dist = manhattan(100, 157, COLS);
    std::cout << "  blocker@100 facing East, target=157 (South of 100)" << std::endl;
    std::cout << "  manhattan=" << dist << " (adjacent!)" << std::endl;
    std::cout << "  expected_travel=" << r.expected_travel << ", head_age=" << head_age << std::endl;

    // manhattan=1 → expected=1*10+20=30. head_age=100 > 30 → criterion 1 passes.
    check(head_age > r.expected_travel, "criterion 1: head_age > expected (100 > 30)");

    // staged FW goes East: 100→101→102. Manhattan to 157 INCREASES (1→2→3).
    check(r.approaching == false, "criterion 2: staged goes AWAY from 157 (East, not South)");
    check(r.is_suspect == true, "IS suspect (orientation ghost at adjacent cell)");

    std::cout << "  >>> Location-only check (manhattan=1) would miss this ghost." << std::endl;
    std::cout << "  >>> Staged prefix check catches it: FW goes East, not South." << std::endl;
}

// ============================================================
// S7: NOT suspect — counter-frozen blocker
// ============================================================
void test_S7() {
    std::cout << "\n=== S7: NOT suspect (counter-frozen state) ===" << std::endl;

    int target = 120;
    State blocker;
    blocker.location = 118; // 2 cells from target
    blocker.orientation = 0; // East → heading toward target
    blocker.counter = Counter(10); blocker.counter.count = 7; // was mid-FW, got delayed
    blocker.moveType = State::None; // W/delay reset moveType

    std::deque<Action> staged = {Action::FW, Action::FW};
    int head_age = 30;

    auto r = classify_front(blocker, staged, target, head_age, COLS);
    check(r.is_suspect == false, "NOT suspect");
    check(r.excluded_mid_action == true, "excluded by counter-frozen (counter=7, moveType=None)");

    std::cout << "  >>> moveType=None BUT counter=7. Agent has partial FW progress." << std::endl;
    std::cout << "  >>> Will resume when undelayed. Not a ghost." << std::endl;
}

// ============================================================
// MAIN
// ============================================================
int main() {
    std::cout << "=== TPG Drift & Suspect-Front Detection Tests ===" << std::endl;
    std::cout << "Stage 1 test definitions for metrics implementation.\n" << std::endl;

    // Drift detection tests (D1-D7)
    test_D1();
    test_D2();
    test_D3();
    test_D4();
    test_D5();
    test_D6();
    test_D7();

    // Suspect-front classification tests (S1-S7)
    test_S1();
    test_S2();
    test_S3();
    test_S4();
    test_S5();
    test_S6();
    test_S7();

    std::cout << "\n=== RESULTS: " << passed << " passed, " << failed << " failed ===" << std::endl;

    std::cout << "\n=== KEY FINDINGS ===" << std::endl;
    std::cout << "D1-D3: Basic drift detection (location, orientation, full match)" << std::endl;
    std::cout << "D4-D5: Mid-action exclusion (Transition, Rotation)" << std::endl;
    std::cout << "D6:    Counter-frozen exclusion (moveType=None, counter>0)" << std::endl;
    std::cout << "D7:    Truly idle agent IS drifted (counter=0)" << std::endl;
    std::cout << "S1:    Suspect: far, idle, not approaching" << std::endl;
    std::cout << "S2:    Excluded: mid-action (counter>0)" << std::endl;
    std::cout << "S3:    Excluded: head_age within expected travel" << std::endl;
    std::cout << "S4:    Excluded: staged prefix approaches target" << std::endl;
    std::cout << "S5:    FALSE POSITIVE: 5-action window limitation (known, accepted)" << std::endl;
    std::cout << "S6:    Orientation ghost: location adjacent but staged goes elsewhere" << std::endl;
    std::cout << "S7:    Excluded: counter-frozen (counter>0, moveType=None)" << std::endl;

    std::cout << "\n=== MID-ACTION DETECTION RULE ===" << std::endl;
    std::cout << "is_mid_action = (counter.count > 0)" << std::endl;
    std::cout << "This single predicate covers:" << std::endl;
    std::cout << "  - Transition (FW in progress): moveType=Transition, counter>0" << std::endl;
    std::cout << "  - Rotation (CR in progress):   moveType=Rotation, counter>0" << std::endl;
    std::cout << "  - Counter-frozen (W/delay):    moveType=None, counter>0" << std::endl;
    std::cout << "Using moveType alone MISSES counter-frozen (D6, S7)." << std::endl;

    return (failed > 0) ? 1 : 0;
}
