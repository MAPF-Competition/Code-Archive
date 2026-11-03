// Unit test for src/dp_fork/idle_dwell.h — per-map idle-agent DWELL DISPERSAL
// (LORR_IDLE_DWELL, default OFF, room-only per-map default once validated).
//
// PROBLEM (verified on room-64-64-16, room-example_150): with cap=100 and 150
// agents, ~50 agents (id >= cap) are permanently idle and park at their SPAWN
// cell (planner.cpp:122 dummy_goals[i] = start_states[i].location). They become
// motionless "movable obstacles" sitting in the room INTERIORS the active fleet
// must flow through (door -> interior -> door). The user's principle: idle
// robots must NOT dwell where they block the passages/flow.
//
// FIX (Policy B): for an idle agent, choose a dwell cell that is (1) NOT a
// 1-wide passage/door, (2) at least `clearance` cells away from any passage,
// (3) as PERIPHERAL as possible (wall-adjacent => out of the central door-to-
// door flow), spread across agents so they do not pile on one cell. Pure,
// deterministic, map-only geometry — no framework deps, no RNG, no clock.
//
// t-wada TDD: this test is written FIRST and defines the dwell contract before
// any implementation. Compiled standalone by `make test-standalone`:
//   g++ -std=c++17 -O2 tests/idle_dwell_test.cpp -o /tmp/idle_dwell_test
// Gate arms (env reads are cached, so each gate state needs its own process):
//   /tmp/idle_dwell_test                 (gate unset -> follows map_default)
//   LORR_IDLE_DWELL=on  ... on           (env forces ON)
//   LORR_IDLE_DWELL=off ... off          (env forces OFF, overrides map_default)

#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "../src/dp_fork/idle_dwell.h"

using namespace DPFork::IdleDwell;

static int g_checks = 0;
#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        ++g_checks;                                                            \
        if (!(cond)) {                                                         \
            std::fprintf(stderr, "FAIL: %s (line %d)\n", (msg), __LINE__);     \
            std::abort();                                                      \
        }                                                                      \
    } while (0)

// Build a 0=free / 1=wall map from an ASCII picture ('.'=free, '#'=wall).
// Returns row-major std::vector<int>; sets rows/cols.
static std::vector<int> make_map(const std::vector<std::string>& pic,
                                 int& rows, int& cols) {
    rows = static_cast<int>(pic.size());
    cols = rows > 0 ? static_cast<int>(pic[0].size()) : 0;
    std::vector<int> m(static_cast<std::size_t>(rows) * cols, 1);
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
            m[r * cols + c] = (pic[r][c] == '.') ? 0 : 1;
    return m;
}
static int rc(int r, int c, int cols) { return r * cols + c; }

// Two rooms (left/right) joined by ONE 1-wide vertical-wall door at (3,4).
// Border is wall; column 4 is wall except the door row.
//   c: 0 1 2 3 4 5 6 7 8
//   r0 # # # # # # # # #
//   r1 # . . . # . . . #
//   r2 # . . . # . . . #
//   r3 # . . . . . . . #   <- (3,4) is the door (vert-pinched by (2,4),(4,4))
//   r4 # . . . # . . . #
//   r5 # . . . # . . . #
//   r6 # # # # # # # # #
static const std::vector<std::string> kTwoRoom = {
    "#########",
    "#...#...#",
    "#...#...#",
    "#.......#",
    "#...#...#",
    "#...#...#",
    "#########",
};

static void test_is_passage() {
    int rows, cols;
    auto m = make_map(kTwoRoom, rows, cols);
    // (3,4) is a genuine 1-wide door (vertical neighbours are walls).
    CHECK(is_passage(m, rows, cols, rc(3, 4, cols)), "door is a passage");
    // An open interior cell is NOT a passage.
    CHECK(!is_passage(m, rows, cols, rc(2, 2, cols)), "interior not passage");
    // A wall cell is never a passage.
    CHECK(!is_passage(m, rows, cols, rc(0, 0, cols)), "wall not passage");
    // A corner-room cell (2 wall neighbours, but not pinched on an axis) is
    // peripheral but NOT a passage.
    CHECK(!is_passage(m, rows, cols, rc(1, 1, cols)), "corner not passage");
}

static void test_blocked_neighbors() {
    int rows, cols;
    auto m = make_map(kTwoRoom, rows, cols);
    // Open interior: 0 blocked 4-neighbours.
    CHECK(blocked_neighbors(m, rows, cols, rc(2, 2, cols)) == 0, "interior 0");
    // Room corner (1,1): up and left are walls => 2 blocked.
    CHECK(blocked_neighbors(m, rows, cols, rc(1, 1, cols)) == 2, "corner 2");
    // Edge (1,2): up is wall => 1 blocked.
    CHECK(blocked_neighbors(m, rows, cols, rc(1, 2, cols)) == 1, "edge 1");
}

static void test_dist_to_passage() {
    int rows, cols;
    auto m = make_map(kTwoRoom, rows, cols);
    const int door = rc(3, 4, cols);
    CHECK(dist_to_passage(m, rows, cols, door, 16) == 0, "door dist 0");
    // (3,3) is adjacent to the door.
    CHECK(dist_to_passage(m, rows, cols, rc(3, 3, cols), 16) == 1, "adj dist 1");
    // A far corner is >= 2 from the only passage.
    CHECK(dist_to_passage(m, rows, cols, rc(1, 1, cols), 16) >= 2, "corner >=2");
}

// CORE CONTRACT 1: an idle agent on/near a passage is relocated to a cell that
// is non-passage and at least `clearance` away from any passage.
static void test_dwell_clears_passage() {
    int rows, cols;
    auto m = make_map(kTwoRoom, rows, cols);
    const int clearance = 2, radius = 16;
    for (int spawn : {rc(3, 4, cols), rc(3, 3, cols), rc(3, 5, cols)}) {
        int t = dwell_target(m, rows, cols, /*agent_id=*/7, spawn, clearance,
                             radius);
        CHECK(t >= 0 && t < rows * cols, "target in range");
        CHECK(m[t] == 0, "target walkable");
        CHECK(!is_passage(m, rows, cols, t), "target not a passage");
        CHECK(dist_to_passage(m, rows, cols, t, 16) >= clearance,
              "target clears the passage by >= clearance");
    }
}

// CORE CONTRACT 2: an idle agent in the open INTERIOR is pushed toward the
// PERIPHERY (a wall-adjacent cell, out of the door-to-door flow).
static void test_dwell_prefers_periphery() {
    int rows, cols;
    auto m = make_map(kTwoRoom, rows, cols);
    const int interior = rc(2, 2, cols);  // 0 blocked neighbours (mid-room)
    int t = dwell_target(m, rows, cols, /*agent_id=*/3, interior, 2, 16);
    CHECK(blocked_neighbors(m, rows, cols, t) >= 1,
          "interior agent moved to a peripheral (wall-adjacent) cell");
    CHECK(!is_passage(m, rows, cols, t), "periphery target not a passage");
}

// CORE CONTRACT 3: deterministic — identical args yield identical cells.
static void test_determinism() {
    int rows, cols;
    auto m = make_map(kTwoRoom, rows, cols);
    int a = dwell_target(m, rows, cols, 11, rc(2, 2, cols), 2, 16);
    int b = dwell_target(m, rows, cols, 11, rc(2, 2, cols), 2, 16);
    CHECK(a == b, "same args -> same target");
}

// CORE CONTRACT 4: spread — different agents at the same spawn tend to get
// different dwell cells (so 50 idle agents do not pile onto one corner).
static void test_spread() {
    int rows, cols;
    auto m = make_map(kTwoRoom, rows, cols);
    const int spawn = rc(2, 2, cols);
    int seen_distinct = 0, prev = -999;
    bool any_diff = false;
    for (int id = 0; id < 8; ++id) {
        int t = dwell_target(m, rows, cols, id, spawn, 2, 16);
        if (id > 0 && t != prev) any_diff = true;
        prev = t;
        (void)seen_distinct;
    }
    CHECK(any_diff, "different agent ids spread across distinct dwell cells");
}

// CORE CONTRACT 5: no-op safety. Out-of-range spawn is returned unchanged; a
// map where every walkable cell is a passage (a 1-wide corridor) yields no
// eligible cell, so the spawn is kept (never crash, never invent a cell).
static void test_noop_safety() {
    int rows, cols;
    auto m = make_map(kTwoRoom, rows, cols);
    CHECK(dwell_target(m, rows, cols, 1, -5, 2, 16) == -5, "oob spawn kept");
    CHECK(dwell_target(m, rows, cols, 1, 999999, 2, 16) == 999999,
          "huge spawn kept");

    // A 1xN open corridor: every cell is vertically pinched => a passage.
    std::vector<std::string> corridor = {"....."};
    int cr, cc;
    auto cm = make_map(corridor, cr, cc);
    const int spawn = rc(0, 2, cc);
    int t = dwell_target(cm, cr, cc, 4, spawn, 2, 16);
    CHECK(t == spawn, "all-passage map: spawn kept (no eligible dwell)");
}

// CORE CONTRACT 6: an idle agent ALREADY peripheral and clear of passages is
// left where it is (minimal perturbation — do not move what is already good).
static void test_already_good_unchanged() {
    int rows, cols;
    auto m = make_map(kTwoRoom, rows, cols);
    const int corner = rc(1, 1, cols);  // 2 walls, far from the door
    int t = dwell_target(m, rows, cols, 9, corner, 2, 16);
    CHECK(t == corner, "already-peripheral, passage-clear agent unchanged");
}

// GATE: LORR_IDLE_DWELL three-state (env on/off wins, else per-map default).
static void test_gate(const char* arm) {
    if (std::strcmp(arm, "on") == 0) {
        CHECK(enabled(), "env on -> enabled");
    } else if (std::strcmp(arm, "off") == 0) {
        map_default() = true;  // even with map default ON, env off wins
        CHECK(!enabled(), "env off overrides map default");
    } else {
        // unset: follows the per-map default.
        CHECK(!enabled(), "unset + default false -> disabled");
        map_default() = true;
        CHECK(enabled(), "unset + default true -> enabled");
        map_default() = false;
    }
}

int main(int argc, char** argv) {
    test_is_passage();
    test_blocked_neighbors();
    test_dist_to_passage();
    test_dwell_clears_passage();
    test_dwell_prefers_periphery();
    test_determinism();
    test_spread();
    test_noop_safety();
    test_already_good_unchanged();
    test_gate(argc > 1 ? argv[1] : "unset");
    std::printf("idle_dwell: OK (%d checks, arm=%s)\n", g_checks,
                argc > 1 ? argv[1] : "unset");
    return 0;
}
