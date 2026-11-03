// Mouth Queue Intent Tests (MQ1-MQ7)
//
// Verifies entry-intent based mouth queue counting:
// agents are counted only when on a hub cell AND their guide path
// points into the corridor body.
//
// Uses a minimal grid simulation (no dependency on full codebase).
//
// Build: g++ -std=c++17 -O2 \
//        tests/mouth_queue_intent_test.cpp \
//        -o /tmp/mouth_queue_intent_test
// Run:   /tmp/mouth_queue_intent_test

#include <cassert>
#include <iostream>
#include <vector>
#include <array>
#include <unordered_map>
#include <cstdint>
#include <climits>

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// --- Minimal corridor + grid simulation ---

static uint64_t edge_key(int from, int to) {
    return (static_cast<uint64_t>(static_cast<unsigned>(from)) << 32) |
           static_cast<unsigned>(to);
}

struct MiniCorridor {
    int id;
    int hub_a, hub_b;          // junction cells (degree >= 3)
    std::vector<int> body;     // degree-2 cells
};

struct EntryEdgeInfo {
    int corridor_id;
    int direction;  // 0=from hub_a, 1=from hub_b
};

struct MiniGrid {
    int rows, cols;
    std::vector<int> map;  // 0=free, 1=wall
    std::vector<MiniCorridor> corridors;
    std::vector<int> cell_to_corridor;
    std::unordered_map<uint64_t, EntryEdgeInfo> entry_edges;

    std::vector<int> neighbors(int loc) const {
        std::vector<int> n;
        int r = loc / cols, c = loc % cols;
        if (c + 1 < cols && map[loc + 1] == 0) n.push_back(loc + 1);
        if (r + 1 < rows && map[loc + cols] == 0) n.push_back(loc + cols);
        if (c > 0 && map[loc - 1] == 0) n.push_back(loc - 1);
        if (r > 0 && map[loc - cols] == 0) n.push_back(loc - cols);
        return n;
    }

    int check_entering(int curr_loc, int next_loc) const {
        auto it = entry_edges.find(edge_key(curr_loc, next_loc));
        return (it != entry_edges.end()) ? it->second.corridor_id : -1;
    }

    int entry_direction(int curr_loc, int next_loc) const {
        auto it = entry_edges.find(edge_key(curr_loc, next_loc));
        return (it != entry_edges.end()) ? it->second.direction : -1;
    }
};

// Build a test grid:
//
//   0  1  2  3  4
//   5  6  7  8  9
//  10 11 12 13 14
//
// Layout (5x3):
//   . H B B H .    (row 0: cells 0,1,2,3,4 — but 0 is open junction area)
//   . . . . . .    (row 1: all open)
//   . H B H . .    (row 2: cells 10,11,12,13 open, 14 wall)
//
// Corridor 0: body={2,3}, hub_a=1, hub_b=4
// Corridor 1: body={12}, hub_a=11, hub_b=13
//
// Actually let's use a simpler explicit setup:
//
//  5-col grid, 3 rows:
//  Row 0: [J] [H_a0] [B0] [B0] [H_b0]
//  Row 1: [.] [.]    [.]  [.]  [.]
//  Row 2: [.] [H_a1] [B1] [H_b1] [W]
//
//  J=junction, H=hub, B=body, W=wall

MiniGrid build_test_grid() {
    MiniGrid g;
    g.rows = 3; g.cols = 5;
    g.map = {
        0, 0, 0, 0, 0,  // row 0
        0, 0, 0, 0, 0,  // row 1
        0, 0, 0, 0, 1,  // row 2: cell 14 is wall
    };

    // Corridor 0: body={2,3}, hub_a=1, hub_b=4
    MiniCorridor c0;
    c0.id = 0; c0.hub_a = 1; c0.hub_b = 4; c0.body = {2, 3};
    g.corridors.push_back(c0);

    // Corridor 1: body={12}, hub_a=11, hub_b=13
    MiniCorridor c1;
    c1.id = 1; c1.hub_a = 11; c1.hub_b = 13; c1.body = {12};
    g.corridors.push_back(c1);

    // cell_to_corridor
    g.cell_to_corridor.assign(15, -1);
    g.cell_to_corridor[2] = 0;
    g.cell_to_corridor[3] = 0;
    g.cell_to_corridor[12] = 1;

    // entry_edges: hub → body cell = entry
    // Corridor 0: hub_a=1 → body cell 2 (dir 0), hub_b=4 → body cell 3 (dir 1)
    g.entry_edges[edge_key(1, 2)] = {0, 0};
    g.entry_edges[edge_key(4, 3)] = {0, 1};

    // Corridor 1: hub_a=11 → body cell 12 (dir 0), hub_b=13 → body cell 12 (dir 1)
    g.entry_edges[edge_key(11, 12)] = {1, 0};
    g.entry_edges[edge_key(13, 12)] = {1, 1};

    return g;
}

// --- Mouth queue computation (entry-intent based) ---

struct MouthQueueResult {
    std::vector<int> segment_in_body;           // [corridor] → count
    std::vector<std::array<int,2>> mouth_queue; // [corridor][dir] → count
};

// agent_guide_next: for each agent, the next cell on guide path (-1 if none)
MouthQueueResult compute_mouth_queue(
    const MiniGrid& grid,
    const std::vector<int>& agent_locations,
    const std::vector<int>& agent_guide_next  // -1 = no guide path
) {
    int nc = static_cast<int>(grid.corridors.size());
    MouthQueueResult result;
    result.segment_in_body.assign(nc, 0);
    result.mouth_queue.resize(nc);
    for (int c = 0; c < nc; c++) result.mouth_queue[c] = {0, 0};

    for (int i = 0; i < static_cast<int>(agent_locations.size()); i++) {
        int loc = agent_locations[i];

        // Case 1: agent is on a corridor body cell
        int cor = grid.cell_to_corridor[loc];
        if (cor >= 0) {
            result.segment_in_body[cor]++;
            continue;
        }

        // Case 2: agent is on a hub cell — check entry intent
        int guide_next = agent_guide_next[i];
        if (guide_next < 0) continue;  // no guide path

        int entering_cor = grid.check_entering(loc, guide_next);
        if (entering_cor < 0) continue;  // not entering any corridor

        int dir = grid.entry_direction(loc, guide_next);
        if (dir >= 0) {
            result.mouth_queue[entering_cor][dir]++;
        }
    }

    return result;
}

// --- Tests ---

// MQ1: No agents near corridors → all counts zero
void test_mq1_no_agents() {
    TEST("MQ1: no agents near corridors");
    auto grid = build_test_grid();

    // Agent at cell 5 and 10 — neither on corridor nor on hub
    std::vector<int> locs = {5, 10};
    std::vector<int> guide = {6, 11};  // guide paths point away from corridors

    auto result = compute_mouth_queue(grid, locs, guide);

    for (int c = 0; c < 2; c++) {
        assert(result.segment_in_body[c] == 0);
        assert(result.mouth_queue[c][0] == 0);
        assert(result.mouth_queue[c][1] == 0);
    }
    PASS();
}

// MQ2: Agent on hub_a with guide path INTO corridor body → counted
void test_mq2_entry_intent_detected() {
    TEST("MQ2: entry intent detected");
    auto grid = build_test_grid();

    // Agent at hub_a=1 of corridor 0, guide path points to body cell 2
    std::vector<int> locs = {1};
    std::vector<int> guide = {2};  // points into corridor 0 body

    auto result = compute_mouth_queue(grid, locs, guide);

    assert(result.mouth_queue[0][0] == 1);  // dir 0 (from hub_a)
    assert(result.mouth_queue[0][1] == 0);
    assert(result.segment_in_body[0] == 0);
    PASS();
}

// MQ3: Agent on hub_a with guide path AWAY from corridor → NOT counted
void test_mq3_no_intent() {
    TEST("MQ3: no entry intent (guide points away)");
    auto grid = build_test_grid();

    // Agent at hub_a=1 of corridor 0, but guide points to cell 6 (down, not into corridor)
    std::vector<int> locs = {1};
    std::vector<int> guide = {6};  // points away from corridor body

    auto result = compute_mouth_queue(grid, locs, guide);

    assert(result.mouth_queue[0][0] == 0);  // NOT counted
    assert(result.mouth_queue[0][1] == 0);
    PASS();
}

// MQ4: Agent on body cell → segment_in_body increments, mouth_queue unchanged
void test_mq4_body_cell() {
    TEST("MQ4: agent on body cell");
    auto grid = build_test_grid();

    // Agent at body cell 2 of corridor 0
    std::vector<int> locs = {2};
    std::vector<int> guide = {3};  // doesn't matter, body cell path

    auto result = compute_mouth_queue(grid, locs, guide);

    assert(result.segment_in_body[0] == 1);
    assert(result.mouth_queue[0][0] == 0);
    assert(result.mouth_queue[0][1] == 0);
    PASS();
}

// MQ5: Multiple agents at same hub, all with entry intent
void test_mq5_multiple_agents_same_hub() {
    TEST("MQ5: multiple agents at same hub with intent");
    auto grid = build_test_grid();

    // 3 agents at hub_a=1 of corridor 0, all pointing to body cell 2
    std::vector<int> locs = {1, 1, 1};
    std::vector<int> guide = {2, 2, 2};

    auto result = compute_mouth_queue(grid, locs, guide);

    assert(result.mouth_queue[0][0] == 3);
    assert(result.mouth_queue[0][1] == 0);
    PASS();
}

// MQ6: Agent on hub with no guide path (idle/unassigned) → not counted
void test_mq6_idle_agent() {
    TEST("MQ6: idle agent (no guide path)");
    auto grid = build_test_grid();

    // Agent at hub_a=1, but guide_next = -1 (no path)
    std::vector<int> locs = {1};
    std::vector<int> guide = {-1};

    auto result = compute_mouth_queue(grid, locs, guide);

    assert(result.mouth_queue[0][0] == 0);
    assert(result.mouth_queue[0][1] == 0);
    PASS();
}

// MQ7: entry_edges consistency — mouth_queue uses same edge classification
// as check_entering(), verify they agree on all hub→body edges
void test_mq7_entry_edges_consistency() {
    TEST("MQ7: entry_edges consistency with check_entering");
    auto grid = build_test_grid();

    // All hub→body edges should be recognized by both entry_edges and check_entering
    struct TestCase { int hub; int body; int cor; int dir; };
    std::vector<TestCase> cases = {
        {1, 2, 0, 0},    // corridor 0, hub_a → body
        {4, 3, 0, 1},    // corridor 0, hub_b → body
        {11, 12, 1, 0},  // corridor 1, hub_a → body
        {13, 12, 1, 1},  // corridor 1, hub_b → body
    };

    for (const auto& tc : cases) {
        int cor = grid.check_entering(tc.hub, tc.body);
        int dir = grid.entry_direction(tc.hub, tc.body);
        assert(cor == tc.cor);
        assert(dir == tc.dir);
    }

    // Non-entry edges should return -1
    assert(grid.check_entering(5, 6) == -1);   // junction → junction
    assert(grid.check_entering(2, 3) == -1);   // body → body (already inside)
    assert(grid.check_entering(6, 1) == -1);   // not a hub→body edge

    // Now verify mouth_queue agrees: place one agent at each hub pointing in
    std::vector<int> locs;
    std::vector<int> guide;
    for (const auto& tc : cases) {
        locs.push_back(tc.hub);
        guide.push_back(tc.body);
    }

    auto result = compute_mouth_queue(grid, locs, guide);

    // Corridor 0: 1 from hub_a, 1 from hub_b
    assert(result.mouth_queue[0][0] == 1);
    assert(result.mouth_queue[0][1] == 1);
    // Corridor 1: 1 from hub_a, 1 from hub_b
    assert(result.mouth_queue[1][0] == 1);
    assert(result.mouth_queue[1][1] == 1);

    PASS();
}

// Mixed scenario: some agents on body, some with intent, some without
void test_mixed_scenario() {
    TEST("MIXED: body + intent + no-intent + idle");
    auto grid = build_test_grid();

    std::vector<int> locs =  {2,  3,  1,  1,   4,  11,  12,   13,  5};
    std::vector<int> guide = {3,  2,  2,  6,   3,  12,   13,  -1,  6};
    //                        ^body ^body ^intent ^no-intent ^intent ^intent ^body ^idle ^far

    auto result = compute_mouth_queue(grid, locs, guide);

    // Corridor 0: body=2 (cells 2,3), intent_dir0=1 (cell 1→2), intent_dir1=1 (cell 4→3)
    assert(result.segment_in_body[0] == 2);
    assert(result.mouth_queue[0][0] == 1);  // agent at 1, guide→2
    assert(result.mouth_queue[0][1] == 1);  // agent at 4, guide→3

    // Corridor 1: body=1 (cell 12), intent_dir0=1 (cell 11→12)
    assert(result.segment_in_body[1] == 1);
    assert(result.mouth_queue[1][0] == 1);  // agent at 11, guide→12
    assert(result.mouth_queue[1][1] == 0);  // agent at 13, guide→-1 (idle)

    PASS();
}

int main() {
    std::cout << "=== Mouth Queue Intent Tests ===" << std::endl;

    test_mq1_no_agents();
    test_mq2_entry_intent_detected();
    test_mq3_no_intent();
    test_mq4_body_cell();
    test_mq5_multiple_agents_same_hub();
    test_mq6_idle_agent();
    test_mq7_entry_edges_consistency();
    test_mixed_scenario();

    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
