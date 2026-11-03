// Unit test: direction-aware corridor pressure for scheduler cost function.
// Verifies that tasks routing through congested-direction corridors get higher cost.
//
// Design:
//   ObservedCongestion now tracks corridor_dir_flow[seg_id][0..1]:
//     [0] = agents moving from hub_a toward hub_b
//     [1] = agents moving from hub_b toward hub_a
//
//   gate_pressure_cost uses this to add direction-aware penalty when
//   an agent's likely traversal direction matches the congested direction.
//
// Build: g++ -std=c++17 -o corridor_direction_scheduler_test tests/corridor_direction_scheduler_test.cpp
// Run:   ./corridor_direction_scheduler_test

#include <cassert>
#include <iostream>
#include <vector>
#include <array>
#include <cmath>
#include <algorithm>

// ============================================================
// Simplified corridor direction flow tracking
// ============================================================

struct CorridorDirFlow {
    // Per-segment direction flow counts.
    // flow[seg_id] = {count_a_to_b, count_b_to_a}
    std::vector<std::array<int, 2>> flow;
    int num_segments = 0;

    void init(int n_segments) {
        num_segments = n_segments;
        flow.assign(n_segments, {0, 0});
    }

    void add_flow(int seg_id, int direction, int count = 1) {
        if (seg_id < 0 || seg_id >= num_segments) return;
        if (direction < 0 || direction > 1) return;
        flow[seg_id][direction] += count;
    }

    // Dominant direction flow for a segment.
    int dominant_flow(int seg_id) const {
        if (seg_id < 0 || seg_id >= num_segments) return 0;
        return std::max(flow[seg_id][0], flow[seg_id][1]);
    }

    // Dominant direction index (0 or 1).
    int dominant_dir(int seg_id) const {
        if (seg_id < 0 || seg_id >= num_segments) return 0;
        return (flow[seg_id][1] > flow[seg_id][0]) ? 1 : 0;
    }

    // Direction-aware pressure: extra penalty if traversing in congested direction.
    // Returns 0 if traversing against the dominant flow (good).
    // Returns dominant_flow - minority_flow if traversing WITH the dominant flow (bad).
    float direction_pressure(int seg_id, int traversal_dir) const {
        if (seg_id < 0 || seg_id >= num_segments) return 0.0f;
        int same = flow[seg_id][traversal_dir];
        int opp = flow[seg_id][1 - traversal_dir];
        // Pressure = how much more congested the traversal direction is
        // compared to the opposite. If balanced, no extra penalty.
        int excess = same - opp;
        if (excess <= 0) return 0.0f;
        return std::sqrt(static_cast<float>(excess));
    }

    // Total undirected load (for backward compat with existing gate_pressure_cost).
    int total_load(int seg_id) const {
        if (seg_id < 0 || seg_id >= num_segments) return 0;
        return flow[seg_id][0] + flow[seg_id][1];
    }
};

// ============================================================
// Simplified gate pressure cost with direction awareness
// ============================================================

// Parameters (matching TaskScheduler.cpp)
static constexpr float BETA = 3.0f;
static constexpr float MAX_GATE_PEN = 8.0f;
static constexpr float SEG_CAP = 1.0f;
static constexpr float DIR_WEIGHT = 1.5f;  // weight for direction-aware excess

// Original gate_pressure_cost (no direction awareness)
static float gate_pressure_original(
    const std::vector<int>& path_segments,
    const std::vector<int>& segment_load,
    const std::vector<int>& segment_sizes)
{
    float penalty = 0.0f;
    for (int seg_id : path_segments) {
        float load = static_cast<float>(segment_load[seg_id]);
        float cap = SEG_CAP * std::max(1.0f, static_cast<float>(segment_sizes[seg_id]));
        float excess = std::max(0.0f, load - cap);
        penalty += std::sqrt(excess);
    }
    return std::min(BETA * penalty, MAX_GATE_PEN);
}

// Direction-aware gate_pressure_cost
static float gate_pressure_direction_aware(
    const std::vector<int>& path_segments,
    const std::vector<int>& traversal_dirs,  // direction per segment
    const CorridorDirFlow& dir_flow,
    const std::vector<int>& segment_sizes)
{
    float penalty = 0.0f;
    for (size_t i = 0; i < path_segments.size(); i++) {
        int seg_id = path_segments[i];
        int trav_dir = traversal_dirs[i];

        // Base: total undirected load (backward compat)
        float total = static_cast<float>(dir_flow.total_load(seg_id));
        float cap = SEG_CAP * std::max(1.0f, static_cast<float>(segment_sizes[seg_id]));
        float base_excess = std::max(0.0f, total - cap);

        // Direction-aware: extra penalty for congested direction
        float dir_pressure = dir_flow.direction_pressure(seg_id, trav_dir);

        penalty += std::sqrt(base_excess) + DIR_WEIGHT * dir_pressure;
    }
    return std::min(BETA * penalty, MAX_GATE_PEN);
}

// ============================================================
// Test infrastructure
// ============================================================
static int tests_passed = 0;
static int tests_total = 0;

#define CHECK(cond, msg) do { \
    tests_total++; \
    if (!(cond)) { \
        std::cerr << "FAIL: " << msg << " (line " << __LINE__ << ")" << std::endl; \
        assert(false); \
    } else { \
        tests_passed++; \
    } \
} while(0)

// ============================================================
// Tests
// ============================================================

void test_empty_flow_no_penalty() {
    CorridorDirFlow df;
    df.init(3);
    CHECK(df.direction_pressure(0, 0) == 0.0f, "empty flow: no direction pressure");
    CHECK(df.direction_pressure(0, 1) == 0.0f, "empty flow: no direction pressure");
    CHECK(df.total_load(0) == 0, "empty flow: total load = 0");
    std::cout << "  test_empty_flow_no_penalty: PASSED" << std::endl;
}

void test_balanced_flow_no_penalty() {
    // Balanced flow: 3 agents each way → no directional excess
    CorridorDirFlow df;
    df.init(1);
    df.add_flow(0, 0, 3);
    df.add_flow(0, 1, 3);
    CHECK(df.direction_pressure(0, 0) == 0.0f, "balanced: no excess in dir 0");
    CHECK(df.direction_pressure(0, 1) == 0.0f, "balanced: no excess in dir 1");
    CHECK(df.total_load(0) == 6, "balanced: total = 6");
    std::cout << "  test_balanced_flow_no_penalty: PASSED" << std::endl;
}

void test_unidirectional_flow_penalty() {
    // All 5 agents going direction 0, none in direction 1
    CorridorDirFlow df;
    df.init(1);
    df.add_flow(0, 0, 5);

    // Traversing WITH congestion (dir 0): penalty > 0
    float p0 = df.direction_pressure(0, 0);
    CHECK(p0 > 0.0f, "unidirectional: penalty for going with flow");

    // Traversing AGAINST congestion (dir 1): no penalty
    float p1 = df.direction_pressure(0, 1);
    CHECK(p1 == 0.0f, "unidirectional: no penalty for going against flow");

    // Penalty should be sqrt(5) ≈ 2.24
    CHECK(p0 > 2.0f && p0 < 2.5f, "unidirectional: sqrt(5) ≈ 2.24");

    std::cout << "  test_unidirectional_flow_penalty: PASSED" << std::endl;
}

void test_asymmetric_flow() {
    // 8 agents dir 0, 2 agents dir 1 → excess in dir 0 = 6
    CorridorDirFlow df;
    df.init(1);
    df.add_flow(0, 0, 8);
    df.add_flow(0, 1, 2);

    float p_with = df.direction_pressure(0, 0);    // going with majority
    float p_against = df.direction_pressure(0, 1);  // going against majority

    CHECK(p_with > 0.0f, "asymmetric: penalty for going with majority");
    CHECK(p_against == 0.0f, "asymmetric: no penalty for going against");
    // sqrt(6) ≈ 2.45
    CHECK(p_with > 2.0f && p_with < 3.0f, "asymmetric: sqrt(6) ≈ 2.45");

    CHECK(df.dominant_dir(0) == 0, "dominant dir is 0");
    CHECK(df.dominant_flow(0) == 8, "dominant flow = 8");

    std::cout << "  test_asymmetric_flow: PASSED" << std::endl;
}

void test_direction_aware_vs_original() {
    // Scenario: path crosses 2 segments
    // Segment 0: 6 agents dir 0, 1 agent dir 1 (heavily asymmetric)
    // Segment 1: 2 agents dir 0, 2 agents dir 1 (balanced)
    // Agent traverses both in direction 0.

    CorridorDirFlow df;
    df.init(2);
    df.add_flow(0, 0, 4);
    df.add_flow(0, 1, 1);
    df.add_flow(1, 0, 1);
    df.add_flow(1, 1, 1);

    std::vector<int> path_segments = {0, 1};
    std::vector<int> traversal_dirs = {0, 0};
    std::vector<int> segment_sizes = {3, 3};  // 3 cells each

    // Original: uses total load (5 and 2), ignores direction
    std::vector<int> segment_load = {5, 2};
    float cost_orig = gate_pressure_original(path_segments, segment_load, segment_sizes);

    // Direction-aware: penalizes seg 0 more (going with majority)
    float cost_dir = gate_pressure_direction_aware(
        path_segments, traversal_dirs, df, segment_sizes);

    std::cout << "  original cost: " << cost_orig
              << " direction-aware cost: " << cost_dir << std::endl;

    CHECK(cost_dir > cost_orig,
          "direction-aware should be higher for congested direction");

    // Now if agent traverses in direction 1 (against seg 0 majority):
    std::vector<int> traversal_dirs_against = {1, 1};
    float cost_dir_against = gate_pressure_direction_aware(
        path_segments, traversal_dirs_against, df, segment_sizes);

    std::cout << "  against-direction cost: " << cost_dir_against << std::endl;

    CHECK(cost_dir_against < cost_dir,
          "going against congestion should cost less");

    std::cout << "  test_direction_aware_vs_original: PASSED" << std::endl;
}

void test_penalty_subordinate_to_distance() {
    // Verify direction-aware penalty stays within bounds.
    // Typical task distance: 10-20. MAX_GATE_PEN = 8.0.
    // Direction penalty should not dominate distance.

    CorridorDirFlow df;
    df.init(3);
    // Worst case: 3 heavily congested corridors
    df.add_flow(0, 0, 10);
    df.add_flow(1, 0, 10);
    df.add_flow(2, 0, 10);

    std::vector<int> path_segments = {0, 1, 2};
    std::vector<int> traversal_dirs = {0, 0, 0};
    std::vector<int> segment_sizes = {2, 2, 2};

    float cost = gate_pressure_direction_aware(
        path_segments, traversal_dirs, df, segment_sizes);

    // Should be clamped to MAX_GATE_PEN = 8.0
    CHECK(cost <= MAX_GATE_PEN + 0.01f,
          "direction-aware cost clamped to MAX_GATE_PEN");

    // For a typical distance of 15, penalty should be < 60%
    float typical_distance = 15.0f;
    float ratio = cost / typical_distance;
    CHECK(ratio < 0.60f,
          "direction penalty < 60% of typical distance");

    std::cout << "  penalty=" << cost << " ratio=" << ratio * 100 << "%" << std::endl;
    std::cout << "  test_penalty_subordinate_to_distance: PASSED" << std::endl;
}

void test_traversal_direction_inference() {
    // Test: infer traversal direction from zone path.
    // If agent_zone is closer to hub_a of segment → direction 0 (a→b)
    // If agent_zone is closer to hub_b of segment → direction 1 (b→a)

    // Simplified: segment has cell_a in zone 2, cell_b in zone 5.
    // Path from zone 2 to zone 5 → direction 0 (a→b)
    // Path from zone 5 to zone 2 → direction 1 (b→a)

    struct SimpleSeg {
        int zone_a;  // zone containing cell_a
        int zone_b;  // zone containing cell_b
    };

    auto infer_dir = [](const SimpleSeg& seg, int from_zone, int to_zone) -> int {
        // If from_zone is on the a-side → direction 0 (a→b)
        // If from_zone is on the b-side → direction 1 (b→a)
        // Use simple proximity: closer zone = entry side
        if (from_zone == seg.zone_a || to_zone == seg.zone_b) return 0;
        if (from_zone == seg.zone_b || to_zone == seg.zone_a) return 1;
        return 0;  // default
    };

    SimpleSeg seg = {2, 5};

    CHECK(infer_dir(seg, 2, 5) == 0, "zone 2→5: direction 0 (a→b)");
    CHECK(infer_dir(seg, 5, 2) == 1, "zone 5→2: direction 1 (b→a)");
    CHECK(infer_dir(seg, 2, 3) == 0, "zone 2→3: direction 0 (near a)");
    CHECK(infer_dir(seg, 5, 4) == 1, "zone 5→4: direction 1 (near b)");

    std::cout << "  test_traversal_direction_inference: PASSED" << std::endl;
}

void test_dir_weight_sensitivity() {
    // DIR_WEIGHT controls how much direction matters vs total load.
    // Higher weight → more emphasis on direction.
    // Should be tunable. Test that cost is monotonic in DIR_WEIGHT.

    CorridorDirFlow df;
    df.init(1);
    df.add_flow(0, 0, 8);  // heavily one-directional

    std::vector<int> path = {0};
    std::vector<int> dirs = {0};  // going with majority
    std::vector<int> sizes = {2};

    float costs[5];
    float weights[] = {0.0f, 0.5f, 1.0f, 1.5f, 2.0f};

    for (int i = 0; i < 5; i++) {
        float penalty = 0.0f;
        int seg_id = 0;
        float total = static_cast<float>(df.total_load(seg_id));
        float cap = SEG_CAP * 2.0f;
        float base = std::sqrt(std::max(0.0f, total - cap));
        float dir_p = df.direction_pressure(seg_id, 0);
        penalty = base + weights[i] * dir_p;
        costs[i] = std::min(BETA * penalty, MAX_GATE_PEN);
    }

    for (int i = 1; i < 5; i++) {
        CHECK(costs[i] >= costs[i - 1],
              "cost monotonically increases with DIR_WEIGHT");
    }

    std::cout << "  costs: ";
    for (int i = 0; i < 5; i++) std::cout << weights[i] << "→" << costs[i] << " ";
    std::cout << std::endl;
    std::cout << "  test_dir_weight_sensitivity: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================
int main() {
    std::cout << "=== Corridor Direction Scheduler Test ===" << std::endl;

    test_empty_flow_no_penalty();
    test_balanced_flow_no_penalty();
    test_unidirectional_flow_penalty();
    test_asymmetric_flow();
    test_direction_aware_vs_original();
    test_penalty_subordinate_to_distance();
    test_traversal_direction_inference();
    test_dir_weight_sensitivity();

    std::cout << "\nAll " << tests_passed << "/" << tests_total
              << " tests PASSED." << std::endl;
    return 0;
}
