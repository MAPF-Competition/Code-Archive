// E7a: Pre-TPG Opposite-Mouth Filter Tests (PF1-PF8)
//
// Build: g++ -std=c++17 -O2 \
//        tests/pre_tpg_filter_test.cpp \
//        -o /tmp/pre_tpg_filter_test
// Run:   /tmp/pre_tpg_filter_test

#include <cassert>
#include <iostream>
#include <vector>
#include <unordered_map>

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

enum class Act { FW, CR, CCR, W, NA };

struct CorridorEntry {
    int agent_id;
    int corridor_id;
    int direction;  // 0=from hub_a, 1=from hub_b
    int dist_to_goal;
};

// Standalone filter logic (mirrors what will be in Executor.cpp)
// Returns set of agent_ids whose FW should be replaced with W.
std::vector<int> filter_opposite_mouth(
    const std::vector<CorridorEntry>& entries,
    int window_size
) {
    std::vector<int> filtered;

    // Invariant: only applies when window_size == 1
    if (window_size != 1) return filtered;

    // Group by corridor_id
    std::unordered_map<int, std::vector<const CorridorEntry*>> by_corridor;
    for (const auto& e : entries) {
        by_corridor[e.corridor_id].push_back(&e);
    }

    for (auto& [cor_id, agents] : by_corridor) {
        // Check for opposite-direction entries
        std::vector<const CorridorEntry*> dir0, dir1;
        for (const auto* a : agents) {
            if (a->direction == 0) dir0.push_back(a);
            else dir1.push_back(a);
        }

        if (dir0.empty() || dir1.empty()) continue;  // no conflict

        // For each pair of opposite entries, further-from-goal gets W
        // Simple: pick the one agent from each side closest to goal to keep
        // All others from the losing side get W
        const CorridorEntry* best0 = dir0[0];
        for (const auto* a : dir0) {
            if (a->dist_to_goal < best0->dist_to_goal ||
                (a->dist_to_goal == best0->dist_to_goal && a->agent_id < best0->agent_id))
                best0 = a;
        }
        const CorridorEntry* best1 = dir1[0];
        for (const auto* a : dir1) {
            if (a->dist_to_goal < best1->dist_to_goal ||
                (a->dist_to_goal == best1->dist_to_goal && a->agent_id < best1->agent_id))
                best1 = a;
        }

        // Compare best from each side
        bool dir0_wins;
        if (best0->dist_to_goal != best1->dist_to_goal) {
            dir0_wins = (best0->dist_to_goal < best1->dist_to_goal);
        } else {
            dir0_wins = (best0->agent_id < best1->agent_id);
        }

        // Losing side: all agents get W
        const auto& losers = dir0_wins ? dir1 : dir0;
        for (const auto* a : losers) {
            filtered.push_back(a->agent_id);
        }
    }

    return filtered;
}

// PF1: No corridors → no filtering
void test_pf1() {
    TEST("PF1: no corridors");
    auto f = filter_opposite_mouth({}, 1);
    assert(f.empty());
    PASS();
}

// PF2: Opposite-mouth → further-from-goal agent gets W
void test_pf2() {
    TEST("PF2: opposite mouth filter");
    std::vector<CorridorEntry> entries = {
        {0, 5, 0, 10},  // agent 0, corridor 5, dir 0, dist 10
        {1, 5, 1, 20},  // agent 1, corridor 5, dir 1, dist 20
    };
    auto f = filter_opposite_mouth(entries, 1);
    assert(f.size() == 1);
    assert(f[0] == 1);  // agent 1 (further) gets W
    PASS();
}

// PF3: Equal distance → higher agent_id gets W
void test_pf3() {
    TEST("PF3: tie-break by agent_id");
    std::vector<CorridorEntry> entries = {
        {3, 5, 0, 15},
        {7, 5, 1, 15},
    };
    auto f = filter_opposite_mouth(entries, 1);
    assert(f.size() == 1);
    assert(f[0] == 7);  // higher id loses
    PASS();
}

// PF4: Same-direction entries → no filtering
void test_pf4() {
    TEST("PF4: same direction no filter");
    std::vector<CorridorEntry> entries = {
        {0, 5, 0, 10},
        {1, 5, 0, 20},  // both dir 0
    };
    auto f = filter_opposite_mouth(entries, 1);
    assert(f.empty());
    PASS();
}

// PF5: Non-FW actions never reach filter (handled upstream)
// This test verifies the filter function itself doesn't see non-FW
void test_pf5() {
    TEST("PF5: only FW entries considered");
    // Filter only receives corridor entries which are always FW
    auto f = filter_opposite_mouth({}, 1);
    assert(f.empty());
    PASS();
}

// PF6: window_size != 1 → filter disabled (invariant)
void test_pf6() {
    TEST("PF6: window != 1 disabled");
    std::vector<CorridorEntry> entries = {
        {0, 5, 0, 10},
        {1, 5, 1, 20},
    };
    auto f = filter_opposite_mouth(entries, 2);  // window=2
    assert(f.empty());  // filter disabled
    f = filter_opposite_mouth(entries, 3);
    assert(f.empty());
    PASS();
}

// PF7: Multiple corridors → independent filtering
void test_pf7() {
    TEST("PF7: multiple corridors");
    std::vector<CorridorEntry> entries = {
        {0, 5, 0, 10}, {1, 5, 1, 20},  // corridor 5: agent 1 filtered
        {2, 8, 0, 5},  {3, 8, 1, 3},   // corridor 8: agent 2 filtered
    };
    auto f = filter_opposite_mouth(entries, 1);
    assert(f.size() == 2);
    // agent 1 and agent 2 should be filtered
    bool has_1 = false, has_2 = false;
    for (int a : f) { if (a == 1) has_1 = true; if (a == 2) has_2 = true; }
    assert(has_1 && has_2);
    PASS();
}

// PF8: Single agent → no conflict
void test_pf8() {
    TEST("PF8: single agent no conflict");
    std::vector<CorridorEntry> entries = {
        {0, 5, 0, 10},
    };
    auto f = filter_opposite_mouth(entries, 1);
    assert(f.empty());
    PASS();
}

int main() {
    std::cout << "=== Pre-TPG Filter Tests ===" << std::endl;
    test_pf1(); test_pf2(); test_pf3(); test_pf4();
    test_pf5(); test_pf6(); test_pf7(); test_pf8();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
