// E4a: Versioned TPG Entry Tests
//
// Build: g++ -std=c++17 -O2 \
//        tests/tpg_versioned_test.cpp \
//        -o /tmp/tpg_versioned_test
// Run:   /tmp/tpg_versioned_test

#include <cassert>
#include <iostream>
#include <vector>
#include <list>

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// Versioned TPG entry
struct TPGEntry {
    int agent_id;
    int epoch;       // plan epoch when this entry was created
    bool is_anchor;  // true = current/committed position, never invalidated
};

// Check if entry is stale (old epoch, not anchor)
bool is_stale(const TPGEntry& e, int current_epoch) {
    return !e.is_anchor && e.epoch < current_epoch;
}

// Pop stale entries from front of queue (lazy pruning)
void prune_stale_front(std::list<TPGEntry>& q, int current_epoch) {
    while (!q.empty() && is_stale(q.front(), current_epoch)) {
        q.pop_front();
    }
}

// Get front agent (after pruning stale)
int get_front_agent(std::list<TPGEntry>& q, int current_epoch) {
    prune_stale_front(q, current_epoch);
    return q.empty() ? -1 : q.front().agent_id;
}

// V1: Anchor order preserved — two agents at same cell, both anchors
void test_v1() {
    TEST("V1: anchor order preserved");
    std::list<TPGEntry> q;
    q.push_back({0, 1, true});   // agent 0, epoch 1, anchor
    q.push_back({1, 1, true});   // agent 1, epoch 1, anchor

    assert(get_front_agent(q, 1) == 0);  // agent 0 is front
    assert(q.size() == 2);               // both preserved
    PASS();
}

// V2: Stale future front popped lazily before MCP
void test_v2() {
    TEST("V2: stale front popped lazily");
    std::list<TPGEntry> q;
    q.push_back({5, 1, false});  // stale future (epoch 1)
    q.push_back({3, 2, true});   // live anchor (epoch 2)

    int front = get_front_agent(q, 2);  // current epoch = 2
    assert(front == 3);  // stale agent 5 was popped, live agent 3 is front
    assert(q.size() == 1);
    PASS();
}

// V3: New epoch invalidates old suffix but not anchor
void test_v3() {
    TEST("V3: epoch invalidates suffix not anchor");
    std::list<TPGEntry> q;
    q.push_back({0, 1, true});   // anchor (current position)
    q.push_back({0, 1, false});  // old suffix (epoch 1)
    q.push_back({1, 2, false});  // new suffix (epoch 2)

    // At epoch 2, entry[1] (agent 0, epoch 1, not anchor) is stale
    // But it's not at front, so lazy pruning won't touch it here
    prune_stale_front(q, 2);
    assert(q.front().agent_id == 0);  // anchor stays
    assert(q.size() == 3);            // middle stale not pruned (front-only)

    // After front anchor pops (agent moves), stale becomes front → pruned
    q.pop_front();  // remove anchor
    prune_stale_front(q, 2);
    assert(q.front().agent_id == 1);  // stale was pruned, new entry at front
    assert(q.size() == 1);
    PASS();
}

// V4: Mid-FW anchor survives plan update
void test_v4() {
    TEST("V4: mid-FW anchor survives");
    std::list<TPGEntry> q;
    q.push_back({7, 1, true});  // anchor: agent 7 committed to this cell

    // New plan arrives (epoch 2), but anchor is preserved
    int front = get_front_agent(q, 2);
    assert(front == 7);  // anchor not invalidated by new epoch
    PASS();
}

// V5: previous_location queue front survives after stale pruning
void test_v5() {
    TEST("V5: previous_loc front survives pruning");
    // Simulate: agent 3 at cell X (anchor), followed by ghost agent 5 (stale)
    std::list<TPGEntry> q;
    q.push_back({3, 2, true});   // agent 3, current epoch anchor
    q.push_back({5, 1, false});  // stale ghost

    prune_stale_front(q, 2);
    assert(q.front().agent_id == 3);  // agent 3 is front (anchor)
    // After agent 3 leaves:
    q.pop_front();
    prune_stale_front(q, 2);
    assert(q.empty());  // stale ghost was pruned
    PASS();
}

// V6: Multiple stale entries at front, all pruned
void test_v6() {
    TEST("V6: multiple stale fronts pruned");
    std::list<TPGEntry> q;
    q.push_back({10, 1, false});
    q.push_back({11, 1, false});
    q.push_back({12, 1, false});
    q.push_back({3, 2, true});  // live

    int front = get_front_agent(q, 2);
    assert(front == 3);
    assert(q.size() == 1);
    PASS();
}

// V7: All entries stale → empty queue
void test_v7() {
    TEST("V7: all stale → empty");
    std::list<TPGEntry> q;
    q.push_back({10, 1, false});
    q.push_back({11, 1, false});

    prune_stale_front(q, 2);
    assert(q.empty());
    PASS();
}

// V8: Mixed epochs, only old ones pruned
void test_v8() {
    TEST("V8: mixed epochs");
    std::list<TPGEntry> q;
    q.push_back({1, 3, false});  // epoch 3, not stale at epoch 3
    q.push_back({2, 2, false});  // epoch 2, stale at epoch 3

    prune_stale_front(q, 3);
    assert(q.front().agent_id == 1);  // epoch 3 entry survives
    assert(q.size() == 2);            // entry 2 is behind front, not pruned
    PASS();
}

int main() {
    std::cout << "=== Versioned TPG Entry Tests ===" << std::endl;
    test_v1(); test_v2(); test_v3(); test_v4();
    test_v5(); test_v6(); test_v7(); test_v8();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
