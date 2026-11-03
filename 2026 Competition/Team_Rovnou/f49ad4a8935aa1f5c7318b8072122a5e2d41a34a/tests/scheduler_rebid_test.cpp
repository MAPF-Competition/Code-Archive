// Scheduler Rebidding Solver Tests (RB1-RB6)
//
// Build: g++ -std=c++17 -O2 \
//        tests/scheduler_rebid_test.cpp \
//        -o /tmp/scheduler_rebid_test
// Run:   /tmp/scheduler_rebid_test

#include <cassert>
#include <iostream>
#include <vector>
#include <unordered_set>
#include <unordered_map>
#include <algorithm>
#include <chrono>

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// Minimal rebidding solver (standalone for testing)
struct RBCandidate {
    int agent;
    int task;
    float cost;
};

struct RBResult {
    std::vector<std::pair<int,int>> assignments;  // (agent, task)
    int rounds = 0;
    int conflicts_resolved = 0;
};

// Rebidding conflict resolution:
// Round 0: each agent bids on lowest-cost task
// Round 1+: conflicts (multiple agents on same task) resolved by lowest cost
// Losers re-bid on next-best
// Max 3 rounds, then priority fallback
inline RBResult rebid_assign(
    const std::vector<RBCandidate>& candidates,
    int num_agents,
    int max_rounds = 3
) {
    RBResult result;

    // Build per-agent candidate list sorted by cost
    std::unordered_map<int, std::vector<std::pair<float, int>>> agent_prefs;
    for (const auto& c : candidates) {
        agent_prefs[c.agent].push_back({c.cost, c.task});
    }
    for (auto& [aid, prefs] : agent_prefs) {
        std::sort(prefs.begin(), prefs.end());
    }

    // Per-agent: index into sorted prefs (next to try)
    std::unordered_map<int, int> agent_idx;
    for (auto& [aid, _] : agent_prefs) agent_idx[aid] = 0;

    std::unordered_set<int> assigned_agents;
    std::unordered_set<int> assigned_tasks;
    std::unordered_map<int, int> final_assign;  // agent → task

    for (int round = 0; round < max_rounds; round++) {
        result.rounds = round + 1;

        // Each unassigned agent bids on its current best
        // task → list of (cost, agent) bidders
        std::unordered_map<int, std::vector<std::pair<float, int>>> task_bids;

        for (auto& [aid, prefs] : agent_prefs) {
            if (assigned_agents.count(aid)) continue;
            int idx = agent_idx[aid];
            // Skip tasks already assigned
            while (idx < static_cast<int>(prefs.size()) &&
                   assigned_tasks.count(prefs[idx].second)) {
                idx++;
            }
            agent_idx[aid] = idx;
            if (idx >= static_cast<int>(prefs.size())) continue;

            int task = prefs[idx].second;
            float cost = prefs[idx].first;
            task_bids[task].push_back({cost, aid});
        }

        if (task_bids.empty()) break;

        bool any_conflict = false;
        for (auto& [task, bids] : task_bids) {
            // Sort by cost: lowest wins
            std::sort(bids.begin(), bids.end());
            int winner = bids[0].second;

            // Assign winner
            final_assign[winner] = task;
            assigned_agents.insert(winner);
            assigned_tasks.insert(task);

            // Losers advance their index
            for (size_t i = 1; i < bids.size(); i++) {
                int loser = bids[i].second;
                agent_idx[loser]++;  // try next candidate
                result.conflicts_resolved++;
                any_conflict = true;
            }
        }

        if (!any_conflict) break;
    }

    // Fallback: any remaining unassigned agent gets best available
    for (auto& [aid, prefs] : agent_prefs) {
        if (assigned_agents.count(aid)) continue;
        for (int idx = agent_idx[aid]; idx < static_cast<int>(prefs.size()); idx++) {
            int task = prefs[idx].second;
            if (!assigned_tasks.count(task)) {
                final_assign[aid] = task;
                assigned_agents.insert(aid);
                assigned_tasks.insert(task);
                break;
            }
        }
    }

    for (auto& [a, t] : final_assign) {
        result.assignments.push_back({a, t});
    }
    return result;
}

// RB1: No conflicts → all agents get first choice
void test_rb1() {
    TEST("RB1: no conflicts");
    std::vector<RBCandidate> cands = {
        {0, 10, 5.0f}, {0, 11, 8.0f},
        {1, 12, 3.0f}, {1, 13, 7.0f},
    };
    auto r = rebid_assign(cands, 2);
    assert(r.assignments.size() == 2);
    assert(r.conflicts_resolved == 0);
    // Agent 0 gets task 10 (lowest cost), agent 1 gets task 12
    for (auto& [a, t] : r.assignments) {
        if (a == 0) assert(t == 10);
        if (a == 1) assert(t == 12);
    }
    PASS();
}

// RB2: Two agents bid on same task → lower-cost wins
void test_rb2() {
    TEST("RB2: conflict resolution");
    std::vector<RBCandidate> cands = {
        {0, 10, 5.0f}, {0, 11, 8.0f},
        {1, 10, 3.0f}, {1, 11, 9.0f},
    };
    auto r = rebid_assign(cands, 2);
    assert(r.assignments.size() == 2);
    assert(r.conflicts_resolved >= 1);
    // Agent 1 wins task 10 (cost 3 < 5), agent 0 gets task 11
    for (auto& [a, t] : r.assignments) {
        if (a == 0) assert(t == 11);
        if (a == 1) assert(t == 10);
    }
    PASS();
}

// RB3: Chain conflict
void test_rb3() {
    TEST("RB3: chain conflict");
    std::vector<RBCandidate> cands = {
        {0, 10, 2.0f}, {0, 11, 5.0f}, {0, 12, 9.0f},
        {1, 10, 3.0f}, {1, 11, 4.0f}, {1, 12, 8.0f},
        {2, 11, 1.0f}, {2, 12, 6.0f},
    };
    auto r = rebid_assign(cands, 3);
    assert(r.assignments.size() == 3);
    // Agent 0 wins 10 (cost 2), Agent 2 wins 11 (cost 1),
    // Agent 1 loses both → gets 12
    for (auto& [a, t] : r.assignments) {
        if (a == 0) assert(t == 10);
        if (a == 1) assert(t == 12);
        if (a == 2) assert(t == 11);
    }
    PASS();
}

// RB4: No double assignment
void test_rb4() {
    TEST("RB4: no double assignment");
    std::vector<RBCandidate> cands;
    for (int a = 0; a < 20; a++) {
        for (int t = 100; t < 120; t++) {
            cands.push_back({a, t, static_cast<float>((a + t) % 17)});
        }
    }
    auto r = rebid_assign(cands, 20);
    std::unordered_set<int> a_set, t_set;
    for (auto& [a, t] : r.assignments) {
        assert(!a_set.count(a));
        assert(!t_set.count(t));
        a_set.insert(a); t_set.insert(t);
    }
    assert(r.assignments.size() == 20);
    PASS();
}

// RB5: Performance — 200 agents × 8 candidates
void test_rb5() {
    TEST("RB5: 200 agents performance");
    std::vector<RBCandidate> cands;
    for (int a = 0; a < 200; a++) {
        for (int k = 0; k < 8; k++) {
            int t = (a * 3 + k * 7) % 200 + 1000;
            cands.push_back({a, t, static_cast<float>(a + k * 5)});
        }
    }
    auto t0 = std::chrono::steady_clock::now();
    auto r = rebid_assign(cands, 200);
    auto t1 = std::chrono::steady_clock::now();
    auto us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
    std::cout << "PASS (" << us << "us, assigned=" << r.assignments.size()
              << " rounds=" << r.rounds
              << " conflicts=" << r.conflicts_resolved << ")" << std::endl;
    pass_count++;
    assert(us < 10000);  // <10ms
}

// RB6: Fallback when all candidates taken
void test_rb6() {
    TEST("RB6: fallback");
    std::vector<RBCandidate> cands = {
        {0, 10, 1.0f},
        {1, 10, 2.0f},  // only has task 10
    };
    auto r = rebid_assign(cands, 2);
    // Agent 0 gets 10, agent 1 has no fallback → only 1 assigned
    assert(r.assignments.size() == 1);
    PASS();
}

int main() {
    std::cout << "=== Scheduler Rebidding Tests ===" << std::endl;
    test_rb1(); test_rb2(); test_rb3(); test_rb4(); test_rb5(); test_rb6();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
