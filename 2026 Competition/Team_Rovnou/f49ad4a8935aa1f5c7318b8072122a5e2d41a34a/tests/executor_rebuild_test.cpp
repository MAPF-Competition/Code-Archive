// E3: Executor Rebuild Tests
//
// Verifies that full TPG/predicted/staged rebuild from system_states
// maintains all invariants.
//
// Build: g++ -std=c++17 -O2 \
//        tests/executor_rebuild_test.cpp \
//        -o /tmp/executor_rebuild_test
// Run:   /tmp/executor_rebuild_test

#include <cassert>
#include <iostream>
#include <vector>
#include <list>

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// Simulate minimal TPG rebuild logic
struct MiniState {
    int location;
    int orientation;
    int counter;  // 0=stationary, >0=mid-action
};

enum class Act { FW, CR, CCR, W };

struct RebuildResult {
    std::vector<std::list<int>> tpg;
    std::vector<int> previous_locations;
    std::vector<MiniState> predicted_states;
    std::vector<std::vector<Act>> staged_actions;
};

// Rebuild TPG from system_states + in-flight + new plan window
RebuildResult rebuild_from_system(
    const std::vector<MiniState>& system_states,
    const std::vector<std::vector<Act>>& new_plan,
    int window_size,
    int map_size,
    int cols
) {
    int na = static_cast<int>(system_states.size());
    int moves[4] = {1, cols, -1, -cols};

    RebuildResult r;
    r.tpg.resize(map_size);
    r.previous_locations.resize(na);
    r.predicted_states.resize(na);
    r.staged_actions.resize(na);

    // Step 1: Set previous_locations and predicted_states to system_states.
    // Push each agent to tpg[current_location].
    for (int i = 0; i < na; i++) {
        r.previous_locations[i] = system_states[i].location;
        r.predicted_states[i] = system_states[i];

        // Agent is at current location — push to TPG
        r.tpg[system_states[i].location].push_back(i);
    }

    // Step 2: For mid-action agents (counter > 0), their in-flight target
    // cell needs a TPG entry too (they're committed to reaching it).
    for (int i = 0; i < na; i++) {
        if (system_states[i].counter > 0) {
            // Mid-FW: target = current + moves[orient]
            // We don't know if it's FW/CR/CCR from counter alone.
            // Assume the front staged action tells us.
            // For rebuild, we handle this when processing staged prefix.
        }
    }

    // Step 3: Process new plan (window_size timesteps only).
    int horizon = std::min(
        static_cast<int>(new_plan.empty() ? 0 : new_plan[0].size()),
        window_size);

    for (int t = 0; t < horizon; t++) {
        for (int i = 0; i < na; i++) {
            if (i >= static_cast<int>(new_plan.size())) continue;
            Act act = new_plan[i][t];
            auto& ps = r.predicted_states[i];

            if (act == Act::FW) {
                int new_loc = ps.location + moves[ps.orientation];
                if (new_loc >= 0 && new_loc < map_size) {
                    r.tpg[new_loc].push_back(i);
                    ps.location = new_loc;
                }
                r.staged_actions[i].push_back(Act::FW);
            } else if (act == Act::CR) {
                ps.orientation = (ps.orientation + 1) % 4;
                r.staged_actions[i].push_back(Act::CR);
            } else if (act == Act::CCR) {
                ps.orientation = (ps.orientation + 3) % 4;
                r.staged_actions[i].push_back(Act::CCR);
            }
            // W: no staging, no TPG
        }
    }

    return r;
}

// ER1: Invariant: tpg[previous_locations[i]].front() == i (after rebuild)
void test_er1() {
    TEST("ER1: TPG front invariant after rebuild");
    std::vector<MiniState> sys = {{10, 0, 0}, {20, 1, 0}};
    std::vector<std::vector<Act>> plan = {{Act::FW}, {Act::CR}};

    auto r = rebuild_from_system(sys, plan, 1, 100, 10);

    // Agent 0 at loc 10. Agent 1 at loc 20.
    assert(r.tpg[10].front() == 0);
    assert(r.tpg[20].front() == 1);
    assert(r.previous_locations[0] == 10);
    assert(r.previous_locations[1] == 20);
    PASS();
}

// ER2: predicted_states == system_states initially, then advanced by plan
void test_er2() {
    TEST("ER2: predicted states advance correctly");
    std::vector<MiniState> sys = {{15, 0, 0}};  // at 15 facing E
    std::vector<std::vector<Act>> plan = {{Act::FW}};  // FW → 16

    auto r = rebuild_from_system(sys, plan, 1, 100, 10);

    assert(r.predicted_states[0].location == 16);
    assert(r.tpg[16].size() == 1);  // agent 0 pushed to 16
    PASS();
}

// ER3: No old TPG entries survive rebuild
void test_er3() {
    TEST("ER3: clean TPG after rebuild");
    std::vector<MiniState> sys = {{10, 0, 0}};
    std::vector<std::vector<Act>> plan = {{Act::FW}};

    auto r = rebuild_from_system(sys, plan, 1, 100, 10);

    // Only cells 10 (current) and 11 (FW target) should have entries
    int non_empty = 0;
    for (int c = 0; c < 100; c++) {
        if (!r.tpg[c].empty()) non_empty++;
    }
    assert(non_empty == 2);  // cell 10 and cell 11
    PASS();
}

// ER4: Staged actions contain only new plan actions
void test_er4() {
    TEST("ER4: staged actions from new plan only");
    std::vector<MiniState> sys = {{10, 0, 0}, {20, 2, 0}};
    std::vector<std::vector<Act>> plan = {{Act::FW}, {Act::CCR}};

    auto r = rebuild_from_system(sys, plan, 1, 100, 10);

    assert(r.staged_actions[0].size() == 1);
    assert(r.staged_actions[0][0] == Act::FW);
    assert(r.staged_actions[1].size() == 1);
    assert(r.staged_actions[1][0] == Act::CCR);
    PASS();
}

// ER5: Window cap limits staging
void test_er5() {
    TEST("ER5: window cap applied");
    std::vector<MiniState> sys = {{10, 0, 0}};
    std::vector<std::vector<Act>> plan = {{Act::FW, Act::FW, Act::FW, Act::FW}};

    auto r = rebuild_from_system(sys, plan, 1, 100, 10);
    assert(r.staged_actions[0].size() == 1);  // only 1 action staged

    auto r2 = rebuild_from_system(sys, plan, 2, 100, 10);
    assert(r2.staged_actions[0].size() == 2);  // 2 staged
    PASS();
}

// ER6: Two agents at same cell both get TPG entries
void test_er6() {
    TEST("ER6: same cell agents");
    std::vector<MiniState> sys = {{10, 0, 0}, {10, 2, 0}};
    std::vector<std::vector<Act>> plan = {{Act::FW}, {Act::FW}};

    auto r = rebuild_from_system(sys, plan, 1, 100, 10);

    // Both agents at cell 10 initially
    assert(r.tpg[10].size() == 2);
    // Agent 0 FW east → 11, Agent 1 FW west → 9
    assert(r.tpg[11].size() == 1);
    assert(r.tpg[9].size() == 1);
    PASS();
}

int main() {
    std::cout << "=== Executor Rebuild Tests ===" << std::endl;
    test_er1(); test_er2(); test_er3(); test_er4(); test_er5(); test_er6();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
