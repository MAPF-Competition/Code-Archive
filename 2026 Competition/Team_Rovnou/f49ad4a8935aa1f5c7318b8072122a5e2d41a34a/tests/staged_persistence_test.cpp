// Verify: Does truncating a NEW plan to all-W make the agent idle?
// Or do OLD staged_actions persist and continue executing?
//
// This is the CRITICAL gap identified in the v4 plan review.
//
// Run: g++ -std=c++17 -O2 -o /tmp/staged_test tests/staged_persistence_test.cpp && /tmp/staged_test

#include <iostream>
#include <vector>
#include <deque>
#include <cassert>

enum class Action { FW, CR, CCR, W, NA };

int passed = 0, failed = 0;
void check(bool cond, const char* name) {
    if (cond) { std::cout << "  PASS: " << name << std::endl; passed++; }
    else { std::cout << "  FAIL: " << name << std::endl; failed++; }
}

// ============================================================
// Exact reproduction of process_new_plan staged logic
// (src/Executor.cpp:23-68)
// ============================================================
struct PlanResult {
    std::vector<int> predicted_locs;
    std::vector<int> predicted_oris;
    std::vector<std::deque<int>> tpg; // tpg[loc] = agent ids
};

PlanResult process_new_plan(
    std::vector<std::vector<Action>>& plan,
    std::vector<int>& predicted_locs,     // IN/OUT: carries over from previous
    std::vector<int>& predicted_oris,     // IN/OUT: carries over from previous
    std::vector<std::deque<Action>>& staged_actions, // IN/OUT: APPENDED to
    std::vector<std::deque<int>>& tpg,    // IN/OUT: APPENDED to
    int cols,
    bool is_first_call)
{
    int moves[4] = {1, cols, -1, -cols};
    int n = plan.size();
    int steps = plan[0].size();

    // Line 29-36: only on first call (timestep 0)
    if (is_first_call) {
        for (int i = 0; i < n; i++) {
            tpg[predicted_locs[i]].push_back(i);
        }
    }

    // curr_states starts from predicted_states (line 29)
    auto curr_locs = predicted_locs;
    auto curr_oris = predicted_oris;

    for (int t = 0; t < steps; t++) {
        for (int i = 0; i < n; i++) {
            int loc = curr_locs[i];
            int ori = curr_oris[i];

            if (plan[i][t] == Action::FW) {
                int new_loc = loc + moves[ori];
                curr_locs[i] = new_loc;
                tpg[new_loc].push_back(i); // TPG entry APPENDED
            } else if (plan[i][t] == Action::CR) {
                curr_oris[i] = (ori + 1) % 4;
            } else if (plan[i][t] == Action::CCR) {
                curr_oris[i] = (ori + 3) % 4;
            }

            predicted_locs[i] = curr_locs[i];
            predicted_oris[i] = curr_oris[i];

            // Line 64: W and NA are NOT added to staged
            if (plan[i][t] != Action::W && plan[i][t] != Action::NA) {
                staged_actions[i].push_back(plan[i][t]); // APPEND!
            }
        }
    }

    PlanResult r;
    r.predicted_locs = predicted_locs;
    r.predicted_oris = predicted_oris;
    return r;
}

// ============================================================
// TEST 1: Old staged persists across planning cycles
// ============================================================
void test1_old_staged_persists() {
    std::cout << "=== TEST 1: Old staged_actions persist ===" << std::endl;
    std::cout << "  (Review claim: truncation only stops NEW additions)\n" << std::endl;

    int cols = 57;
    int n = 1;

    std::vector<int> pred_locs = {100};
    std::vector<int> pred_oris = {0}; // East
    std::vector<std::deque<Action>> staged(n);
    std::vector<std::deque<int>> tpg(2000);

    // === Planning cycle 1: plan = [FW, FW] ===
    std::vector<std::vector<Action>> plan1 = {{Action::FW, Action::FW}};
    process_new_plan(plan1, pred_locs, pred_oris, staged, tpg, cols, true);

    std::cout << "  After cycle 1 (plan=[FW,FW]):" << std::endl;
    std::cout << "    staged size: " << staged[0].size() << std::endl;
    std::cout << "    predicted loc: " << pred_locs[0] << std::endl;
    std::cout << "    TPG[101]: " << tpg[101].size() << " entries" << std::endl;
    std::cout << "    TPG[102]: " << tpg[102].size() << " entries" << std::endl;

    check(staged[0].size() == 2, "cycle 1: staged has 2 FW actions");
    check(pred_locs[0] == 102, "cycle 1: predicted at 102");

    // Simulate: agent executes first FW (consumes staged[0])
    // After 10 ticks, agent at 101, staged = [FW]
    staged[0].pop_front(); // simulate consuming first FW
    std::cout << "\n  After executing first FW:" << std::endl;
    std::cout << "    staged size: " << staged[0].size() << std::endl;

    // === Planning cycle 2: we TRUNCATE new plan to [W, W] ===
    std::vector<std::vector<Action>> plan2 = {{Action::W, Action::W}};
    // pred_locs is still at 102 (from previous predicted_states!)
    // This means process_new_plan starts from 102, not from actual 101
    process_new_plan(plan2, pred_locs, pred_oris, staged, tpg, cols, false);

    std::cout << "\n  After cycle 2 (truncated plan=[W,W]):" << std::endl;
    std::cout << "    staged size: " << staged[0].size() << std::endl;
    std::cout << "    predicted loc: " << pred_locs[0] << std::endl;

    // KEY CHECK: Does old FW remain in staged?
    check(staged[0].size() == 1,
          "OLD FW PERSISTS in staged after truncation!");
    check(staged[0].front() == Action::FW,
          "the remaining action is FW (from cycle 1)");

    std::cout << "\n  >>> CONFIRMED: Truncation does NOT clear old staged." << std::endl;
    std::cout << "  >>> Agent still has 1 old FW → will continue moving!" << std::endl;
    std::cout << "  >>> The v4 plan's core assumption is WRONG." << std::endl;
}

// ============================================================
// TEST 2: TPG entries also persist
// ============================================================
void test2_tpg_persists() {
    std::cout << "\n=== TEST 2: Old TPG entries persist ===" << std::endl;

    int cols = 57;
    std::vector<int> pred_locs = {100};
    std::vector<int> pred_oris = {0};
    std::vector<std::deque<Action>> staged(1);
    std::vector<std::deque<int>> tpg(2000);

    // Cycle 1: [FW, FW] → TPG at 101, 102
    std::vector<std::vector<Action>> plan1 = {{Action::FW, Action::FW}};
    process_new_plan(plan1, pred_locs, pred_oris, staged, tpg, cols, true);

    int tpg_101_before = tpg[101].size();
    int tpg_102_before = tpg[102].size();

    // Cycle 2: [W, W] → no new TPG entries
    std::vector<std::vector<Action>> plan2 = {{Action::W, Action::W}};
    process_new_plan(plan2, pred_locs, pred_oris, staged, tpg, cols, false);

    int tpg_101_after = tpg[101].size();
    int tpg_102_after = tpg[102].size();

    std::cout << "  TPG[101]: before=" << tpg_101_before << " after=" << tpg_102_after << std::endl;
    std::cout << "  TPG[102]: before=" << tpg_102_before << " after=" << tpg_102_after << std::endl;

    check(tpg_101_after == tpg_101_before,
          "old TPG[101] entry persists after truncation");
    check(tpg_102_after == tpg_102_before,
          "old TPG[102] entry persists after truncation");

    std::cout << "\n  >>> Old TPG entries are NOT cleared by truncation." << std::endl;
    std::cout << "  >>> Agent still has reservation at 101 and 102." << std::endl;
}

// ============================================================
// TEST 3: How many old staged remain at planning cycle boundary?
// ============================================================
void test3_typical_remaining_staged() {
    std::cout << "\n=== TEST 3: Typical remaining staged at cycle boundary ===" << std::endl;

    // Plan cycle = ~1 second
    // action_time * max_counter = 100ms * 10 = 1000ms per action
    // min_plan_steps = min_comm_time / (action_time * max_counter) + 1
    //                = 1000 / (100 * 10) + 1 = 2 steps
    //
    // So plan = 2 steps = 2 actions.
    // 2 actions take 2 * 10 = 20 ticks to execute.
    // Planning cycle is ~1 second = 10 ticks (at 100ms/tick).
    //
    // Timeline:
    // t=0: plan arrives, staged = [FW, FW]
    // t=0..9: executing FW #1 (10 ticks)
    // t=10: FW #1 complete, staged = [FW]. NEW PLAN arrives.
    // t=10..19: executing FW #2
    // t=20: FW #2 complete, staged = []

    // At new plan arrival (t~10): typically 0 or 1 old FW remaining.

    std::cout << "  Timing analysis:" << std::endl;
    std::cout << "    Plan = 2 steps (FW, FW)" << std::endl;
    std::cout << "    Each FW = 10 ticks (max_counter=10)" << std::endl;
    std::cout << "    Planning cycle = ~10 ticks" << std::endl;
    std::cout << "    At new plan arrival: 0-1 old FW in staged" << std::endl;

    // Worst case: 1 old FW remaining
    // If that FW takes the agent INTO a corridor → head-on still possible
    // Our truncation prevents FURTHER FW additions but can't stop the old one

    std::cout << "\n  Implications for truncation:" << std::endl;
    std::cout << "    Best case: staged empty → truncation fully effective" << std::endl;
    std::cout << "    Worst case: 1 old FW → agent moves 1 more cell (10 ticks)" << std::endl;
    std::cout << "    >>> Agent might enter corridor via old FW despite truncation" << std::endl;

    check(true, "timing analysis documented");
}

// ============================================================
// TEST 4: Can we clear old staged in process_new_plan?
// ============================================================
void test4_clearing_old_staged() {
    std::cout << "\n=== TEST 4: Effect of clearing old staged ===" << std::endl;

    int cols = 57;
    std::vector<int> pred_locs = {100};
    std::vector<int> pred_oris = {0};
    std::vector<std::deque<Action>> staged(1);
    std::vector<std::deque<int>> tpg(2000);

    // Cycle 1: [FW, FW]
    std::vector<std::vector<Action>> plan1 = {{Action::FW, Action::FW}};
    process_new_plan(plan1, pred_locs, pred_oris, staged, tpg, cols, true);

    // Simulate: 1 FW consumed
    staged[0].pop_front();

    std::cout << "  Before clearing: staged=" << staged[0].size()
              << " (old FW remains)" << std::endl;

    // === Option A: Clear staged before truncated plan ===
    staged[0].clear();
    std::cout << "  After clearing: staged=" << staged[0].size() << std::endl;

    // Now process truncated plan
    std::vector<std::vector<Action>> plan2 = {{Action::W, Action::W}};
    process_new_plan(plan2, pred_locs, pred_oris, staged, tpg, cols, false);

    std::cout << "  After truncated plan: staged=" << staged[0].size() << std::endl;

    check(staged[0].empty(),
          "clearing + truncation → staged is truly empty");

    std::cout << "\n  >>> Clearing staged[i].clear() before process_new_plan is POSSIBLE." << std::endl;
    std::cout << "  >>> But what about TPG entries from old plan? They still exist." << std::endl;
    std::cout << "  >>> And what about mid-transition counter state?" << std::endl;
}

// ============================================================
// TEST 5: Severity assessment — how often is old staged non-empty?
// ============================================================
void test5_severity() {
    std::cout << "\n=== TEST 5: Severity of old staged persistence ===" << std::endl;

    // The plan has 2 steps. Each step takes max_counter=10 ticks.
    // Planning cycle is ~10 ticks (min_comm_time=1000ms, action_time=100ms).
    //
    // Case A: New plan arrives when agent is mid-FW#1 (tick 0-9)
    //   staged = [FW, FW] (both remain)
    //   After truncation: staged = [FW, FW] (no change!)
    //   Agent continues executing both old FWs → enters corridor
    //
    // Case B: New plan arrives when FW#1 done (tick 10)
    //   staged = [FW] (one consumed)
    //   After truncation: staged = [FW] (old one remains)
    //   Agent executes 1 more FW → might enter corridor
    //
    // Case C: New plan arrives when both done (tick 20)
    //   staged = []
    //   After truncation: staged = [] (empty)
    //   Agent stops immediately → truncation works!

    std::cout << "  Severity matrix:" << std::endl;
    std::cout << "    Case A (mid-FW#1): 2 old FW remain → TRUNCATION USELESS" << std::endl;
    std::cout << "    Case B (FW#1 done): 1 old FW remain → PARTIALLY USELESS" << std::endl;
    std::cout << "    Case C (both done): 0 old FW       → TRUNCATION WORKS" << std::endl;
    std::cout << std::endl;

    // Probability estimate:
    // Planning cycle ~10 ticks, FW takes 10 ticks.
    // P(Case A) ≈ 50% (first 10 of 20 ticks)
    // P(Case B) ≈ 50% (second 10 of 20 ticks)
    // P(Case C) ≈ 0% (20 > 10 ticks cycle)
    //
    // Wait, the plan might arrive early if planning is fast.
    // Typically planning takes 500-950ms, so new plan arrives after
    // the execution of the PREVIOUS plan's first step.

    std::cout << "  With 2-step plan and 10-tick cycle:" << std::endl;
    std::cout << "    ~50% chance: 2 old FW remain (truncation useless)" << std::endl;
    std::cout << "    ~50% chance: 1 old FW remain (partially useless)" << std::endl;
    std::cout << "    ~0% chance: 0 old FW (truncation works)" << std::endl;
    std::cout << std::endl;
    std::cout << "  >>> CONCLUSION: Plan truncation alone is insufficient." << std::endl;
    std::cout << "  >>> Must also handle old staged_actions to be effective." << std::endl;

    check(true, "severity analysis documented");
}

// ============================================================
// TEST 6: What IS safe to do with old staged?
// ============================================================
void test6_safe_staged_operations() {
    std::cout << "\n=== TEST 6: Safe operations on old staged ===" << std::endl;

    std::cout << "  Analysis of staged_actions modification safety:\n" << std::endl;

    std::cout << "  [A] staged[i].clear() in process_new_plan:" << std::endl;
    std::cout << "      Pro: removes old FW, prevents unwanted entry" << std::endl;
    std::cout << "      Con: agent may be mid-FW (counter.count > 0)" << std::endl;
    std::cout << "      Con: next tick gets W → counter stuck mid-transition" << std::endl;
    std::cout << "      Risk: agent frozen between cells until new FW arrives" << std::endl;
    std::cout << "      BUT: ActionModel handles W gracefully (just no tick progress)" << std::endl;
    std::cout << "      AND: next plan cycle gives new FW → counter resumes" << std::endl;
    std::cout << "      Verdict: PROBABLY SAFE but needs integration test" << std::endl;

    std::cout << "\n  [B] Don't clear staged, accept partial effectiveness:" << std::endl;
    std::cout << "      Pro: no risk of counter issues" << std::endl;
    std::cout << "      Con: old FW still executes → head-on still possible" << std::endl;
    std::cout << "      Verdict: SAFE but WEAK" << std::endl;

    std::cout << "\n  [C] Clear staged + clear corresponding TPG entries:" << std::endl;
    std::cout << "      Pro: fully consistent state" << std::endl;
    std::cout << "      Con: TPG modification is RISKY (ordering dependencies)" << std::endl;
    std::cout << "      Verdict: DANGEROUS without deep TPG understanding" << std::endl;

    std::cout << "\n  [D] Don't truncate plan, instead REPLACE with useful actions:" << std::endl;
    std::cout << "      Instead of FW into corridor, replace with CR/CCR (turn away)" << std::endl;
    std::cout << "      Pro: agent rotates instead of entering, CR IS staged" << std::endl;
    std::cout << "      Con: subsequent steps would be wrong (orientation shifted)" << std::endl;
    std::cout << "      Con: old staged FW still executes first" << std::endl;
    std::cout << "      Verdict: DOESN'T SOLVE old staged problem" << std::endl;

    check(true, "operations analysis documented");
}

int main() {
    test1_old_staged_persists();
    test2_tpg_persists();
    test3_typical_remaining_staged();
    test4_clearing_old_staged();
    test5_severity();
    test6_safe_staged_operations();

    std::cout << "\n=== RESULTS: " << passed << " passed, " << failed << " failed ===" << std::endl;

    std::cout << "\n=== CRITICAL FINDING ===" << std::endl;
    std::cout << "v4 plan's core assumption is INCORRECT:" << std::endl;
    std::cout << "  Assumed: truncate new plan → agent immediately idle" << std::endl;
    std::cout << "  Reality: old staged FW persists → agent continues moving" << std::endl;
    std::cout << "  Severity: ~50-100% of truncations would be ineffective" << std::endl;
    std::cout << std::endl;
    std::cout << "Options:" << std::endl;
    std::cout << "  1. Clear old staged in process_new_plan (needs counter-safety test)" << std::endl;
    std::cout << "  2. Accept partial effectiveness (weak but safe)" << std::endl;
    std::cout << "  3. Combine: truncate new plan + clear old staged for target agents" << std::endl;

    return 0;
}
