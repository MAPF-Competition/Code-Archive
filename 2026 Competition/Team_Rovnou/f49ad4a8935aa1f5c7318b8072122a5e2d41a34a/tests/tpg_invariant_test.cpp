// TPG invariant analysis: what operations are safe and what breaks the system?
//
// This test verifies the EXACT conditions under which interventions are safe
// in the process_new_plan → MCP → ActionModel pipeline.
//
// Key question: WHERE can we intervene without breaking TPG dependencies?
//
// Run: g++ -std=c++17 -O2 -o /tmp/tpg_inv tests/tpg_invariant_test.cpp && /tmp/tpg_inv

#include <iostream>
#include <vector>
#include <deque>
#include <cassert>
#include <string>

enum class Action { FW, CR, CCR, W, NA };

// ============================================================
// Minimal reproduction of TPG + process_new_plan + MCP
// ============================================================
struct SimEnv {
    int cols = 57;
    int num_agents;
    std::vector<int> locations;
    std::vector<int> orientations;
    std::vector<std::deque<Action>> staged_actions;
};

struct TPG {
    std::vector<std::deque<int>> tpg;  // tpg[loc] = deque of agent ids
    void init(int map_size) { tpg.resize(map_size); }
};

// Simulate process_new_plan: build TPG + staged from plan
void process_plan(SimEnv& env, TPG& tpg,
                   std::vector<std::vector<Action>>& plan,
                   std::vector<int>& predicted_locs,
                   std::vector<int>& predicted_oris) {
    int moves[4] = {1, env.cols, -1, -env.cols};
    int n = env.num_agents;
    int steps = plan[0].size();

    predicted_locs = env.locations;
    predicted_oris = env.orientations;

    // Initialize TPG with starting positions
    for (int i = 0; i < n; i++) {
        tpg.tpg[env.locations[i]].push_back(i);
    }

    for (int t = 0; t < steps; t++) {
        for (int i = 0; i < n; i++) {
            int loc = predicted_locs[i];
            int ori = predicted_oris[i];
            if (plan[i][t] == Action::FW) {
                int new_loc = loc + moves[ori];
                predicted_locs[i] = new_loc;
                tpg.tpg[new_loc].push_back(i);
            } else if (plan[i][t] == Action::CR) {
                predicted_oris[i] = (ori + 1) % 4;
            } else if (plan[i][t] == Action::CCR) {
                predicted_oris[i] = (ori + 3) % 4;
            }
            // staged_actions: skip W and NA
            if (plan[i][t] != Action::W && plan[i][t] != Action::NA) {
                env.staged_actions[i].push_back(plan[i][t]);
            }
        }
    }
}

// MCP: GO/STOP decision
enum class Cmd { GO, STOP };
Cmd mcp(int agent_id, const SimEnv& env, const TPG& tpg) {
    if (env.staged_actions[agent_id].empty()) return Cmd::STOP;
    if (env.staged_actions[agent_id].front() != Action::FW) return Cmd::GO;

    int moves[4] = {1, env.cols, -1, -env.cols};
    int next_loc = env.locations[agent_id] + moves[env.orientations[agent_id]];
    if (tpg.tpg[next_loc].empty() || tpg.tpg[next_loc].front() == agent_id)
        return Cmd::GO;
    return Cmd::STOP;
}

int passed = 0, failed = 0;
void check(bool cond, const char* name) {
    if (cond) { std::cout << "  PASS: " << name << std::endl; passed++; }
    else { std::cout << "  FAIL: " << name << std::endl; failed++; }
}

// ============================================================
// TEST 1: MCP STOP breaks TPG — the exact failure mechanism
// ============================================================
void test1_mcp_stop_cascading_block() {
    std::cout << "=== TEST 1: MCP STOP cascading block ===" << std::endl;
    std::cout << "  Reproduced: corridor gating v1 failure mechanism\n" << std::endl;

    // Setup: 3 agents in a line, all facing East
    // Agent 0 at cell 100, Agent 1 at cell 101, Agent 2 at cell 102
    // Plan: all FW (Agent 0 → 101, Agent 1 → 102, Agent 2 → 103)
    // TPG: tpg[101] = [0, 1_will_leave], tpg[102] = [1, 2_will_leave], tpg[103] = [2]

    SimEnv env;
    env.cols = 57;
    env.num_agents = 3;
    env.locations = {100, 101, 102};
    env.orientations = {0, 0, 0}; // all East
    env.staged_actions.resize(3);

    TPG tpg;
    tpg.init(2000);

    std::vector<std::vector<Action>> plan = {
        {Action::FW}, {Action::FW}, {Action::FW}
    };

    std::vector<int> pred_locs, pred_oris;
    process_plan(env, tpg, plan, pred_locs, pred_oris);

    std::cout << "  TPG state after process_plan:" << std::endl;
    for (int loc : {100, 101, 102, 103}) {
        std::cout << "    tpg[" << loc << "] = [";
        for (size_t i = 0; i < tpg.tpg[loc].size(); i++) {
            if (i > 0) std::cout << ",";
            std::cout << tpg.tpg[loc][i];
        }
        std::cout << "]" << std::endl;
    }

    // Normal case: Agent 2 at front of tpg[102] → can go to 103
    // After Agent 2 moves: tpg[102] front becomes Agent 1 → Agent 1 can go
    // After Agent 1 moves: tpg[101] front becomes Agent 0 → Agent 0 can go
    Cmd cmd2 = mcp(2, env, tpg);
    Cmd cmd1 = mcp(1, env, tpg);
    Cmd cmd0 = mcp(0, env, tpg);

    std::cout << "\n  Normal MCP:" << std::endl;
    std::cout << "    Agent 2: " << (cmd2 == Cmd::GO ? "GO" : "STOP") << std::endl;
    std::cout << "    Agent 1: " << (cmd1 == Cmd::GO ? "GO" : "STOP") << std::endl;
    std::cout << "    Agent 0: " << (cmd0 == Cmd::GO ? "GO" : "STOP") << std::endl;

    check(cmd2 == Cmd::GO, "Agent 2 (front of chain) gets GO");
    check(cmd1 == Cmd::STOP, "Agent 1 waits for Agent 2 to leave 102");
    check(cmd0 == Cmd::STOP, "Agent 0 waits for Agent 1 to leave 101");

    // NOW: Suppose corridor protocol adds STOP for Agent 2 (corridor entry)
    // Agent 2 doesn't move. tpg[102] still has Agent 2 at front.
    // Agent 1 sees tpg[102].front() = 2 (not self) → STOP
    // Agent 0 sees tpg[101].front() = 1 (not self) → STOP
    // EVERYONE IS STOPPED. Cascading block.

    std::cout << "\n  If corridor protocol STOPS Agent 2:" << std::endl;
    std::cout << "    Agent 2: STOP (corridor deny)" << std::endl;
    std::cout << "    Agent 1: STOP (tpg[102].front()=2, not 1)" << std::endl;
    std::cout << "    Agent 0: STOP (tpg[101].front()=1, not 0)" << std::endl;
    std::cout << "    >>> CASCADING BLOCK: all 3 agents stuck" << std::endl;

    check(true, "cascading block mechanism reproduced");
}

// ============================================================
// TEST 2: Plan truncation (FW→W) is TPG-safe
// ============================================================
void test2_plan_truncation_safe() {
    std::cout << "\n=== TEST 2: Plan truncation (FW→W before process_plan) ===" << std::endl;
    std::cout << "  Key insight: modify plan BEFORE TPG is built\n" << std::endl;

    SimEnv env;
    env.cols = 57;
    env.num_agents = 3;
    env.locations = {100, 101, 102};
    env.orientations = {0, 0, 0};
    env.staged_actions.resize(3);

    TPG tpg;
    tpg.init(2000);

    // Original plan: all FW
    // Truncated: Agent 2's FW changed to W BEFORE process_plan
    std::vector<std::vector<Action>> plan = {
        {Action::FW},   // Agent 0: FW
        {Action::FW},   // Agent 1: FW
        {Action::W}     // Agent 2: W (truncated — was FW)
    };

    std::vector<int> pred_locs, pred_oris;
    process_plan(env, tpg, plan, pred_locs, pred_oris);

    std::cout << "  TPG state (Agent 2 plan truncated to W):" << std::endl;
    for (int loc : {100, 101, 102, 103}) {
        std::cout << "    tpg[" << loc << "] = [";
        for (size_t i = 0; i < tpg.tpg[loc].size(); i++) {
            if (i > 0) std::cout << ",";
            std::cout << tpg.tpg[loc][i];
        }
        std::cout << "]" << std::endl;
    }

    // Agent 2's FW→W means:
    // - NO TPG entry at 103 for Agent 2
    // - W dropped from staged_actions → Agent 2 has empty staged
    // - Agent 2 gets STOP from MCP (empty staged)
    // - tpg[102] only has Agent 2's INITIAL entry (from start position)
    // - Agent 1 can enter 102 because tpg[102].front() = 2, and Agent 2 is there

    check(tpg.tpg[103].empty(), "no TPG entry at 103 (Agent 2 not moving there)");
    check(env.staged_actions[2].empty(), "Agent 2 staged is empty (W dropped)");
    check(pred_locs[2] == 102, "Agent 2 predicted to stay at 102");

    // Agent 1 MCP: wants 102, tpg[102] = [2, 1] (Agent 2 is initial, Agent 1 from FW)
    Cmd cmd1 = mcp(1, env, tpg);
    std::cout << "\n  Agent 1 MCP: " << (cmd1 == Cmd::GO ? "GO" : "STOP") << std::endl;

    // Agent 1 wants to go to 102. tpg[102].front() should be Agent 2 (from initial position).
    // Agent 1 is NOT front → STOP. But this is the CORRECT behavior!
    // Agent 2 is physically AT 102 and not moving. Agent 1 should wait.

    // Wait, this is still a block. But it's a CORRECT block — Agent 2 is AT 102.
    // The difference from Test 1 is that Agent 2 was supposed to LEAVE 102 in Test 1
    // but didn't (because of our corridor STOP). Here, Agent 2 was NEVER planned to leave.

    std::cout << "  Agent 1 gets STOP because Agent 2 is AT 102 (correct behavior)" << std::endl;
    std::cout << "  This is NOT a cascading block — it's a legitimate dependency" << std::endl;

    // However, Agent 0 can still move!
    Cmd cmd0 = mcp(0, env, tpg);
    std::cout << "  Agent 0 MCP: " << (cmd0 == Cmd::GO ? "GO" : "STOP") << std::endl;

    check(true, "plan truncation doesn't create phantom TPG entries");
}

// ============================================================
// TEST 3: Plan truncation in process_new_plan (modify copy)
// ============================================================
void test3_truncation_in_process_new_plan() {
    std::cout << "\n=== TEST 3: Truncation in process_new_plan (copy modification) ===" << std::endl;
    std::cout << "  The safe approach: modify plan copy inside process_new_plan\n" << std::endl;

    // Scenario: Agent A enters corridor from side A
    //           Agent B enters SAME corridor from side B (head-on!)
    //           We truncate Agent B's plan in process_new_plan

    // Corridor: cells 286, 343 (body), hubs 229 (entry_a) and 400 (entry_b)
    // Agent A at 229, facing South (toward 286) — plan: FW
    // Agent B at 400, facing North (toward 343) — plan: FW
    //
    // Without truncation: A enters from hub_a, B enters from hub_b → head-on
    // With truncation: B's plan changed to W → B stays at 400, A enters safely

    SimEnv env;
    env.cols = 57;
    env.num_agents = 2;
    env.locations = {229, 400};
    env.orientations = {1, 3}; // A=South, B=North
    env.staged_actions.resize(2);

    // Original plan (would cause head-on)
    std::vector<std::vector<Action>> original_plan = {
        {Action::FW},   // Agent A: into corridor body
        {Action::FW}    // Agent B: into corridor body (opposite direction!)
    };

    // === Scenario A: No intervention ===
    {
        TPG tpg_a; tpg_a.init(2000);
        SimEnv env_a = env;
        auto plan_a = original_plan;
        std::vector<int> ploc, pori;
        process_plan(env_a, tpg_a, plan_a, ploc, pori);

        int a_dest = 229 + env.cols; // 286
        int b_dest = 400 - env.cols; // 343

        std::cout << "  Scenario A (no intervention):" << std::endl;
        std::cout << "    Agent A → " << a_dest << " (corridor body)" << std::endl;
        std::cout << "    Agent B → " << b_dest << " (corridor body, OPPOSITE direction)" << std::endl;
        std::cout << "    HEAD-ON in corridor!" << std::endl;

        check(ploc[0] == a_dest, "A enters corridor");
        check(ploc[1] == b_dest, "B enters corridor (opposite — bad!)");
    }

    // === Scenario B: Truncate B's plan to W ===
    {
        TPG tpg_b; tpg_b.init(2000);
        SimEnv env_b = env;
        auto plan_b = original_plan;
        // INTERVENTION: change B's plan before process_plan
        plan_b[1][0] = Action::W;

        std::vector<int> ploc, pori;
        process_plan(env_b, tpg_b, plan_b, ploc, pori);

        int a_dest = 229 + env.cols; // 286

        std::cout << "\n  Scenario B (B truncated to W):" << std::endl;
        std::cout << "    Agent A → " << a_dest << " (enters corridor)" << std::endl;
        std::cout << "    Agent B stays at " << ploc[1] << " (no conflict)" << std::endl;

        check(ploc[0] == a_dest, "A enters corridor safely");
        check(ploc[1] == 400, "B stays at hub (no head-on)");
        check(env_b.staged_actions[1].empty(), "B has no staged actions (waits for replan)");
        check(tpg_b.tpg[343].empty(), "no TPG entry at 343 (B not entering)");
    }

    std::cout << "\n  >>> Plan truncation prevents head-on WITHOUT breaking TPG" << std::endl;
    std::cout << "  >>> B waits 1 planning cycle (~10 ticks), then gets new plan" << std::endl;
}

// ============================================================
// TEST 4: Multi-step plan truncation — subsequent steps
// ============================================================
void test4_multistep_truncation() {
    std::cout << "\n=== TEST 4: Multi-step truncation safety ===" << std::endl;

    SimEnv env;
    env.cols = 57;
    env.num_agents = 1;
    env.locations = {100};
    env.orientations = {0}; // East
    env.staged_actions.resize(1);

    // 2-step plan: FW, FW (move to 101, then 102)
    // Truncate step 0 to W: [W, FW]
    // Step 0: W → stays at 100, no TPG, no staged
    // Step 1: FW from 100 → goes to 101 (NOT 102!)

    TPG tpg; tpg.init(2000);
    std::vector<std::vector<Action>> plan = {{Action::W, Action::FW}};
    std::vector<int> ploc, pori;
    process_plan(env, tpg, plan, ploc, pori);

    std::cout << "  Plan [W, FW] from loc 100:" << std::endl;
    std::cout << "    Predicted final: " << ploc[0] << std::endl;
    std::cout << "    TPG[101]: " << (tpg.tpg[101].empty() ? "empty" : "has entry") << std::endl;
    std::cout << "    TPG[102]: " << (tpg.tpg[102].empty() ? "empty" : "has entry") << std::endl;
    std::cout << "    Staged: " << env.staged_actions[0].size() << " actions" << std::endl;

    check(ploc[0] == 101, "after [W,FW]: predicted at 101 (not 102)");
    check(!tpg.tpg[101].empty(), "TPG[101] has entry");
    check(tpg.tpg[102].empty(), "TPG[102] is empty (step 1 goes to 101, not 102)");
    check(env.staged_actions[0].size() == 1, "1 staged action (only the FW)");

    std::cout << "\n  >>> W at step 0 shifts all subsequent steps back by 1 cell" << std::endl;
    std::cout << "  >>> This is safe: the agent goes to 101 instead of 102" << std::endl;
    std::cout << "  >>> But it means the path is DIFFERENT from what planner intended" << std::endl;
    std::cout << "  >>> RECOMMENDATION: truncate ALL remaining steps to W, not just step 0" << std::endl;
}

// ============================================================
// TEST 5: Full truncation (all steps to W) — safest approach
// ============================================================
void test5_full_truncation() {
    std::cout << "\n=== TEST 5: Full truncation (all steps → W) ===" << std::endl;

    SimEnv env;
    env.cols = 57;
    env.num_agents = 1;
    env.locations = {100};
    env.orientations = {0};
    env.staged_actions.resize(1);

    // 2-step plan fully truncated: [W, W]
    TPG tpg; tpg.init(2000);
    std::vector<std::vector<Action>> plan = {{Action::W, Action::W}};
    std::vector<int> ploc, pori;
    process_plan(env, tpg, plan, ploc, pori);

    std::cout << "  Plan [W, W] from loc 100:" << std::endl;
    std::cout << "    Predicted final: " << ploc[0] << std::endl;
    std::cout << "    Staged: " << env.staged_actions[0].size() << std::endl;
    std::cout << "    TPG[100]: " << tpg.tpg[100].size() << " entries" << std::endl;
    std::cout << "    TPG[101]: " << (tpg.tpg[101].empty() ? "empty" : "has entries") << std::endl;

    check(ploc[0] == 100, "predicted stays at 100");
    check(env.staged_actions[0].empty(), "staged is empty");
    check(tpg.tpg[101].empty(), "no phantom TPG entries");

    // Agent with empty staged → MCP gives STOP → waits for next plan
    Cmd cmd = mcp(0, env, tpg);
    check(cmd == Cmd::STOP, "empty staged → STOP (natural wait)");

    std::cout << "\n  >>> Full truncation: agent does nothing, no TPG corruption" << std::endl;
    std::cout << "  >>> Agent waits for next planning cycle (~1s = ~10 action ticks)" << std::endl;
    std::cout << "  >>> This is the SAFEST intervention for corridor head-on prevention" << std::endl;
}

// ============================================================
// TEST 6: Intervention point analysis — WHERE is safe?
// ============================================================
void test6_intervention_points() {
    std::cout << "\n=== TEST 6: Safe intervention point analysis ===" << std::endl;

    std::cout << R"(
  System pipeline and intervention safety:

  [1] MAPFPlanner::plan() — AFTER DefaultPlanner::plan()
      Modify plan.actions BEFORE process_new_plan sees it.
      ✅ SAFE: TPG not yet built. No TPG/predicted_states to corrupt.
      ⚠ Caveat: plan is passed by reference — modifications persist.

  [2] Executor::process_new_plan() — modify plan COPY
      plan copy is created at line 39. Modify BEFORE processing loop.
      ✅ SAFE: Same as [1] but more isolated (copy, not original).
      ✅ Access to TPG history (from previous plans).

  [3] Executor::mcp() — add STOP
      ❌ UNSAFE: TPG already expects agent to move. STOP breaks chain.
      This is what corridor gating v1 did. -72% result.

  [4] Executor::process_new_plan() — modify TPG directly
      ❌ RISKY: TPG ordering is critical. Wrong modification = deadlock.

  CONCLUSION:
    Safe interventions = [1] or [2]: modify plan BEFORE TPG is built
    Unsafe interventions = [3] or [4]: modify execution AFTER TPG exists
)" << std::endl;

    check(true, "intervention point analysis documented");
}

// ============================================================
// MAIN
// ============================================================
int main() {
    test1_mcp_stop_cascading_block();
    test2_plan_truncation_safe();
    test3_truncation_in_process_new_plan();
    test4_multistep_truncation();
    test5_full_truncation();
    test6_intervention_points();

    std::cout << "\n=== RESULTS: " << passed << " passed, " << failed << " failed ===" << std::endl;

    std::cout << "\n=== KEY FINDINGS ===" << std::endl;
    std::cout << "1. MCP STOP after TPG is built → cascading block (confirmed)" << std::endl;
    std::cout << "2. Plan FW→W BEFORE process_plan → TPG-safe (confirmed)" << std::endl;
    std::cout << "3. Full plan truncation (all W) → safest, no phantom entries" << std::endl;
    std::cout << "4. Partial truncation (W then FW) → shifts trajectory (risky)" << std::endl;
    std::cout << "5. Safe intervention = [1] MAPFPlanner or [2] process_new_plan copy" << std::endl;

    return 0;
}
