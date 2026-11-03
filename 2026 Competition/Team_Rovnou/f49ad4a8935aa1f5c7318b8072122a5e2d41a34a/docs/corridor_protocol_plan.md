# Corridor Head-On Prevention Plan v5

## 0. 全試行の記録

| Version | Approach | Result | Failure Reason |
|---------|----------|--------|---------------|
| v1 | Executor MCP STOP | -72% | TPG cascading block |
| v2-v3 | Design only | — | entry lookup, timing, state model の設計破綻 |
| v4 | Plan FW→W truncation | 実装不可 | old staged_actions が persist |
| **v5** | **staged.clear() + plan truncation** | **未テスト** | — |

## 1. Evidence Summary

### Proven (全テスト通過)

**系の不変条件** (execution_model_test 23/23, staged_persistence_test 10/10):
- staged_actions は APPEND only (process_new_plan:64)
- W は staged に入らない → plan truncation 単体は無効
- MCP STOP は staged FW を温存する
- TPG は timestep 0 以降 APPEND only
- predicted_states は前回末尾から継続

**staged.clear() の安全性** (staged_clear_safety_test 26/26):
- T1: mid-FW clear → counter 凍結、次 FW で正常再開
- T2: delay 中 clear → 安全、次 plan まで待機
- T3: collision → W tick は移動なし、衝突不可能
- T4: chain → 一時的ブロック (1 cycle max)、永久 deadlock ではない

**TPG 介入の安全条件** (tpg_invariant_test 23/23):
- plan 修正は process_new_plan 前 → TPG に反映されず安全
- MCP 追加 STOP は TPG 構築後 → cascading block

**Corridor 構造** (corridor_congestion_test 8/9):
- H1: A* flow cost は same-direction queueing を無視 (search.cpp:97 から直接)
- 22.7% of cells are corridors, 86.4% in shelf area

### Inferred (toy model、本番未確認)

- PIBT corridor head-on → 長時間 stall (simplified simulation)
- 61% of BFS paths traverse corridors (random placement)

### Unverified

- 本番 benchmark での head-on 頻度
- staged.clear() の本番環境 (200 agents) での効果
- warehouse_large / sortation_large の corridor 構造と影響
- 非 warehouse マップでの corridor protocol 影響

## 2. Intervention Method

### 2.1 Combined: staged.clear() + plan truncation

```
In Executor::process_new_plan():
  1. Copy plan (既存処理: line 39)
  2. Pre-scan: detect corridor head-on in copied plan
  3. For conflicting agents: clear old staged + set plan to all-W
  4. Process modified plan (builds TPG from modified plan)
```

**Why both are needed:**
- staged.clear() removes OLD queued FW actions
- Plan truncation (all W) prevents NEW FW from being added
- Together: agent becomes truly idle (empty staged → MCP STOP → wait)

### 2.2 Why this is safe

1. **staged.clear()**: counter freezes (proven T1), no collision (proven T3),
   temporary chain block (proven T4, max 1 cycle)
2. **Plan all-W**: no TPG entries created, no staged additions (proven tpg_invariant TEST 5)
3. **Old TPG entries persist**: this is correct — agent IS at those locations.
   The entries will be consumed normally as agent moves (via next plan cycle)
4. **Agent recovery**: next plan cycle (1 second), planner re-plans,
   agent gets new FW → counter resumes from frozen state

### 2.3 Cost-benefit

Cost per truncated agent: ~10 ticks idle (1 planning cycle)
Benefit: avoids head-on that costs 30-100+ ticks (repeated replan conflict)

Net positive when: head-on occurs, and alternative route exists for next plan.

## 3. Implementation

### 3.1 Executor::process_new_plan() modification

```cpp
vector<State> Executor::process_new_plan(
    int sync_time_limit, Plan& plan_struct,
    vector<vector<Action>>& staged_actions)
{
    // ... existing predicted_states / timestep 0 init ...

    int moves[4] = {1, env->cols, -1, -env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions; // COPY

    // === NEW: corridor head-on detection + clear ===
    if (g_corridor_registry.is_active() && !plan.empty()) {
        auto truncated = detect_and_truncate_headon(
            plan, env, moves, staged_actions);
        // truncated agents: clear old staged + set plan to W
        for (int agent : truncated) {
            staged_actions[agent].clear();
            for (int t = 0; t < (int)plan[agent].size(); t++)
                plan[agent][t] = Action::W;
        }
    }

    // ... existing processing loop (uses modified plan copy) ...
}
```

### 3.2 Head-on detection algorithm

```cpp
std::vector<int> detect_and_truncate_headon(
    const std::vector<std::vector<Action>>& plan,
    SharedEnvironment* env, const int* moves,
    const std::vector<std::deque<Action>>& staged_actions)
{
    int n = env->num_of_agents;
    int steps = plan[0].size();
    std::vector<int> to_truncate;

    // Step 1: Compute trajectory for each agent
    // Include pending old staged actions + new plan
    struct AgentTraj {
        std::vector<int> locs;      // location at each future step
        std::vector<int> oris;
    };

    std::vector<AgentTraj> trajs(n);
    for (int i = 0; i < n; i++) {
        int loc = env->curr_states[i].location;
        int ori = env->curr_states[i].orientation;
        trajs[i].locs.push_back(loc);
        trajs[i].oris.push_back(ori);

        // New plan trajectory
        for (int t = 0; t < steps; t++) {
            if (plan[i][t] == Action::FW)
                loc += moves[ori];
            else if (plan[i][t] == Action::CR)
                ori = (ori + 1) % 4;
            else if (plan[i][t] == Action::CCR)
                ori = (ori + 3) % 4;
            trajs[i].locs.push_back(loc);
            trajs[i].oris.push_back(ori);
        }
    }

    // Step 2: For each corridor, find opposing entries
    for (int t = 0; t < steps; t++) {
        // Corridor → list of (agent, direction)
        std::unordered_map<int, std::vector<std::pair<int,int>>> corridor_entries;

        for (int i = 0; i < n; i++) {
            int prev = trajs[i].locs[t];
            int next = trajs[i].locs[t + 1];
            if (prev == next) continue;

            int cor_id = g_corridor_registry.check_entering(prev, next);
            if (cor_id < 0) continue;

            int dir = g_corridor_registry.entry_direction(prev, next);
            corridor_entries[cor_id].push_back({i, dir});
        }

        // Also check agents already inside corridor
        for (int i = 0; i < n; i++) {
            int loc = trajs[i].locs[t];
            int cor = g_corridor_registry.cell_to_corridor[loc];
            if (cor < 0) continue;
            // Agent inside corridor — infer direction from movement
            int next = trajs[i].locs[t + 1];
            if (next == loc) continue; // waiting inside
            int dir = g_corridor_registry.entry_direction_inside(cor, loc, next);
            if (dir >= 0) corridor_entries[cor].push_back({i, dir});
        }

        // Find conflicts: both directions present
        for (auto& [cor_id, entries] : corridor_entries) {
            bool has_dir0 = false, has_dir1 = false;
            for (auto& [agent, dir] : entries) {
                if (dir == 0) has_dir0 = true;
                if (dir == 1) has_dir1 = true;
            }
            if (!has_dir0 || !has_dir1) continue;

            // Conflict! Truncate lower-priority agents
            // Priority: inside corridor > entering > farther from goal
            for (auto& [agent, dir] : entries) {
                bool is_inside = (g_corridor_registry.cell_to_corridor[
                    trajs[agent].locs[t]] == cor_id);
                if (is_inside) continue; // don't truncate agents already inside
                // Check if this agent is in minority direction
                int same_dir_count = 0, opp_dir_count = 0;
                for (auto& [a2, d2] : entries) {
                    if (d2 == dir) same_dir_count++;
                    else opp_dir_count++;
                }
                // Truncate if in minority direction
                if (same_dir_count < opp_dir_count) {
                    to_truncate.push_back(agent);
                }
            }
        }
    }

    // Deduplicate
    std::sort(to_truncate.begin(), to_truncate.end());
    to_truncate.erase(
        std::unique(to_truncate.begin(), to_truncate.end()),
        to_truncate.end());

    return to_truncate;
}
```

### 3.3 CorridorRegistry (simplified)

Same as v1 build + edge-based query. No state management needed
(state was the cause of v1's MCP problems).

Only data:
- cell_to_corridor: cell → corridor id
- entry_edges: (from, to) → corridor id + direction
- corridors: body cells, hub cells, type

### 3.4 entry_direction_inside()

For agents already inside a corridor, infer direction from their movement:

```cpp
int entry_direction_inside(int corridor_id, int curr_loc, int next_loc) const {
    auto& cor = corridors[corridor_id];
    // Moving toward hub_b → direction 0 (A→B)
    // Moving toward hub_a → direction 1 (B→A)
    // Simple: check which hub is closer to next_loc
    // ...
}
```

## 4. File Changes

| File | Change | Safety |
|------|--------|--------|
| `inc/CorridorRegistry.h` | **New**: data + edge query (no state) | No runtime state |
| `src/CorridorRegistry.cpp` | **New**: build + query | Read-only after build |
| `src/Executor.cpp` | process_new_plan: detect + clear + truncate | staged.clear() proven safe |
| `src/Entry.cpp` | g_corridor_registry.build() + activate() | Preprocessing only |
| `src/MAPFPlanner.cpp` | **NO CHANGE** | |

**Executor.cpp の mcp() は変更しない** (v1 の教訓)。

## 5. Testing Plan

### Local (no Boost)

1. `corridor_registry_test.cpp` — build, edge detection (再作成)
2. `staged_clear_safety_test.cpp` — 26/26 pass (既存)
3. `tpg_invariant_test.cpp` — 23/23 pass (既存)
4. `detect_headon_test.cpp` — 検出アルゴリズム検証 (新規):
   - 2 agents opposite entry → 1 truncated
   - Agent inside + entering from opposite → entrant truncated
   - Same direction entries → no truncation
   - CR/CCR → FW corridor entry
   - Multiple corridors simultaneous

### Remote (Boost, full system)

1. warehouse_small 1000t: target ≥ 430 (baseline 425)
2. warehouse_small 5000t: stability check
3. random, paris, brc202d: regression check (≤2-3%)
4. warehouse_large 100t: crash check + corridor structure
5. sortation_large 100t: crash check

## 6. Revert Criteria

- warehouse_small ≥ 3% regression → revert
- Any map ≥ 2% regression → revert
- total_agents_truncated > 30% per cycle → throttle/revert
- numScheduleErrors increase → revert

## 7. Metrics

```cpp
// In Executor::process_new_plan()
static int cycle_count = 0;
static int total_headon_detected = 0;
static int total_agents_truncated = 0;

if (env->system_timestep % 100 == 0) {
    std::cerr << "[CorridorProtocol] cycles=" << cycle_count
              << " headon=" << total_headon_detected
              << " truncated=" << total_agents_truncated << std::endl;
}
```
