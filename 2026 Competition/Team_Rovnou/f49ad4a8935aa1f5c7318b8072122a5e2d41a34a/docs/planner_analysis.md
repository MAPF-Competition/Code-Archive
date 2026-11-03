# Default Planner Analysis & Bottleneck Identification

## 1. Algorithm Overview

### 1.1 Planning Cycle (planner.cpp::plan)

```
Entry::compute() → MAPFPlanner::plan() → DefaultPlanner::plan()

One-time Setup:
  1. Initialize heuristic tables for all goal locations
  2. Compute guide paths (A* with flow cost) for goal-changed agents
  3. Frank-Wolfe optimization: iteratively replan guide paths to minimize flow conflict

Multi-step Loop (num_steps iterations):
  4. PIBT: priority-based collision resolution using guide path heuristic
  5. Rollout: advance internal simulator state
  6. Repeat from 4

Return: plan.actions[agent][step] = FW/CR/CCR/W
```

### 1.2 Time Budget (warehouse_small, 200 agents, num_steps=2)

```
pibt_time = 10ms * 200/100 = 20ms per step
flow_budget = 1000 - 20*2 - 5 = 955ms
Frank-Wolfe gets 95.5% of time budget
PIBT gets 4.5%
```

## 2. Component Details

### 2.1 Frank-Wolfe Guide Path Optimization (flow.cpp)

**Purpose**: Assign each agent a "guide path" that avoids traffic congestion.

**Algorithm**:
```
while (time < flow_end_time):
    Pick next agent to replan (by deviation priority)
    Remove old path from flow network
    A* search with flow-aware cost → new path
    Add new path to flow network
```

**Replan order** (flow.cpp:99-112):
1. Highest deviation from path (agents furthest from their guide)
2. Oldest replan time (agents not replanned recently)
3. Random tiebreak

### 2.2 Flow-Aware A* (search.cpp)

**Cost function** (search.cpp:97):
```cpp
// Per edge: opposite-flow * same-direction flow
op_flow = (flow[curr].d[dir] + 1) * flow[next].d[opposite_dir]

// Per vertex: total flow at destination
vertex_flow = sum(flow[next].d[all]) / 2
```

**Node ordering** (search_node.h:111-135):
```
Primary: op_flow + vertex_flow + f  (minimize congestion + distance)
Secondary: f  (minimize distance)
Tie: g  (prefer deeper = later arrival)
Tie: direction_change  (prefer forward = 0.1 penalty for turn)
Tie: random
```

**Key insight**: op_flow は対向流の積 → 0*0=0, 1*1=1, 5*5=25 と二次的に増加。
同方向の流量は op_flow にゼロ貢献。vertex_flow は全方向の合計だが重みが弱い。

### 2.3 PIBT (pibt.cpp::causalPIBT)

**Algorithm**: Priority-based collision resolution
```
For each agent (sorted by priority desc):
    Generate successors = neighbors + wait
    Sort by: heuristic to goal, forward preference, random
    For each successor (best first):
        If occupied by higher-priority → skip
        If claimed → skip
        Claim this location
        If pushes out lower-priority agent → recurse
        Return success
    Fallback: stay in place
```

**Priority** (planner.cpp):
- Base: random shuffle at initialization
- Boost: +1 per planning cycle if actively pursuing goal
- Major boost: +10 if at degree-1 cell (bottleneck)

**Action generation** (pibt.cpp::getAction):
- PIBT determines LOCATION, not action
- getAction converts (prev_state, next_loc) → FW/CR/CCR/W
- 180° turn = CR (only 1 rotation per step, rest deferred)

### 2.4 Heuristic (pibt.cpp::get_gp_h)

Priority order:
1. `traj_dists[agent]` — distance to guide path (Frank-Wolfe result)
2. `heuristics[goal]` — BFS from goal
3. Manhattan distance (fallback)

## 3. Observed Symptom: 45.6% TPG STOP

### 3.1 What TPG STOP Means

Agent has FW in staged_actions but `tpg[next_loc].front() != self`.
→ Another agent has reserved that cell and hasn't left yet.
→ Agent waits until dependency clears.

### 3.2 STOP_TPG は症状であり原因ではない

**重要**: `STOP_TPG 45.6%` は「次セルがまだ空いていない」ことの集計であり、
原因は複数ある。直接の原因として短絡してはならない。

STOP_TPG の背後にある可能性のある原因:
1. **Same-direction queueing** — 同方向の agent が corridor に集中
2. **Execution delay chain** — ランダム遅延が後続 TPG dependency を伸ばす
3. **Guide path concentration** — Frank-Wolfe が同じ corridor に集中させる
4. **Short horizon** — PIBT が 2 step しか先を見ない
5. **Rotation/post-processing delay** — 回転で 1 tick 消費
6. **TPG dependency chain depth** — 連鎖的な依存関係

Lifelong MAPF では planning と execution は結合しており、
遅延だけでも後続依存が伸びる。Planner quality だけでは説明できない
相互作用がある (ref: AAAI 2025 concurrent planning/execution).

### 3.3 Measured Evidence

From benchmark (warehouse_small 200 agents, 1000 ticks):
```
GO_FW:      35.7%  (actual movement)
GO_ROT:     12.0%  (rotating — overhead but necessary)
STOP_IDLE:   6.7%  (no plan — between planning cycles)
STOP_TPG:   45.6%  (blocked by other agents — SYMPTOM, not cause)
```

From corridor metrics (500 planning cycles):
```
opposite_t0 = 3      (head-on almost never happens)
same_dir = 1156      (same-direction queueing is common)
body_occupied = 2429  (corridors are full of agents going the same way)
```

### 3.4 切り分けが不足している指標

現在の計測だけでは改善策の根拠が弱い。以下の粒度が必要:

| 指標 | 目的 | 現状 |
|------|------|------|
| corridor/gate ごとの `recent_entries[dir]` | どの gate が支配的か特定 | 未計測 |
| `queue_ticks_at_mouth` | gate 口での待ち時間分布 | 未計測 |
| `avg_traversal_delay` | corridor 通過の平均遅延 | 未計測 |
| `spillback_ticks` | hub への spillback 頻度 | 未計測 |
| pickup_gate vs delivery_gate 分離 | pickup 起因か delivery 起因か | 未計測 |
| chosen task が跨ぐ busy gate 数 | assignment と渋滞の相関 | 未計測 |
| queue 長と task 完了時間の相関 | queueing が throughput に効くか | 未計測 |

## 4. What Can Be Changed (modifiable files)

### 4.1 const.h — Parameters

| Parameter | Current | Effect of Increase | Effect of Decrease |
|-----------|---------|--------------------|--------------------|
| PIBT_RUNTIME_PER_100_AGENTS | 10ms | More PIBT time per step, fewer flow replans | Less PIBT time, more flow replans |
| TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE | 5ms | Less flow time | More flow time |
| PLANNER_TIMELIMIT_TOLERANCE | 5ms | Less total time | More total time |

### 4.2 MAPFPlanner.cpp — Plan Steps

```cpp
min_plan_steps = min_comm_time / (action_time * max_counter) + 1
// Currently 2 steps. Can increase.
// More steps = more PIBT time needed, less flow time.
```

### 4.3 Entry.cpp — Initialization

Can change preprocessing time allocation (landmark oracle vs scheduler).

## 5. Hypotheses for Improvement

### H1: Same-direction queueing が主要ボトルネック

**観察**: op_flow は対向流にのみ強く、same-direction queue をほぼ罰していない。
1156 same-direction entries vs 3 opposite → 支配的パターンは same-direction。

**問題**: search.cpp は unmodifiable。planner 側で直接修正できない。

**対策方針**: Scheduler で traffic pattern を使って guidance を変える。
TFO (Traffic Flow Optimisation) や GGO (Guidance Graph Optimization) の
知見に近い — 広い面積の混雑ではなく、gate/corridor-direction を見る。

**注意**: zone congestion のような粗い近似は効かない (過去実験で証明済み)。
見るべきは gate/corridor 単位の direction-aware pressure。

### H2: Longer plan horizon は補助的改善

**Reasoning**: With 3+ steps, PIBT resolves conflicts further ahead.
Agents have more staged actions → fewer idle gaps → smoother TPG chains.

**Trade-off**: Each extra step costs PIBT_RUNTIME (20ms for 200 agents).
3 steps: flow_budget = 1000 - 20*3 - 5 = 935ms (vs 955ms for 2 steps).
Loss of 2% flow time → small impact on guide path quality.

**注意**: Priority 1 に置くほど強い根拠はまだない。
- Guide-path 側に予算の大半を使っているので、horizon を伸ばすと
  PIBT には効いても Frank-Wolfe の品質を落とす可能性がある
- 最近の改善は「長く先を見る」より guidance を traffic-aware にする方向
  (TFO, GGO, Online Guidance)

**Status**: Testing (horizon3 benchmark running). 結果を待って判断。

### H3: Priority boost for stuck agents

**Reasoning**: Agents with high TPG wait should get higher priority in next PIBT cycle.
Currently, priority boosts are: +1 per cycle (all active), +10 for degree-1 cells.
No boost for agents that were TPG-blocked.

**But**: Priority management is in planner.cpp (unmodifiable).
正しい方向だが現在の制約では手が届かない。計画の中心に置かない。

### H4: Task assignment should avoid creating long TPG chains

**Reasoning**: If scheduler assigns tasks that route agents through the same corridors
in the same direction, PIBT creates dense TPG chains → more STOP.

**対策**: gate_pressure_cost を zone-level proxy から corridor/gate 単位の
direction-aware pressure に拡張する。

**重要**: distance の主導権を絶対に奪わないこと。
```cpp
score = dist
      + w_gate * saturated_gate_pressure  // tie-break より少し強い程度
      + w_rot * tiny_rotation_tiebreak
```
前回の失敗から、強すぎる congestion cost は distance を覆して悪化させる。

## 6. Improvement Plan

### Priority 1: Read-only gate/corridor metrics 強化 (Executor.cpp, CorridorRegistry)

**目的**: 改善策の根拠となるデータを取る。仮説でなく計測で判断する。

追加する指標:
```
corridor/gate ごとの recent_entries[dir]  — 方向別エントリカウント
queue_ticks_at_mouth                     — gate 口での待ち tick 数
avg_traversal_delay                      — corridor 通過の平均遅延
spillback_ticks                          — hub に spillback した tick 数
pickup_gate vs delivery_gate 分離        — 原因の切り分け
```

**実装場所**: CorridorRegistry に metrics 構造体を追加。
Executor::next_command から read-only で更新。MCP 判断には影響しない。

**判断基準**: どの corridor/gate が支配的か、queue 長と throughput の相関が見えたら
Priority 2 に進む。

### Priority 2: Direction-aware gate pressure in scheduler (TaskScheduler.cpp)

**前提**: Priority 1 の計測結果で same-direction queueing が特定 gate に集中
していることが確認できた場合に実行。

CorridorRegistry の metrics を TaskScheduler の cost function に統合:
```cpp
// For each candidate task, check if the estimated path crosses
// currently saturated gates in the congested direction.
// Use corridor-level direction counts, NOT zone-level proxy.
float gate_dir_pressure = 0.0f;
for (int gate : estimated_path_gates) {
    int dominant_dir = corridor_metrics.dominant_direction(gate);
    float saturation = corridor_metrics.saturation(gate, dominant_dir);
    gate_dir_pressure += saturation;
}
score += w_gate * gate_dir_pressure;  // w_gate: weak, distance を覆さない
```

**注意**:
- distance の主導権を奪わない (w_gate は small)
- 最初は弱く入れる。強すぎると前回の zone penalty 失敗を繰り返す
- pickup_gate と delivery_gate を分離して計上

### Priority 3: Re-steal に gate pressure improvement を追加

**目的**: try_reallocation の steal/swap 判定に、gate saturation の改善量を考慮。
現在は距離コスト差のみで判定 → gate が空く re-assignment を優先する。

### Priority 4: Plan horizon 3 を試す (MAPFPlanner.cpp)

**前提**: Priority 1-3 の結果を見てから判断。

Test min_plan_steps = 3.
Measure: throughput, STOP_TPG%, STOP_IDLE%.
Expected: STOP_IDLE decreases, throughput increases if PIBT quality holds.

Horizon を伸ばすのは Frank-Wolfe budget を減らすトレードオフがある。
Guidance の質が落ちれば throughput も落ちる。慎重に判断。

### Priority 5: const.h runtime/tolerance tuning (最後)

**前提**: Priority 1-4 で構造的改善を行った後に微調整。

ボトルネック仮説が確定していない段階で runtime を増減しても
ノイズに埋もれやすい。原因が確定した後にのみ効果がある。

Test targets (if structural improvements confirm the need):
- PIBT_RUNTIME_PER_100_AGENTS: 15, 20
- TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE: 3 (from 5)
- PLANNER_TIMELIMIT_TOLERANCE: 3 (from 5)

## 7. What NOT to Do

- Do NOT modify default_planner/ files (except const.h)
- Do NOT add STOP in Executor MCP (TPG cascade, -72%)
- Do NOT clear staged_actions (predicted_states desync, -37%)
- Do NOT add supply_demand cost (always degrades)
- Do NOT treat corridor head-on as the main problem (0.6% occurrence)
- Do NOT treat STOP_TPG as a direct cause (it is a symptom of multiple factors)
- Do NOT strengthen zone-level congestion cost (too coarse, 90% penalty=0 in past tests)
- Do NOT shortcut "STOP_TPG → horizon 不足" (multiple causes behind the symptom)
- Do NOT tune const.h before structural bottleneck is identified

## 8. Key Learnings

### Good decisions made:
- head-on は主因ではないと本番計測で確認 (0.6%) — 大きい前進
- Executor STOP と staged.clear() をやめた判断は正しい (TPG/plan は結合)
- same-direction queueing に主因候補を移したのは妥当 (TFO の問題意識と一致)

### Methodological corrections (from review):
- STOP_TPG は症状。原因の切り分けを先にやる
- 改善の主戦場は horizon 延長より guidance の質 (TFO, GGO, Online Guidance)
- Scheduler で近似するなら gate/corridor-direction を見る (zone ではない)
- distance の主導権を絶対に奪わない
- 測れていない仮説に基づく tuning は後回し
