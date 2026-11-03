# Improvement Plan v6 — Evidence-Based Direction

## 0. Current State

### Best Score
- warehouse_small 1000t: **425** (+1.2% vs baseline 420)
- All maps: no regression

### Key Metrics (warehouse_small, 5000t)

```
t=500:  GO_FW=43.4% GO_ROT=16.7% IDLE=8.9%  TPG_STOP=31.0%
t=1000: GO_FW=36.7% GO_ROT=12.4% IDLE=7.4%  TPG_STOP=43.5%
t=2000: GO_FW=27.9% GO_ROT= 8.7% IDLE=6.2%  TPG_STOP=57.2%
t=5000: GO_FW=18.9% GO_ROT= 5.4% IDLE=6.3%  TPG_STOP=69.4%
```

**Critical finding: TPG_STOP は 31% → 69% と時間経過で悪化する。**
Plan 品質が時間と共に劣化 → agents が shelf area に集中 → flow network 飽和。

### Wait Duration Distribution (t=1000)
```
short (1-10 ticks):  422 (27%)
mid (11-30 ticks):   562 (36%)
long (31+ ticks):    608 (39%)  ← long waits が最多
```

Long waits (31+ ticks) が全体の 39%。これは 3+ action 分の停滞。

## 1. Root Cause Analysis

### 1.1 STOP_TPG は症状、原因は複合的

STOP_TPG 69.4% (t=5000) の背後:

1. **Frank-Wolfe guide path concentration** (proven)
   - op_flow は対向のみペナルティ、same-direction は無視
   - same_dir entries = 1156 vs opposite = 1 (計測済み)
   - 多くの agent が同じ corridor を同方向に通る

2. **Agent density escalation** (measured)
   - TPG_STOP が 31%→69% と単調増加
   - task 完了 → 新 task → shelf area に再集中 → 渋滞悪化

3. **Short plan horizon** (measured, intervention failed)
   - 2-step plan = 20 ticks の情報しかない
   - horizon 3 は -10.5% (flow budget 圧迫)

4. **Delay chain amplification** (inferred)
   - Random delay で 1 agent が止まる → TPG chain 全体が遅延
   - Long waits (39%) はこの chain 伝播の表れ

### 1.2 修正可能なレバーの整理

| レバー | ファイル | リスク | 期待効果 |
|--------|---------|--------|---------|
| const.h timing | const.h | 低 | 小 (数%) |
| Scheduler gate pressure | TaskScheduler.cpp | 低 | 小~中 |
| Scheduler re-steal | TaskScheduler.cpp | 低 | 小 |
| Plan post-process | MAPFPlanner.cpp | 中 | 不明 |
| Executor metrics | Executor.cpp | なし | 計測のみ |

### 1.3 修正できないもの

- search.cpp: flow cost formula (same-direction blind)
- pibt.cpp: PIBT algorithm, priority management
- flow.cpp: Frank-Wolfe replan logic
- planner.cpp: multi-step loop, state management

## 2. Proposed Actions (priority order)

### Action 1: const.h PIBT_RUNTIME 削減 (Day 1)

**仮説**: PIBT_RUNTIME=10 は warehouse_small で過剰。
PIBT は 200 agents を ~22ms で処理 (実測)。budget 20ms は十分。
削減して Frank-Wolfe に時間を渡す。

**PIBT の実際の挙動**:
- flow_end_time までは Frank-Wolfe が回る
- PIBT はその後に実行 (時間制限なし、完了まで走る)
- PIBT_RUNTIME は flow_end_time の計算にのみ影響
- 小さくすると flow_end_time が後ろにずれ → FW の iteration が増える

**テスト**:
```
PIBT_RUNTIME=10 (current): flow=955ms → baseline
PIBT_RUNTIME=5:            flow=975ms → +2.1% FW time
PIBT_RUNTIME=1 (original): flow=991ms → +3.8% FW time
```

**リスク**: PIBT が時間超過しても crash しない (soft limit)。
throughput 悪化なら即 revert。

### Action 2: Direction-aware corridor metrics 追加 (Day 1-2)

**目的**: 改善策の根拠データ。計測のみ、介入なし。

process_new_plan 内で plan から方向別 corridor flow を集計:
```
corridor_dir_flow[cor_id][dir] += agent_count
top_5_busiest_corridors[dir]
avg_agents_per_corridor
```

### Action 3: const.h tolerance 削減 (Day 2)

```
TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE: 5 → 2 (+3ms FW)
PLANNER_TIMELIMIT_TOLERANCE: 5 → 3 (+2ms total)
```

合計 +5ms → flow_budget +0.5%。リスク極小。

### Action 4: Scheduler gate_pressure_cost の calibration (Day 2-3)

**計測結果に基づく調整**:

現在: PARAM_BETA=3.0, SEG_CAP_BASE=1.0, MAX_GATE_PEN=8.0
これは segment_load (location-based) を使う。

**問題**: segment_load は process_new_plan の predicted_states ベース。
実際の agent 位置とずれる (10 tick 遅延)。

**改善案**: ObservedCongestion に direction-aware flow を追加:
```cpp
// 各 corridor の方向別最近エントリ数 (sliding window)
std::vector<std::array<int, 2>> corridor_recent_flow;
```

TaskScheduler::plan() で rebuild 時に計算。
gate_pressure_cost に方向別 flow を使う。

### Action 5: Re-steal に gate pressure 統合 (Day 3)

```cpp
// 現在:
steal_gain = victim_cost - new_cost

// 改善:
steal_gain = (victim_cost - new_cost) + lambda * gate_pressure_reduction
```

gate が saturated な task を steal して、空いた gate 経由の task に置換。
lambda は小さく (distance 主導を維持)。

## 3. テスト計画

### A/B bench (各 1000t + 5000t)

```
A: baseline (current best: 425 at 1000t)
B: PIBT_RUNTIME=5
C: PIBT_RUNTIME=5 + tolerance=2/3
D: C + gate_pressure calibration
```

### 指標

各ベンチで取得:
- numTaskFinished (primary)
- STOP_TPG% at t=500, t=1000 (TPG STOP の経時変化)
- wait_short/mid/long distribution
- corridor_dir_flow (Action 2 で追加)

### Regression

- random, paris, brc202d: ≤2% regression
- warehouse_small: improve or neutral

## 4. Revert Criteria

- warehouse_small ≥ 3% regression → revert
- Any map ≥ 2% regression → revert
- STOP_TPG increase > 5% absolute → revert
- numScheduleErrors increase → revert

## 5. What NOT to Do

- Executor MCP STOP (TPG cascade, -72%)
- staged_actions.clear() (predicted_states desync, -37%)
- Plan horizon increase (flow budget 圧迫, -10.5%)
- supply_demand cost (always degrades)
- Zone-level congestion penalty as main signal (90% penalty=0)
- Corridor head-on prevention (0.6% occurrence)
- 仮説だけの大改造 (先に計測)
