# Corridor Traffic Balancing Plan — TaskScheduler 主導

## Date: 2026-03-26
## Status: Test-first implementation plan

## 方針

A+B (entry_bias=1 + selective retreat + PRI_ONLY) を固定。
次は Executor ではなく **TaskScheduler** 主導の direction-aware corridor traffic balancing。

Layer C の hard reservation / process_new_plan() 改変は後回し。
理由: POC が long-stuck を改善しなかった + Executor/TPG のリスクが高い。

## 根拠

### なぜ TaskScheduler か

1. 今効いている改善は guide path / task exposure を穏やかに変える方向
2. Scheduler にはすでに corridor 圧力の足場がある
   - `gate_pressure_cost()`: zone_path_segments のbottleneck penalty
   - `DIR_WEIGHT = 0.0f`: dormant な方向考慮 excess weight
   - `ObservedCongestion`: segment_load / segment_committed / segment_dir_flow
3. Executor は staged_actions + TPG の結合が強く、hard invariant のリスクが高い
4. 文献の流れ: guidance / traffic shaping を上流で最適化する方向が主流

## 設計

### Core Concept

Task 割り当て時に、候補 task の shortest path が使う corridor の
**方向別 load** を推定し、**capacity 超過分にだけ** penalty を掛ける。

```
for each candidate (agent, task):
    estimate corridor usage on agent → task path
    for each corridor on path:
        load = current same-direction agent count
        capacity = corridor_length
        if load > capacity:
            penalty += EXCESS_WEIGHT * (load - capacity)
    total_cost = distance + existing_penalties + corridor_excess_penalty
```

### 重要な制約

1. **penalty は capacity 超過分のみ**: distance 優位を壊さない
2. **方向考慮**: 同方向は OK、対向は penalty
3. **Fairness**: aging で少数方向を starvation させない

## Implementation (Test-First)

### Step 1: テスト作成

**ファイル**: `tests/scheduler_corridor_balance_test.cpp`

固定 task 集合で以下を測定:
- same-dir load variance across corridors
- hot corridor entries
- throughput, max_streak, >100
- 5 seeds で再現性確認

### Step 2: 最小実装

**ファイル**: `src/TaskScheduler.cpp`

`compute_task_cost()` に D5 として追加。

既存インフラの活用:
- `CorridorRegistry.check_entering()`: entry edge detection O(1)
- `corridor_tracker.committed_load[]`: per-corridor load
- `ObservedCongestion.segment_dir_flow[]`: directional flow

新規追加:
- Per-corridor directional load: `int dir_load[corridor_id][direction]`
- Aging: `int last_assign_tick[corridor_id][direction]`

### Step 3: パラメータ

```
PARAM_DIR_BALANCE = 2.0f  // excess penalty weight
DIR_CAPACITY_BASE = 1     // base capacity per corridor cell
DIR_AGING_TICKS = 50      // starvation prevention
```

### Step 4: Map gating

warehouse/sortation のみ。

### Step 5: ベンチマーク

quick 3 runs + medium regression check。

## 成功条件

| 指標 | 現在 (A+B) | 目標 |
|------|-----------|------|
| warehouse throughput | 457 mean | > 460 |
| max_streak | 325-387 | < 300 |
| >100 agents | 22-35 | < 20 |
| random/paris/brc202d | no regression | no regression |

## やらないこと

- process_new_plan() の hard reservation
- intersection no-stop を hard invariant として実装
- brc202d の corridor 最適化 (別トラック)

## 参考

- OGGO 2025, TFO AAAI 2024, ARCS EnvOpt
- 既存 gate_pressure_cost(), ObservedCongestion
