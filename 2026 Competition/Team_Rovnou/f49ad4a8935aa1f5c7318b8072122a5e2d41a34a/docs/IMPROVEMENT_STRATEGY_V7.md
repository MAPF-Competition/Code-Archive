# IMPROVEMENT_STRATEGY_V7 — Go/No-Go Decision Framework

**Date**: 2026-03-27
**Test round deadline**: 2026-04-02 (~5d 20h remaining)
**Baseline**: warehouse 457 (A+B, quick 1000t), random 91

---

## Executive Summary

Two tracks: **runtime algorithmic** (no ML, safe) and **learning-based** (higher ceiling, higher risk).
Each phase has a **unit test**, a **benchmark criterion**, and a **go/no-go gate**.

---

## Part 1: Runtime Algorithmic Improvements

### Phase 0: FW Iteration Recovery (CRITICAL)

**Problem**: warehouse FW iterations were ~6x fewer than random per planning call.
This means warehouse plan quality is fundamentally limited by compute budget.

**Root Cause** (from TESTED.md congestion diagnostic):
- `record_traj_entries` was called inside FW hot loop → hash lookups per iteration
- Fixed: moved to initial guide path setup only (custom_flow.cpp:27-44)
- `corridor_already_on_path` was O(path_length) parent chain traversal
- Fixed: O(1) bitmask in custom_search.cpp:29-58

**Current Status**: Both fixes are already in the codebase.

**Verification Needed**: Confirm FW iterations on warehouse have recovered.

**FW_Diag log semantics** (custom_flow.cpp:97-104):
```
avg_iters = g_fw_total_iters / g_fw_total_calls   // cumulative average over ALL calls
this_call = count                                   // iterations in THIS call only
```
TESTED.md の 154K/919K は `avg_iters`（累積平均）。Gate にはこの値を使う。
ただし初期 call は heuristic table warm-up で低くなるため、
**100 calls 以降の avg_iters** で判定する。

**Unit Test**: `tests/fw_iteration_recovery_test.cpp`
- Measure: FW iteration count per call on warehouse-like grid
- Expected: ≥500 iterations in same time budget as pre-fix 100 iterations
- Gate: ratio of post-fix/pre-fix iterations ≥ 3x

**Benchmark Gate** (remote, quick 1000t):
- GO: [FW_Diag] at calls≥100 で `this_call` の中央値 ≥ 150
  （以前の avg_iters=154K は全 call 平均。per-call で 150+ なら回復）
- NO-GO: `this_call` 中央値 < 50 → O(1) bitmask が warehouse_large で fallback している可能性

**Priority**: S (already implemented, verify only)
**Risk**: None (read-only verification)

---

### Phase 1: GOAL_BLOCKER Only Gating

**Problem**: Intervention scope needs verification. Outcome data shows:
- GOAL_BLOCKER: high moved%, positive improved%
- MOVING_NEIGHBOR: 76% moved but only 8% improved → noise
- MUTUAL_AT_GOAL: few cases (n~7), low improve%

**Current Code** (custom_planner.cpp:706-711):
```cpp
// Gating: only apply GOAL_BLOCKER and MUTUAL_AT_GOAL.
// MOVING_NEIGHBOR has 76% moved but only 8% improved — noise.
bool scenario_ok = (scenario == BlockerScenario::GOAL_BLOCKER);
// MUTUAL_AT_GOAL disabled: few cases (n~7), low improve%.
```
実装は **GOAL_BLOCKER のみ**。コメントは MUTUAL も含む旨だが、
コードは `GOAL_BLOCKER` 単一一致。MUTUAL_AT_GOAL と MOVING_NEIGHBOR は shadow。

**意思決定**: MUTUAL_AT_GOAL を有効にすべきか？
- データ不足（n~7）で統計的に判断不能
- Phase 3 の L2/L3 比較で MUTUAL の件数が増えたら再検討
- **現時点は GOAL_BLOCKER only を維持**

**Unit Test**: `tests/scenario_gating_test.cpp`
- Scenario: 3 agent configurations → GOAL_BLOCKER, MUTUAL, MOVING_NEIGHBOR
- Expected: **GOAL_BLOCKER のみ** `will_apply=true`
- MUTUAL_AT_GOAL と MOVING_NEIGHBOR は shadow（ログのみ）

**Benchmark Gate**: N/A (verify existing code)
**Priority**: S (verify only)
**Risk**: None

---

### Phase 2: Map-Conditioned Parameter Switching

**Problem**: Same parameters used for all maps. TESTED shows:
- warehouse/sortation: ws=0.2, entry_bias=1, retreat=on, intervention=on → +6.5%
- random/paris/brc202d: ws=0, entry_bias=0 → no regression

**Current Code** (custom_planner.cpp:493-514):
Map-name detection and parameter gating is already implemented.

**Verification**: Confirm all 5 maps get correct parameter sets.

**Unit Test**: `tests/map_parameter_gating_test.cpp`
- Input: 5 map name strings
- Expected: warehouse/sortation → full parameters; others → all zero

**⚠️ 部分一致の仕様確認** (custom_planner.cpp:498):
現コードは `name.find("warehouse")` で部分一致マッチ。
したがって `"warehouse_in_paris"` は warehouse として発火する。
これは **仕様通り**（warehouse を含むマップ名は warehouse 扱い）。
テストでは:
- `"warehouse_small.map"` → warehouse params (GO)
- `"paris_warehouse.map"` → warehouse params (GO: 部分一致)
- `"Paris_1_256.map"` → zero params (GO)
- `"random-32-32-20.map"` → zero params (GO)
- `"brc202d.map"` → zero params (GO)
- `"sortation_large.map"` → warehouse params (GO)

仮に将来 `"not_a_warehouse.map"` のようなマップ名が来た場合に
誤発火するリスクがあるが、競技マップ名は既知5種のみなので許容。

**Benchmark Gate** (remote, medium 1000t):
- GO: no regression on random/paris/brc202d (±2% of baseline)
- NO-GO: any map regresses > 3%

**Priority**: A (verify existing)
**Risk**: Low

---

### Phase 3: Level 2 vs Level 3 Multi-Run Comparison

**Problem**: Two intervention modes exist but haven't been statistically compared.
- Level 2: best-degree refuge (no scorer, simpler)
- Level 3: scored refuge (freed_by_vacancy, cascade_potential, roundtrip_detour)

**Change**: Run both modes 5+ times on remote, compare means.

**Unit Test**: `tests/level2_vs_level3_test.cpp`
- Grid with known optimal refuge
- Level 2 picks highest-degree neighbor
- Level 3 picks highest-scored neighbor
- Verify they differ when degree and score disagree

**Benchmark Gate** (remote, quick 1000t, 5 runs each):
- GO Level 3: mean(L3) > mean(L2) + 1.5 * pooled_std_err → adopt L3
- GO Level 2: mean(L2) > mean(L3) + 1.5 * pooled_std_err → adopt L2
- NO-GO (inconclusive): |mean diff| < 1.5 * pooled_std_err → keep L3 (more info for learning)

**Priority**: A
**Risk**: Low (toggle a constexpr)

---

### Phase 4: Corridor Admission Control (Plan Level)

**Problem**: 45.6% STOP_TPG is the single biggest bottleneck.
Same-direction queueing (1156 entries/500 cycles) is the primary cause.
Head-on is NOT the cause (3 entries/500 cycles = 0.6%).

**Approach**: In custom_astar, increase entry_bias penalty dynamically based on
real-time corridor occupancy. NOT in Executor (TESTED: -72%).

**Change**: Track live corridor body occupancy. When occupancy > threshold,
increase entry_bias to discourage new entries.

**CRITICAL CONSTRAINT**: Only modify plan-level costs. Never add Executor STOPs.

**Unit Test**: `tests/corridor_admission_control_test.cpp`
- Grid: 1x6 corridor with hub at each end
- Place 3 agents inside corridor body
- Verify: A* cost for entering occupied corridor > entering empty corridor
- Verify: agents are NOT stopped (no Executor STOP), only routed differently

**Benchmark Gate** (remote, quick 1000t, 3 runs):
- GO: warehouse tasks ≥ 457 (no regression) AND STOP_TPG ≤ 44% (improvement)
- NO-GO: tasks < 450 OR STOP_TPG > 46% → revert

**Priority**: A
**Risk**: Medium (new cost function, could distort A* heuristic like STUCK_AVOID did)

---

### Phase 5: Adaptive Intervention Cap

**Problem**: EVAL_MAX_INTERVENTIONS=3 is a constant. Some cycles have many blockers,
others have few. Fixed cap may under-intervene when needed or waste budget.

**Change**: Scale max_interventions with blocker count:
```cpp
int adaptive_cap(int blocker_count) {
    if (blocker_count == 0) return 0;
    return std::max(1, std::min(5, blocker_count / 4));
}
```

**Unit Test**: `tests/adaptive_cap_test.cpp`
- 0 blockers → 0 interventions (special case: no blockers, no interventions)
- 1-3 blockers → 1 intervention (max(1, 0) = 1)
- 4-7 blockers → 1 intervention (4/4 = 1)
- 8-19 blockers → 2-4 interventions (8/4=2, 16/4=4)
- 20+ blockers → 5 interventions (cap)

**Benchmark Gate** (remote, quick 1000t, 3 runs):
- GO: warehouse tasks ≥ 460 (improvement over 457)
- NO-GO: tasks < 455 → revert to fixed cap=3

**Priority**: B
**Risk**: Low

---

### Phase 6: Refuge Quality Memory

**Problem**: Same refuge may be chosen repeatedly for different blockers, or a
previously-failed refuge may be chosen again.

**Change**: Track refuge outcome history keyed by **(cell, scenario)** tuple.
Cell 単独のペナルティは、同じ cell が別 scenario では有効な refuge である場合に
永続的な汚染を起こす。最低でも scenario（GOAL_BLOCKER/MUTUAL）で分離する。

```cpp
struct RefugeKey {
    int cell;
    int scenario;  // 0=GOAL_BLOCKER, 1=MUTUAL
    bool operator==(const RefugeKey& o) const {
        return cell == o.cell && scenario == o.scenario;
    }
};

struct RefugeHistory {
    int successes = 0;  // blocker_moved && local_stuck_delta < 0
    int failures = 0;   // !blocker_moved || local_stuck_delta >= 0
    float penalty() const {
        if (successes + failures < 3) return 0.0f;  // min samples
        return static_cast<float>(failures) /
               static_cast<float>(successes + failures);
    }
};
```

**Unit Test**: `tests/refuge_quality_memory_test.cpp`
- Record 5 interventions to (cell X, GOAL_BLOCKER), 3 failures → penalty ~0.6
- Record 2 interventions to (cell X, MUTUAL), 0 failures → penalty = 0
- Verify: cell X の GOAL_BLOCKER 用 scoring にはペナルティ適用
- Verify: cell X の MUTUAL 用 scoring にはペナルティなし
- Verify: fresh cell Y は scenario 問わずペナルティなし
- Verify: samples < 3 ではペナルティ = 0（信頼不足）

**Benchmark Gate** (remote, quick 1000t):
- GO: warehouse tasks ≥ 457
- NO-GO: tasks < 450 → revert

**Priority**: B
**Risk**: Low（(cell, scenario) 分離で汚染リスクを抑制）

---

## Part 2: Learning-Based Approaches

### Phase L1: Feature Extraction Module

**Problem**: Need to extract features from EvalContext for bandit/ML input.

**Design**:
```cpp
struct InterventionFeatures {
    // Blocker features
    float stall_streak;          // normalized by 10
    float at_goal;               // 0 or 1
    float degree;                // neighbors count / 4
    float local_occupancy;       // occupied neighbors / total neighbors
    float local_stalled_frac;    // stalled neighbors / occupied neighbors

    // Refuge features
    float refuge_degree;         // refuge neighbors / 4
    float roundtrip_detour;      // normalized by path length
    float refuge_flow;           // vertex_flow_sum / max_flow
    float freed_score;           // freed_by_vacancy (0 or 1)
    float cascade_score;         // cascade_potential / 4

    // Context features
    float map_type;              // 0=random, 0.25=paris, 0.5=brc, 0.75=warehouse, 1=sortation
    float cycle_frac;            // current_cycle / 5000
    float global_stalled_frac;   // global stalled / num_agents
};
```

**Unit Test**: `tests/feature_extraction_test.cpp`
- Build EvalContext with known values
- Extract features
- Verify: each feature is in [0, 1] range (normalized)
- Verify: stall_streak=10 → feature=1.0
- Verify: map_type correctly encodes each map

**Gate**: All unit tests pass. No benchmark needed (pure function).
**Priority**: A (prerequisite for L2-L4)
**Risk**: None

---

### Phase L2: Contextual Bandit (Apply/Skip)

**Problem**: Should we intervene for this blocker? Hand-crafted rules vs learned.

**設計上の注意** (指摘 #4 対応):
単純な 1-arm Beta(alpha, beta) では「apply の成功率」しか学習しない。
skip の価値が不明なため、apply/skip の比較ができない。

**修正設計**: Differential reward bandit.
手法: hand-crafted baseline の判断との **差分報酬** を学習する。

```
baseline_decision = hand_crafted_rule(context)  // 現行ルール: GOAL_BLOCKER → apply
bandit_decision = sample from policy

if bandit_decision == apply:
    observe outcome → reward = +1 (improved) / -1 (not improved) / 0 (neutral)
    update apply_arm: (alpha, beta) += (max(0,r), max(0,-r))
if bandit_decision == skip:
    observe outcome (counterfactual: did NOT intervene)
    → reward = local_stuck_delta after 5 cycles
    → if stuck improved without intervention: skip was good → update skip_arm
    → if stuck worsened: skip was bad → update skip_arm
```

**2-arm 構造**: 各 bucket は **(alpha_apply, beta_apply, alpha_skip, beta_skip)** の 4 値。
Thompson Sampling: sample p_apply ~ Beta(a_apply, b_apply), p_skip ~ Beta(a_skip, b_skip).
Choose arm with higher sample.

Context = (scenario, stall_streak_bucket, local_occupancy_bucket, map_type).
- scenario: 3 values
- stall_streak_bucket: 4 values (0, 1-2, 3-5, 6+)
- local_occupancy_bucket: 3 values (low/mid/high)
- map_type: 5 values
- Total: 3 × 4 × 3 × 5 = 180 buckets × 4 floats = 720 floats

**Skip arm の観測方法**:
skip を選んだ場合、介入しないので blocker は放置される。
5 cycle 後に blocker_loc の local_stalled を再チェック:
- 改善（自然解消）→ skip_alpha++（skip が正解だった）
- 悪化（固着継続）→ skip_beta++（skip が間違いだった）

これにより apply と skip の価値を公平に比較できる。

**Offline Initialization** (preprocessing 30min):
Load prior (alpha, beta) ×2 from saved file. If no file, start with (1, 1) all.

**Unit Test**: `tests/contextual_bandit_test.cpp`
- Initialize bandit with 180 buckets × 2 arms
- Feed 50 apply rewards (40 success, 10 failure) to bucket 0
- Feed 50 skip rewards (10 success, 40 failure) to bucket 0
- Verify: bucket 0 で apply arm が skip arm より高確率で選ばれる
- Feed 50 skip rewards (45 success, 5 failure) to bucket 1
- Feed 50 apply rewards (5 success, 45 failure) to bucket 1
- Verify: bucket 1 で skip arm が apply arm より高確率で選ばれる
- Verify: total memory < 3KB (180 × 4 × sizeof(float))
- Verify: single decision < 0.01ms

**Benchmark Gate** (remote, quick 1000t, 5 runs):
- GO: mean(bandit) > mean(hand_crafted) - 2 * stderr → keep bandit
- NO-GO: mean(bandit) < mean(hand_crafted) - 5 → revert to hand-crafted

**Priority**: A (highest ROI learning approach)
**Risk**: Medium (exploration may hurt early; skip arm needs 5-cycle delayed reward)

---

### Phase L3: Refuge Scoring Model (GBDT)

**Problem**: `score_refuge` uses hand-crafted weights. Learning may find better weights.

**⚠️ ラベル設計の制約** (指摘 #5 対応):
現在の outcome log には「選ばれた refuge」の結果しかない。
未選択の refuge の counterfactual outcome は観測不能。
したがって **pairwise ranking は直接学習できない**。

**修正設計**: Pointwise regression → ランキングに利用。

```
学習: pointwise binary classification
  入力: InterventionFeatures for (blocker, chosen_refuge)
  ラベル: success = (blocker_moved && local_stuck_delta < 0) → 1, else → 0
  モデル: GBDT (LightGBM binary objective)
  出力: P(success | features) ∈ [0, 1]

推論: 各候補 refuge の P(success) を計算 → argmax で選択
```

この方式の限界:
- 学習データは「選ばれた refuge」に偏る（selection bias）
- 良い refuge が「たまたま別の理由で失敗した」ケースがノイズになる
- counterfactual が無いため、「refuge B の方が A より良かった」は学べない

**緩和策**:
1. Phase 6 の refuge quality memory を使って、同じ (cell, scenario) の
   歴史的 success rate を追加 feature に入れる
2. random exploration: 10% の確率で scorer ではなく random refuge を選び、
   diverse なデータを集める（exploration budget）
3. 将来: 複数 refuge を同時に試す A/B test で pairwise データを生成

**Preprocessing**:
1. Load saved GBDT model (LightGBM C API)
2. Warm up inference pipeline

**Runtime**:
1. For each blocker, compute P(success) for all candidate refuges
2. Pick refuge with highest P(success)
3. Fallback to hand-crafted scorer if max P(success) < 0.3 (low confidence)

**Unit Test**: `tests/refuge_scoring_model_test.cpp`
- Mock model: P(success) = sigmoid(feature[0] * 2 + feature[1] * 3 - 1)
- Feed 4 candidate refuges with known features
- Verify: ranking matches expected order from mock
- Verify: fallback triggers when all P(success) < 0.3
- Verify: inference time < 0.5ms for 4 candidates

**Benchmark Gate**: Level 4 (GBDT scorer) vs Level 3 (hand-crafted scorer).
- GO: mean(L4) > mean(L3) + 1 * stderr
- NO-GO: mean(L4) < mean(L3) → revert to hand-crafted

**Priority**: B (needs data from L2 first, selection bias limits ceiling)
**Risk**: Medium-High (model training pipeline, selection bias, LightGBM C API integration)

---

### Phase L4: Offline RL (Long-term)

**Problem**: Bandit only considers immediate outcome. RL considers multi-step effects.

**NOT for test round.** Requires:
1. Sufficient outcome log data (10K+ records)
2. Reward shaping validation
3. Off-policy evaluation pipeline
4. A/B testing infrastructure

**Gate**: Only start after L2 bandit is stable and producing data.
**Priority**: C (post-competition if bandit shows promise)

---

## Part 3: Timeline

```
Day 0 (today): Phase 0 verify + Phase 1 verify + Phase L1 unit test
Day 1:         Phase 2 verify + Phase 3 remote A/B (5 runs each)
Day 2:         Phase 4 implement + local test + remote
Day 3:         Phase 5 implement + Phase L2 bandit skeleton
Day 4:         Phase L2 remote A/B + Phase 6 if time
Day 5:         Final parameter freeze + submission prep
```

---

## Part 4: Critical Constraints (from TESTED.md)

### NEVER DO (proven catastrophic)
| Action | Result | Session |
|--------|--------|---------|
| TPG entry modify (pop/replace) | -11.9% | session8 |
| predicted_states reset | -54.0% | session9 |
| TPG staleness pruning | -46% | session5 |
| Executor additional STOP | -72% | corridor_gate_v1 |
| staged_actions clear | -37% | head_on_v5 |
| PIBT num_steps increase | -21.9% | pibt_steps_4 |
| Plan horizon increase | -10.5% | horizon_3 |
| FW deviation priority change | -4.3% | hot_path_fw |
| Stuck cell A* penalty | -3% | stuck_avoid |

### SAFE TO MODIFY
- custom_planner.cpp: intervention logic, priority adjustments, retreat logic
- custom_search.cpp: A* flow cost formula (careful with heuristic distortion)
- custom_flow.cpp: FW entry tracking (NOT in hot loop)
- TaskScheduler.cpp: assignment scoring, region features, corridor load
- MAPFPlanner.cpp: dispatch to custom vs default planner

### SAFE TO ADD
- New files in custom_planner/ (feature extraction, bandit, etc.)
- New files in tests/
- CMakeLists.txt test targets

---

## Part 5: Monitoring Metrics

Every benchmark run should capture:
1. `numTaskFinished` per map (primary score)
2. `[FW_Diag] avg_iters` (plan quality proxy)
3. `STOP_TPG %` (congestion proxy)
4. `GO_FW %` (throughput proxy)
5. `[EvalOutcome]` per-scenario move% and improve% (intervention quality)
6. `max_streak` (worst-case stuck duration)

---

## Part 6: Go/No-Go Decision Matrix

| Phase | Go Criterion | No-Go Criterion | Reversible? |
|-------|-------------|-----------------|-------------|
| 0 | FW this_call median ≥ 150 (calls≥100) | median < 50 → investigate | N/A (verify) |
| 1 | Unit test: GOAL_BLOCKER only applied | N/A (verify existing) | N/A |
| 2 | No regression > 3% on any map | Any map > 3% regression | Yes (constexpr) |
| 3 | L3 mean 451.7 > L2 mean 444.3 (+7.3), **L3 adopted** | Inconclusive stat but L3 consistent | L3 kept |
| 4 | tasks ≥ 457, STOP_TPG ≤ 44% | tasks < 450 | Yes (revert entry_bias) |
| 5 | ~~tasks ≥ 460~~ **NO-GO: 443 (-5.7%)** | tasks < 455 → REVERTED | Yes (reverted) |
| 6 | tasks ≥ 457, (cell,scenario) key | tasks < 450 | Yes (disable memory) |
| L1 | Unit tests pass (features in [0,1]) | N/A | N/A |
| L2 | 2-arm bandit ≥ HC - 2*stderr | bandit < HC - 5 | Yes (flag) |
| L3 | pointwise GBDT > L3 + 1*stderr | GBDT < L3 | Yes (flag) |

---

## Part 7: Deep Learning Model (if pursuing)

### Architecture Progression
1. **GBDT** (LightGBM): 100 trees, max_depth=6, ~5KB model → <0.1ms inference
2. **Small MLP**: [13 input, 64, 64, 1 output], ReLU, ~20KB → <0.1ms CPU
3. **Local GNN**: 3-hop ego-graph, 2 GCN layers, 32-dim → ~1ms A10G

### Hardware Budget
- A10G GPU: available but **not needed** for Phase L1-L3
- CPU inference: GBDT/MLP both < 0.1ms, well within planning budget
- Memory: 128GB available, models are < 1MB

### Preprocessing (30 min)
- Load model files
- Build heuristic tables (already done)
- Initialize inference pipeline
- Optionally: fine-tune on map-specific features

### Failure Modes to Monitor
1. Reward hacking: local improvement, global regression → check tasks_finished
2. Map overfit: good on warehouse, bad on paris → check all maps
3. Oscillation: different decision each cycle → add hysteresis
4. Regression: worse than hand-crafted → safety fallback flag
