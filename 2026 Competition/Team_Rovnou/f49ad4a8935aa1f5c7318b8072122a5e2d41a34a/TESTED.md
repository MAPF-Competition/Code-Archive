# TESTED.md — Tried and Observed Issues

Record things we've tested so that we don't repeat the same experiments.

---

## E1: process_new_plan window cap — BREAKTHROUGH (2026-03-29)

**変更**: process_new_plan() で plan 全体を staged + TPG に push していたのを、
window_size (= min_comm_time / action_time / max_counter = 1) で cap。

**結果**:
| Duration | Before (no cap) | After (window=1) | Delta |
|----------|----------------|-------------------|-------|
| 1000t | 472 | **606** | **+28%** |
| 5000t | ~806 | **1624** | **+101%** |

**根本原因**: process_new_plan() が plan の全 timestep を staged_actions + TPG に push。
agents が予定通り進めないと ghost entries が蓄積。
TPG entries の 92% が ghost, ghost fronts が 4000 agent-cell pairs を block していた。

window cap により:
- TPG entries: 7284 → 1383 (-81%)
- Ghost fronts: 930 → 510 (-45%)
- Blocked by ghost: 4000 → 301 (-92%)
- stop_tpg: 36% → 21% (-15pp)
- go_fw: 43% → 55% (+12pp)

**window_size は計算されていたが使われていなかった。1行の変更。**

E1a (window=2): tasks=456 (ghost が復活)。window=1 が最適。

**Baseline 更新 (2026-03-29):**
| Config | 1000t | 5000t |
|--------|-------|-------|
| E1 + planner ON | ~556-606 | 1624 |
| **E1 + planner OFF (current)** | **~565** | **1560** |

Planner features (macro, adaptive guide) は E1 regime で neutral (variance 内)。
planner OFF の方がシンプルで overhead なし。

**Submission baseline 確定 (2026-03-29):**
| Config | Value |
|--------|-------|
| Executor | E1 window cap (`plan_horizon = min(plan_size, window_size)`) |
| Planner | USE_CUSTOM_PLANNER=true, all features OFF |
| Scheduler | Default (frozen) |
| Telemetry | ENABLE_DETAILED_TELEMETRY=0 |
| TPG versioning | ENABLE_TPG_VERSIONING=false |
| 1000t warehouse | ~573 |
| 5000t warehouse | 1560 |
| 5000t random | 359 |
| **Commit** | **`c87b52b`** |

Executor はこれ以上触らない。6 つの追加介入が全て regression:
E2/E3 (crash), E4 (-50%), E5 (-51%), E6a (-54%), E7a (-13%)。
E1 の window cap のみが根本改善。

---

## PIBT Preference Features (global) — Rotation Explosion (2026-03-28)

**変更**: forkedPIBT の successor sort に 5 features (productive_fwd, hindrance,
opposite_entry, evacuation, composite_score) を追加。全 agent に適用。

**結果**:
| Map | Baseline | Pref ON | Delta |
|-----|----------|---------|-------|
| warehouse | 468 (A only) | 379 | **-19%** |

stop_tpg: 37.6% → 35.2% (改善)。go_fw: 42.8% → 38.0%。**go_rot: 18.7% → 24.3% (+5.6pp)**。

**根本原因**: rotation explosion。
- productive_fwd bonus が FW を強く優先 → agents が目標方向に向くため rotation 多用
- hindrance penalty が neighbor cell を避ける → rotation (その場回転) を選択
- rotation は 10 ticks かかるため、go_rot 増加が go_fw を圧迫
- TPG は改善したが rotation 増加が tasks を大幅減少

**教訓**:
1. rotation-heavy model (maxCount=10) では「方向を変えてから進む」コストが非常に高い
2. facing bonus / hindrance avoidance は PIBT-T (rotation あり) では rotation を誘発する
3. stop_tpg 改善は必要条件だが十分条件ではない — go_fw + go_rot のバランスが重要
4. 同じ features でも rotation なし PIBT なら有効かもしれないが、この大会の model では逆効果

---

## Pre-PIBT Seed Injection — DEAD END (2026-03-28)

**変更**: top-1 hotspot corridor 周辺の agents を solver で先に解き、
next_states + decision に seed として注入。PIBT は seeded agents をスキップ。

**結果**:
| Map | Baseline | Seed ON | Delta |
|-----|----------|---------|-------|
| warehouse | 465 | 336 | **-28%** |

stop_tpg: 36.8% → 62.8%。post-PIBT override と同じパターン。

**根本原因**: PIBT は `prev_decision` (前ステップ位置) で recursive push を管理。
seed は `decision` (今ステップ claim) に書くが、これは PIBT の占有モデルとは別物。
PIBT は seed が claim した cell を占有と認識せず、衝突が発生。

**教訓**:
1. PIBT の state (decision/prev_decision/next_states) への外部注入は **pre でも post でも不可**
2. PIBT の占有モデルは recursive push + prev_decision + decision + occupied の 4 変数連立
3. 安全な介入は **入力** (priority, goal, guide path) か **内部** (forkedPIBT successor) のみ
4. 「seed で先に決めて PIBT をスキップ」は causal ordering を壊す

---

## Post-PIBT Neighborhood Solver — DEAD END (2026-03-27)

**変更**: PIBT ステップ後に top-2 hotspot corridor 周辺の agent の action を
interval reservation ベースの solver で上書き。

**結果**:
| Map | Baseline | Solver ON | Delta |
|-----|----------|-----------|-------|
| warehouse | 465 | 344 | **-26%** |

stop_tpg: 36.8% → 62.1% (+25.3pp)。go_fw: 43.1% → 24.5%。

**根本原因**: post-PIBT action override は PIBT の causal ordering + moveCheck を破壊。
solver が action を変更 → 衝突回避保証が消失 → executor TPG が大量停止。

**教訓**:
1. PIBT 完了後の action 上書きは **絶対に不可**
2. 局所 solver は PIBT の前 (priority/goal) か内部 (successor) で介入すべき
3. post-PIBT override は見た目は simple だが causal ordering 破壊で壊滅する

---

## Global Hard Serving Window — DEAD END (2026-03-27)

**結論: global hard corridor control は全路線で失敗。v3 で全面ピボット。**

| Experiment | Config | warehouse tasks | Delta |
|-----------|--------|----------------|-------|
| Baseline | flags OFF | 465 | - |
| v1 | 全corridor, min_green=30, serving+admission | 324 | **-30.3%** |
| v2 Exp1b | length>=3, corridor-specific min_green, serving only | 377 | **-18.9%** |

**共通失敗パターン**: STOP_TPG を STOP_IDLE に置換。hard reject で corridor を閉じると、
閉鎖時間中の idle が TPG 削減を上回り net マイナス。drain_mode (両方向閉鎖) が最悪。

**v3 方針転換**:
- soft globally (adaptive guide cost, discourage but never hard-reject)
- hard locally (top-K jammed corridor のみ temporary intervention)
- execution-aware (orientation + counter を考慮した local repair)

詳細: docs/IMPL_2X_THROUGHPUT_PLAN.md v3

**教訓 (二度と繰り返さないこと)**:
1. 全 corridor への hard serving window → 必ず idle 爆増
2. drain_mode (bilateral closure) → zero throughput during drain
3. STOP_TPG を単独 objective にする → idle との communicating vessels を無視
4. global uniform policy → 局所需要に適応不可
5. parameter tuning で hard control を救おうとする → 構造的に不可能

---

## Stage 2: TPG Suspect-Front Rotation — 壊滅的悪化 (2026-03-27)

**変更**: suspect ghost front を TPG キュー末尾に回転（Stage 2 experimental heuristic）。
ENABLE_TPG_ROTATION_EXPERIMENT=1 で有効化。

**結果**:
| Map | Flag OFF | Flag ON | Delta |
|-----|----------|---------|-------|
| random | 93 | 4 | **-96%** |
| warehouse | 470 | 165 | **-65%** |

**根本原因**: TPG の不変条件 `assert(tpg[previous_locations[i]].front() == i)` 違反。
rotation で ghost A を back に移動 → 同セルに物理的に存在する agent C が front でなくなる
→ Release ビルドでは assert 消失 → ordering 破壊 → cascading block → 全体凍結。

ガードは `previous_locations[front_agent]` のみチェックしたが、
**キュー内の別 agent が同セルに `previous_locations` を持つケース**を見逃した。

**教訓**: TPG の append-only ordering は `previous_locations` 不変条件と強結合。
1-cell rotation は「front agent の previous_locations だけチェック」では不十分。
全キュー内 agent の previous_locations を検査しない限り安全に回転できない。
Corridor Mouth Gating v1 (-72%) と同一パターン: TPG ordering 変更は壊滅的。

**Stage 2 は NOT viable**。Stage 3 (reanchor: ghost 削除) に進む。

---

## Corridor Serving Window + Admission Control v1 — 悪化 (2026-03-27)

**変更**: Phase 1 (ServingWindowController) + Phase 2 (AdmissionController) を warehouse_small で有効化。
min_green=30, max_hold=100, forkedPIBT で corridor mouth の方向制御 + capacity 制限。

**結果**:
| Map | Flag OFF | Flag ON | Delta |
|-----|----------|---------|-------|
| random | 98 | 98 | ±0% |
| warehouse | 465 | 324 | **-30.3%** |

**UtilMetrics (ON)**:
- go_fw=28.4% (baseline 43.1%) — movement 大幅低下
- stop_idle=37.2% (baseline ~10%) — **corridor mouth idle が支配的**
- stop_tpg=21.8% (baseline 36.8%) — TPG blocking は改善

**根本原因**: min_green=30 ticks (=3 FW actions) が長すぎ。
warehouse_small の corridor は length=1-3 と短く、1 agent が通過するのに 10-30 ticks。
min_green=30 だと corridor が 30 ticks 片方向にロックされ、反対側の agents は idle 強制。
corridor 数が 52 もあるため、多数の agents が同時に idle 状態になる。

**教訓**:
1. min_green は corridor length に比例させるべき (length×10 ticks)
2. 短い corridor (length=1) は min_green=10 で十分
3. Admission control の capacity も corridor.length と一致させるべき
4. idle penalty が TPG reduction を相殺して net マイナス
5. random map では corridor が検出されないため影響なし (想定通り)

**次のステップ**:
- min_green を corridor-specific に (length × 10)
- 長い corridor のみ serving window を適用 (length >= 3)
- idle 増加の monitoring: stop_idle > baseline ならパラメータ緩和

---

## Main運用・Checkpoint原則

今後は `main` で進める。ただし `main` は常に「いまの最良安定構成」を保つ。

### ルール

- 未検証の runtime policy を default ON にしない。
- 実験は必ず単独 flag で ON/OFF できるように入れる。
- collector / shadow / runtime policy を混ぜない。
- rollback はまず flag OFF で行い、コードは比較可能な形で残す。
- 1 回の実験では 1 仮説だけを動かす。複数仮説を同時に混ぜない。
- benchmark を通して勝ったものだけを `main` の runtime policy に昇格する。

### 毎回残すもの

- git commit SHA
- 実験名 / 有効 flag
- benchmark 条件
  - map
  - ticks
  - seeds
- tasks finished の run 別値
- mean / std
- 回帰の有無
- log / dataset の保存先

### 昇格条件

- テスト通過
- quick benchmark 通過
- 既存ベースラインとの A/B 比較で mean が悪化しない
- regression map がない

### 典型レーン

- `stable`: 現行本番
- `collector`: logging / dataset 収集のみ
- `shadow`: 推論するが意思決定には使わない
- `runtime`: 実際の policy に反映

新しい試行は、原則として `collector -> shadow -> runtime` の順で昇格する。

---

## L2 cap=5 GOAL_BLOCKER only — σ増大、cap=3 維持 (2026-03-27)

**変更**: EVAL_LEVEL2_MODE=true, EVAL_MAX_INTERVENTIONS=5, GOAL_BLOCKER only。

**結果** (warehouse 1000t, 3 runs): 458, 459, 433 → mean=450.0, **σ=14.4**

**比較** (既存データ):
- L2 cap=3: mean=454.2, σ=6.6
- L3 cap=3: mean=451.7, σ=3.2
- MAX=3: 444, MAX=6: 426 (既存 sweep)

**結論**: cap=5 で σ が倍増 (6.6→14.4)。低品質介入が混ざる。
既存の MAX sweep (cap=3 最適) と整合。cap=3 を維持。
L3 (scorer) も Phase 3 で L2 に +7.3 勝っているため L3 を維持。

---

## Phase 5: Adaptive Intervention Cap — 悪化 (2026-03-27)

**変更**: EVAL_MAX_INTERVENTIONS を固定 3 → adaptive_cap(blocker_count) に変更。
`adaptive_cap(n) = n==0 ? 0 : max(1, min(5, n/4))`

**結果**: warehouse 1000t: 470→**443** (-5.7%)。悪化。
- applied=5 (前回 3)、improve%=56% (前回 66%)
- 介入数が増えたが品質が下がった

**原因**: scorer (Level 3) の精度が不十分な段階で介入数を増やすと、
低品質な介入が guide path を歪め、throughput が低下する。

**教訓**: 介入数を増やすのは scorer 品質が十分高くなってから。
固定 cap=3 を維持。Phase L3 (GBDT scorer) で品質が改善してから再検討。

---

## Phase 6: Refuge Quality Memory (cell, scenario) — Neutral (2026-03-27)

**変更**: 介入 outcome に基づき (cell, scenario) 単位で success/failure を記録。
MIN_SAMPLES=3 以上でペナルティ発火。REFUGE_MEMORY_WEIGHT=3.0。

**結果**: warehouse 1000t: 460 (ベースライン 457-470 の範囲内)。regression なし。
- penalty_active=0 (初期はデータ不足で未発火 — 正常)
- entries=43 (43 の (cell, scenario) ペアにデータ蓄積中)

**ステータス**: GO。長時間 (5000t) で penalty が発火し始めるか要確認。

---

## Phase L2: 2-arm Contextual Bandit — Shadow OK (2026-03-27)

**変更**: 180 bucket × 2 arm の Thompson Sampling bandit を shadow mode で追加。
apply/skip 両方の arm を outcome 観測で更新。判定には使わない（ログのみ）。

**結果**: warehouse 1000t: 460。regression なし (shadow mode)。
- avg_apply_mean=0.491, avg_skip_mean=0.325
- 30/180 buckets にデータ蓄積
- apply arm が skip arm より高い平均 → hand-crafted の GOAL_BLOCKER 介入は有効

**ステータス**: GO。データ蓄積を継続し、十分集まったら active mode に切り替え検討。

---

## Phase 3: Level 2 vs Level 3 比較 — L3 採用 (2026-03-27)

**条件**: GOAL_BLOCKER only, cap=3, cooldown=5, warehouse only, Docker local 3 runs each

| Mode | Run 1 | Run 2 | Run 3 | Mean | Std |
|------|-------|-------|-------|------|-----|
| L3 (scored) | 453 | 454 | 448 | **451.7** | 3.2 |
| L2 (best-degree) | 444 | 436 | 453 | **444.3** | 8.5 |

**差分**: L3 - L2 = +7.3 tasks。統計的には inconclusive (t≈1.4) だが L3 全 run が L2 平均を上回る。

**介入品質**:
- L3: move%=59-74%, **improve%=60-70%** ← throughput 改善に効く refuge を選ぶ
- L2: move%=69-80%, **improve%=56-61%** ← blocker は動くが throughput は改善しない

**結論**: L3 (scored refuge) を採用。scorer の freed_by_vacancy, cascade_potential,
roundtrip_detour が throughput 改善に有効な refuge 選択に寄与している。

**備考**: L3 の std=3.2 vs L2 の std=8.5。L3 の方が安定性も高い。

---

## Phase 0: FW Iteration Recovery — 確認済 (2026-03-27)

**検証**: O(1) bitmask 最適化 + FW hot loop から entry tracking 除去の効果確認。

**結果** (warehouse 1000t, Docker local):
```
[FW_Diag] calls=100 total_iters=88472334 avg_iters=884723 this_call=1036290
```

**改善**: avg_iters=884K (TESTED.md の 154K から **5.7倍回復**)。
GO_FW=43.1% (以前 35.8%)、STOP_TPG=36.8% (以前 44.9%)。

---

## 新ベースライン: GOAL_BLOCKER only evaluator (2026-03-27)

**構成**:
- Layer A: entry_bias=1 (check_entering, warehouse/sortation)
- Layer B: selective retreat (COR_BODY, threshold=1 for two-hub corridor)
- PRI_ONLY: goal-arrived priority -5
- Evaluator: GOAL_BLOCKER only, MAX_INTERVENTIONS=3, COOLDOWN=5
- D5: OFF (PARAM_COR_WEIGHT=0)

**warehouse = 465 (+8.4% vs baseline 429)**

Sweep:
- MAX=3: 444, MAX=6: 426, MAX=9: 441 → MAX=3 最適
- GOAL_BLK+MUTUAL: 444, GOAL_BLK only: 465 → MUTUAL 除去で +21
- MUTUAL は guide path recompute budget を浪費していた

---

## A+B 確定版: Entry Bias + Selective Retreat + PRI_ONLY (2026-03-26)

**構成**:
- Layer A: entry_bias=1 (check_entering ベース, warehouse/sortation のみ)
- Layer B: selective retreat (stuck 5+ cycles → nearest intersection)
- PRI_ONLY: goal-arrived priority -5

**リモート再現性 (3 runs, quick 1000t)**:
| Run | random | warehouse |
|-----|--------|-----------|
| 1   | 90     | 447       |
| 2   | 91     | 463       |
| 3   | 93     | 462       |
| mean| 91.3   | **457.3** |
| std | 1.5    | 9.0       |

**Baseline 比較**: warehouse 429 → 457 (**+6.5%**)

**Regression check (全マップ, 2000t)**:
| Map | Tasks | Errors | entry_bias |
|-----|-------|--------|-----------|
| random | 118 | 0 | 0 |
| warehouse | 589 | 0 | 1 |
| paris | 97 | 0 | 0 |
| brc202d | 89 | 0 | 0 |

**Stuck cause classification**:
- goal_sit = 0% 全マップ (EVACUATE で完全解消)
- idle = 0% 全マップ
- warehouse: corridor=65%, intersection=34%
- random/paris/brc202d: intersection=97-100%

**残課題**:
- warehouse max_streak: 325-387
- brc202d max_streak: 879 (別問題、Layer C の justification には使わない)

---

## Stuck Cell Flow Penalty (STUCK_AVOID) — 悪化 (2026-03-26)

**変更**: stuck agent のいる cell に A* vertex cost penalty を追加。
bypass_routing_test で 55% congestion reduction を確認した手法。

**ローカル実マップテスト結果** (100 agents, 80 ticks, 5 seeds):
- NONE: stuck=6478
- GOAL_EVAC: stuck=6338 (+2%)
- STUCK_AVOID: stuck=6683 (**-3% 悪化**)
- BOTH: stuck=6679 (**-3% 悪化**)

**原因**: penalty が PIBT の heuristic を歪め、agent が迂回路を取ろうとして
余計に stuck に。A* 迂回路テストでは bypass が機能したが、PIBT の
リアルタイム resolution では penalty による heuristic 歪みが有害。

**教訓**: A* ベースの bypass routing と PIBT ベースの resolution は
異なるメカニズム。A* テストで効果があっても PIBT で効くとは限らない。

---

## Chain Stuck 介入実験 — priority manipulation は効果なし (2026-03-26)

**テスト** (chain_stuck_intervention_test.cpp):
corridor 内 chain stuck (NOT goal-sitting) に対する 3 介入:
1. STUCK_BOOST: stuck 10+ ticks → priority +10 → 効果なし
2. STUCK_AVOID: stuck cell に flow penalty → 効果なし
3. GOAL_EVAC: goal priority -5 → chain stuck には効果なし

**原因**: 1D corridor では退避スペースがない。priority を変えても
corridor の先に別 agent がいる限り、動けない。

**結論**: corridor chain stuck は PIBT の priority manipulation では解消不能。
FW guide path レベルで corridor への進入を事前に防ぐか、
multi-action operation (回転+退避) が必要。

---

## Stuck Agent 再現・検証テスト (2026-03-26)

**再現テスト** (stuck_cause_verification_test.cpp):
5つの検証を実施。ハーネスは warehouse_small.map の構造を模した小規模グリッド。

**検証結果**:
1. hindrance はこの再現ケース群で発火する (fires=5) が、候補順序を変えず (reorders=0)、改善を確認できなかった。
2. 同じ stuck は TPG を外したハーネスでも再現し、PIBT の占有制約だけで説明できた。
3. したがって、このケースでは TPG 主因説は弱まり、PIBT 側の blocker 滞留が主要仮説である。
4. 5 seeds 全てで hindrance と standard は同一結果。

**候補順序が変わらない理由**:
最良候補 (h 最小) が TPG_BLOCK で先に reject されるため、hindrance が順序を変えても
実際に選ばれる候補 (次善の WAIT) は同じ。hindrance が効くには、
blocker 自身の行動を変える必要がある (退避、goal penalty 等)。

**未確定の仮説** (介入実験が必要):
- blocker を一時退避させれば stuck が解けるか？
- goal 滞留に penalty を入れれば blocker が動くか？
- priority を変えれば結果が変わるか？
- 実システム全体で TPG が無関係とまでは言えない。

---

## Congestion Diagnostic 結果 (2026-03-26)

**FW iteration bottleneck 発見**:
- random: avg 919K iterations/call
- warehouse: avg **154K** iterations/call (**6倍少ない**)
- 原因: custom_astar の `corridor_already_on_path` が O(path_length) per expansion
  + Phase 2 の `record_traj_entries` が FW ループ内で hash lookup を大量実行

**渋滞の位置分析**:
- 渋滞の 70% は **交差点 (deg3+4)** で発生。corridor 内部は 31% のみ。
- 73/200 agents (36.5%) が 100+ tick 連続停止。max_streak = 700 ticks。
- Top blocker: 1 agent が最大 7 agents をブロック (TPG cascade)。

**修正方針**:
1. Phase 2 FW overhead を除去 → FW iterations 回復
2. corridor_already_on_path を O(1) bitmask に最適化
3. これで warehouse FW iterations を 154K → 900K+ に回復させる

---

## PIBT num_steps=4 (warehouse) — 壊滅的悪化 (2026-03-26)

**変更**: warehouse で num_steps を min_plan_steps(=2) → 4 に増加。
理論: PIBT steps 増 → local collision resolution 改善。

**結果**: warehouse_small: 443→**346** (-21.9%), random: 87→**66** (-24.1%)
STOP_TPG: 44%→**58.5%** (+14.5pp)

**原因**: num_steps 増加は PIBT に余分な step を計画させるが、
warehouse の corridor では「先の step を計画する」ことが有害。
corridor 内で agent が先読みすると、他の agent の動きと衝突し、
PIBT が wait を選択 → STOP_TPG 悪化。
min_plan_steps=2 はこの環境のスイートスポット。

**Priority boost** (corridor +5, near-goal +3) も同時に試したが、
priority reordering が PIBT の conflict resolution chain を破壊。

**教訓**: PIBT の num_steps と priority は非常に敏感。
増やすことが必ずしも改善にならない。warehouse では min_plan_steps=2 が最適。

---

## Phase 2: Corridor Entry Balance Penalty (2026-03-26)

**変更**: custom_astar に corridor entry balance penalty を追加。
CorridorRegistry の entry_direction (side A/B) を使い、
crowded side から入る agent にペナルティを付与。
OGGO (AAAI 2025) の「corridor 入口の方向分散」に基づく。

**パラメータ**: ws_balance=0.3, balance_thresh=2, ws_edge=0.3 (V6), ws=0.2

**Direct Docker Run 結果** (1000 ticks, warehouse_small):
| Metric | Baseline | Phase 2 | Delta |
|--------|----------|---------|-------|
| Tasks | 443 | **444** | +0.2% |
| GO_FW | 35.5% | **37.8%** | +2.3pp |
| STOP_TPG | 44.1% | **41.5%** | **-2.6pp** |

→ STOP_TPG が 2.6pp 改善、GO_FW が 2.3pp 改善。タスク数は微増。
→ ただし `make quick` のバッチ実行では Docker ノイズが大きく (±5 tasks)、
  正確な A/B 比較にはリモート実行が必要。

**注意**: ローカル Docker (ARM, 低スペック) は ±1.2% のノイズがある。
リモート (ssh.almightty.org) で確認すること。

---

## Phase 1: Hot-Path Priority FW — 悪化 (2026-03-26)

**変更**: custom_frank_wolfe の sorting を deviation-only → hot_edge_count/congestion_contribution 優先に変更。
TFO (AAAI 2024) inspired: congested edge を通る agent を優先的に replan。

**結果**: warehouse_small 1000t: 443→**424** (-4.3%)。悪化。
STOP_TPG: 44.1%→44.2% (改善なし)。

**原因**: deviation の高い agent (guide path からずれた) の replanning を後回しにしたことで、
path 品質が全体的に低下。TFO の hot-path priority は offline LNS 向けであり、
リアルタイム FW の 1-pass round-robin ordering には逆効果。
deviation priority はリアルタイムでは「ずれた agent を即座に修正」の意味があり、
これを congestion priority で置き換えるとずれた agent が放置される。

**教訓**: FW ordering の変更は慎重に。deviation は「再計画の緊急度」を表しており、
congestion は「再計画の効果の大きさ」を表す。リアルタイムでは緊急度が優先。
Hot-path priority が有効なのは offline/multi-round optimization のみ。

---

## warehouse_large_5000 Segfault @ tick ~4090 (2026-03-25)

**Symptom**: `Segmentation fault (core dumped)` at timestep ~4090 on warehouse_large_5000 (5000 ticks).

**Environment**: remote (ssh.almightty.org), Docker build, RELEASE mode.

**Observation**:
- `flow_budget=0ms` at crash time — PIBT_RUNTIME_PER_100_AGENTS=10 * 5000/100 = 500ms consumes entire time budget.
- Occurs with and without Phase A WarehouseOpt changes (existing issue).
- warehouse_small (200 agents) runs fine for 5000 ticks.
- warehouse_large 100 ticks completes without issue (4s wall time).
- Likely cause: memory pressure or out-of-bounds access in default_planner with 5000 agents at high tick count. Possibly machine spec limitation.

**Status**: Not blocking. Phase B-F validated on warehouse_small. Revisit if machine or memory is upgraded.

---

## Phase D 初期パラメータが不足 (2026-03-25)

**実験**: ALPHA=2.0, BETA=1.0, DELTA=1.0, W_ROTATION=1.0, capacity=passable/4

**結果**: warehouse_small 1000t: 420→426 (+1.4%), 5000t: 748→(pending)
PlanViz確認: shelf zone中央にagent密集、narrow passageで渋滞改善なし

**原因**: congestion penalty (ALPHA*excess ≈ 6) << distance差 (10-15)。
zone capacity = passable/4 が甘く、多くのzoneでexcess=0 → penalty未発火。

**対策1**: ALPHA=8.0, BETA=3.0, DELTA=2.0, capacity=passable/8 に変更。
→ **悪化** (420→385, -8.3%)。ACCESS zone (446 cells) で excess=23 → penalty=184 過剰。
agentが近くのタスクを回避して遠方に行ってしまう。

**対策2 (v3.2)**: sqrt(excess), ALPHA=5.0, capacity=passable/6。未テスト（v3.3に置換）。

**対策3 (v3.3)**: ratio方式 + pickup_zoneのみ + soft_cap + clamp。
- ALPHA=7, MAX_CONG_PEN=12, ZONE_CAP_DIV=6, SOFT_CAP_MULT=1.2
- congestion + rotation + S/D: 420→409 (-2.6%) — **rotation が悪化原因**
- congestion only (rotation/S/D/narrow全OFF): 420→420 (±0%) — regression なし
- ローカルsim (warehouse_assignment_sim.cpp): penalty nonzero は10%のみ、flip 6/20の5/6がrotation起因
- rotation_analysis_test.cpp: rotation overhead = 12.8% of total ticks
- rotation-aware scheduler: neutral (-0.1%), S/D: +7.9% worse (local sim)
- ベンチ: rotation+congestion (S/D OFF) = 429 (+2.1%), cong only = 420 (±0%)
- **rotation は弱tie-breakとして有効、supply_demand は凍結すべき**

---

## Phase D ALPHA=2.0 (conservative) 5000t結果 (2026-03-25)

**結果**: 748→737 (-1.5%)。微悪化。ペナルティが弱すぎて効果なし、かつ
微小なノイズが割り当て品質を下げた可能性。

---

## Phase D v4: Bottleneck-aware assignment (2026-03-25)

**設計変更** (レビュー反映):
- Main lever: gate_pressure_cost (segment load on zone proxy path)
- Tie-break: rotation (W_ROT=0.3), zone congestion (ALPHA=2, MAX=4)
- Frozen: supply_demand (evidence: always degrades)
- New: segment_committed tracking in ObservedCongestion

**パラメータ**: BETA=3.0, SEG_CAP_BASE=1.0, MAX_GATE_PEN=8.0

**ローカルテスト結果**:
- warehouse_small 146 segments, avg size 2.1
- Random placement: 1.6% nonzero gate pressure → zone_path_segments は有効
- Realistic placement (60% endpoint): committed flow で segment 蓄積、hot segments 出現
- committed weight=1.0 で gate flip 発生開始

**ベンチ結果**:
- v4 gate (committed=0.5): **427 tasks** (+1.7%) — positive, rot+cong=429にほぼ匹敵
- v4 gate (committed=1.0): **415 tasks** (-1.2%) — 過剰、committed weight強すぎ
- → **committed=0.5 を採用**

---

## Phase 5: Reallocation Enhancement (2026-03-25)

**re-steal chain + cooldown (full版)**: 417 tasks (-0.7%) — **cooldown が swap を阻害、悪化**
→ revert

**re-steal chain のみ (cooldown なし)**: 425 tasks (+1.2%) — 微改善
→ 採用。ローカルユニットテスト 20/20 通過 (swap, steal, opened protection, consistency)

**教訓**: hysteresis cooldown は warehouse_small の短い cycle では有害。
swap の自由度を制限すると、良い再割当が阻止される。

---

## Regression Check 全マップ (2026-03-25)

| Map | Baseline | v4+Phase5 | Delta |
|-----|----------|-----------|-------|
| random_32_32 | 224 | 226 | +0.9% |
| paris_1_256 | 288 | 291 | +1.0% |
| warehouse_small | 420 | 425 | +1.2% |
| brc202d | 519 | 520 | +0.2% |

→ **全マップ regression なし。acceptance criteria クリア。**

---

## Corridor Congestion 根本原因分析 (2026-03-25)

**H1 確認**: A* flow cost は同方向キューイングを完全に無視 (op_flow=0)。対向のみ検出 (3.75x差)。
**H2 確認**: corridor head-on で永久 deadlock (48/50 steps deadlock、ゴール未達)。
**H3 確認**: corridor cells = 22.7%, paths through corridors = 61%, 86.4% が shelf area。
**H5 確認**: MCP は方向無関係で STOP (同方向でもブロック)。

**最深刻**: H2 — corridor deg-2 で head-on → bypass 不可 → 永久 deadlock。
**修正可能**: Executor MCP (src/Executor.cpp) と MAPFPlanner post-plan (src/MAPFPlanner.cpp)。

---

## Corridor Mouth Gating v1 — 壊滅的悪化 (2026-03-25)

**実装**: CorridorRegistry + Executor MCP で opposite-direction entry を STOP。
**結果**: warehouse_small 1000t: 420→**117** (-72%)。壊滅的悪化。

**原因**: MCP の追加 STOP が TPG dependency chain と干渉。
- Planner は agent が移動する前提で TPG にエントリを追加
- corridor protocol の STOP で agent が停止 → TPG 上の後続 agent も全停止
- cascading block → 全体が凍結

**教訓**: **TPG と predicted_states は結合システム** (TESTED.md 冒頭の教訓と同一)。
Executor で追加 STOP を出すと、TPG の想定と乖離し、後続の全 agent がブロックされる。
MCP での corridor 制御は **TPG を考慮しない限り安全に実装できない**。

**安全にできること**: TPG エントリの順序を尊重した上での制御のみ。
**できないこと**: TPG 想定と矛盾する追加 STOP の発行。

---

## Plan Truncation (FW→W) の限界 (2026-03-25)

**仮説**: 新 plan を全て W にすれば agent は即座に idle になる
**検証結果**: **仮説は偽** (staged_persistence_test 10/10 pass)

**原因**: process_new_plan は staged_actions に push_back する。
古い staged は残ったまま。新 plan を W にしても古い FW が実行される。
TPG entries も old plan のものが残る。

**severity**: 新 plan 到着時に old staged が 1-2 個残る確率 ~100%。
plan truncation 単体の有効性 ≈ 0%。

**安全な選択肢**:
- staged[i].clear() in process_new_plan: 古い FW を除去可能だが、
  mid-transition counter 状態との整合が未検証
- TPG entries の除去: ordering 破壊リスクが高く危険

**系の不変条件 (proven)**:
- staged_actions は APPEND only (process_new_plan:64)
- TPG は APPEND only、初期化は timestep 0 のみ (process_new_plan:30-36)
- predicted_states は前回の末尾から継続 (process_new_plan:29)
- MCP STOP は staged FW を温存する (Simulator.cpp:96-123)
- W は staged に入らない (process_new_plan:64)
- GO + empty staged = W (Simulator.cpp:66-68)

---

## Corridor Head-On v5: staged.clear() + plan truncation — 悪化 (2026-03-25)

**実装**: process_new_plan 内で head-on 検出 → staged.clear() + plan 全W
**結果**: warehouse_small 1000t: 420→**266** (-37%)

**原因**: **predicted_states の不一致**。
- staged.clear() で agent を止めても predicted_states は前回の predicted 位置のまま
- 次の process_new_plan で `curr_states = predicted_states` とすると、
  実際位置 (100) と predicted 位置 (102) がずれる
- planner は predicted=102 の前提で plan を生成するが、agent は 100 にいる
- plan の FW が壁に向かう → "requested motion is invalid" エラー大量発生

**教訓**: staged.clear() だけでは不十分。**predicted_states も同時にリセット**しないと
次 cycle の plan が壊れる。しかし predicted_states のリセットは TPG との整合を壊す
(TESTED.md 冒頭の教訓と同一)。

**結合システムの不変条件 (追加)**:
- predicted_states は staged_actions/TPG と一体
- staged だけ clear しても predicted_states が残る → 次 cycle で座標不一致
- predicted_states をリセットすると TPG が壊れる
- 3つ (staged + predicted_states + TPG) を同時に整合的に修正する必要がある

---

## Head-On 実測: corridor head-on はほぼ発生していない (2026-03-25)

**計測方法**: process_new_plan 内で t=0 の corridor entry を read-only で集計。
plan/staged/TPG/predicted_states は一切変更なし。

**結果** (warehouse_small 200 agents, 500 planning cycles):
```
opposite_t0 = 3        ← t=0 で対向 corridor entry はたった 3 回
opp_staged_empty = 0   ← そのうち staged 空 = ゼロ (rewrite 対象なし)
same_dir = 1156        ← 同方向 entry は頻繁
body_occupied = 2429   ← corridor body にいる agent は多い
```

**結論**: corridor head-on は主因ではない。
- 500 cycles で 3 回 = 0.6% の発生率
- Frank-Wolfe + PIBT が head-on をほぼ回避している
- toy model の「永久 deadlock」は本番では再現しない
- **corridor 対策の改善余地は極めて小さい → 凍結**

**教訓**: toy model で確認した仮説は本番で必ず計測して検証すべき。
corridor_congestion_test の H2 は simplified simulation であり、
本番の planner/executor の再計画能力を過小評価していた。

---

## Plan Horizon 3 Steps — 悪化 (2026-03-25)

**変更**: min_plan_steps = 2 → 3 (MAPFPlanner.cpp)
**結果**: 420→**376** (-10.5%)

**原因**: PIBT が 3 step 計画すると total PIBT 時間 = 60ms (40ms増)。
flow_budget が 955ms → 935ms に減少。さらに 3-step の rollout は
実際の execution と乖離しやすく、計画品質が低下。

**教訓**: plan horizon の増加は単純には効かない。
PIBT per-step cost × num_steps が flow budget を圧迫する。
2 steps がこの implementation のスイートスポットの可能性。

---

## PIBT_RUNTIME=1 + Tolerance=2/3 — 全マップ改善 (2026-03-26)

**変更**: const.h PIBT_RUNTIME: 10→1, TOLERANCE: 5→2/3
**原理**: PIBT は完了まで走る (soft limit)。RUNTIME 削減 → Frank-Wolfe に +38ms。

| Map | Baseline | RT=1 | Delta |
|-----|----------|------|-------|
| random_32_32 | 224 | 229 | +2.2% |
| paris_1_256 | 288 | 292 | +1.4% |
| warehouse_small | 420 | 430 | **+2.4%** |
| brc202d | 519 | 524 | +1.0% |

→ **全4マップで改善。regression なし。PIBT_RUNTIME=1 を採用。**

---

## ⚠️ Baseline Suite 注意 (2026-03-26)

**TESTED.md の数値は測定 suite が混在している。比較時は必ず suite を確認すること。**

| Suite | Ticks | Maps | 用途 |
|-------|-------|------|------|
| smoke | 500 | random のみ | 動作確認 |
| quick | 1000 | random, warehouse | 迅速な A/B 比較 |
| medium | 1000 | random, warehouse, paris, brc202d | 4マップ比較 |
| full | 5000 | 全6マップ | 本番評価 |

### Quick Baseline (1000 ticks, 2026-03-26)

DefaultPlanner (USE_CUSTOM_PLANNER=false, PIBT_RUNTIME=1, TOLERANCE=2/3):

| Map | Tasks | GO_FW | GO_ROT | STOP_IDLE | STOP_TPG |
|-----|-------|-------|--------|-----------|----------|
| random_32_32 | **87** | 36.9% | 17.3% | 4.4% | 41.4% |
| warehouse_small | **419** | 35.8% | 12.3% | 7.0% | 44.9% |

### Quick CustomPlanner ws=0.2 gated (1000 ticks, 2026-03-26)

CustomPlanner (ws=0.2 warehouse/sortation only, ws=0 others):

| Map | Tasks | GO_FW | GO_ROT | STOP_IDLE | STOP_TPG | vs Baseline |
|-----|-------|-------|--------|-----------|----------|-------------|
| random_32_32 | **94** | 38.7% | 18.3% | 5.1% | 37.9% | **+8.0%** |
| warehouse_small | **433** | 35.5% | 12.0% | 7.0% | 45.6% | **+3.3%** |

→ 両マップで改善。regression なし。

### Quick CustomPlanner ws=0.2 + direction tracking (1000 ticks, 2026-03-26)

CustomPlanner (ws=0.2 fixed from 0.5) + direction flow tracking (DIR_WEIGHT=0):

| Map | Tasks | GO_FW | GO_ROT | STOP_IDLE | STOP_TPG | vs Baseline |
|-----|-------|-------|--------|-----------|----------|-------------|
| random_32_32 | **87** | - | - | - | - | **±0%** |
| warehouse_small | **443** | 35.3% | 12.2% | 8.4% | 44.1% | **+5.7%** |

→ ws=0.5→0.2 修正が効いた。warehouse +5.7% (443 vs 419)。
→ DIR_WEIGHT=0.5 は悪化 (-1.2%)、DIR_WEIGHT=0 が正解。
→ direction flow tracking は計測用として保持。コスト関数には使わない。

**教訓**: ws=0.5 はユニットテストで penalty/distance > 20% と判明していた。
ws=0.2 への修正だけで +5.7% 改善。過去の ws=0.2 benchmark (94/433) との差は
おそらくタイミングノイズか他のパラメータ差。

### Full Baseline (5000 ticks) — TESTED.md 上位記載の値

| Map | Tasks |
|-----|-------|
| random_32_32 | 229 (PIBT_RUNTIME=1) |
| warehouse_small | 430 (PIBT_RUNTIME=1) |
| paris_1_256 | 292 |
| brc202d | 524 |

---

## Agent Utilization Metrics (2026-03-25)

**計測結果** (warehouse_small 200 agents, 1000 ticks):
```
GO_FW:      35.7%  (前進)
GO_ROT:     12.0%  (回転)
STOP_IDLE:   6.7%  (staged空 = プラン待ち)
STOP_TPG:   45.6%  (TPGブロック = 前方agent待ち)
```

**45.6% TPG STOP が最大のボトルネック。**
→ planner が生成する plan の品質 (衝突の多さ) が主因。
→ Frank-Wolfe の guide path が同方向のcorridor集中を作っている。
→ corridor head-on (0.6%) ではなく same-direction queueing が問題。

---
