# Corridor Traffic Control Implementation Plan (Revised)

## Date: 2026-03-26
## Status: Revised after review — soft bias vs hard invariant を明確に区別

## Problem Statement

STOP_TPG 45% の根本原因は corridor/intersection の入場管理がないこと。
max_streak 500+ tick は、PIBT が局所最適を選んで全体として詰まる結果。

## Key Design Distinction: Soft Bias vs Hard Invariant

| 種類 | 定義 | 実装箇所 | 保証レベル |
|------|------|----------|-----------|
| **Soft bias** | A* cost function で特定方向を嫌がらせる | custom_astar flow cost | 確率的。強い flow でも violation する |
| **Hard invariant** | 物理的に violation を許さない制約 | Executor process_new_plan() plan-to-staging 境界 | 完全。violation = assertion failure |

**Hard invariant の安全な enforce 境界**:
- `Executor::process_new_plan()` の plan → staged_actions 変換時点
- generic な staged_actions 操作 (clear/modify) は TPG 不整合を起こす (TESTED.md 実証済み)
- 安全なのは「plan を staging に積む前に plan 自体を修正する」か「MCP で GO/STOP を判断する」
- staged_actions の mid-flight 操作は hard invariant の scope 外

**重要**: flow[cell].d[direction] は **guide path 上の edge count** であり、
実際の occupancy (curr_states, staged_actions, tpg) とは異なる。
flow > 0 ≠ 「今そこに agent がいる」。flow は **計画層の統計値**。

実際の occupancy は:
- `env->curr_states[i].location` — 現在位置
- `env->staged_actions[i]` — 予約済み行動
- `tpg[cell]` — cell の TPG queue

## Revised Layer Architecture

### Layer A: Corridor Entry Bias (Soft, Planner側)

**名称変更**: ~~Admission Control~~ → **Entry Bias**

**これは何か**: A* の flow cost で corridor 進入コストを上げ、
FW guide path が対向流のある corridor を**できるだけ避ける**ようにする。
**これは何でないか**: 進入を物理的に阻止する hard gate ではない。

**Mechanism**:
- `custom_astar` で corridor **entry edge のみ** に追加ペナルティ
- entry edge の判定: `CorridorRegistry::check_entering(curr, next)` を使用 (O(1))
  これは corridor 内部の移動には fire しない。src/CorridorRegistry.cpp:57
  `cell_to_corridor[next] >= 0` だけでは corridor 内部移動にも当たり、
  long corridor 全体を過剰に重くする。check_entering() は entry 時のみ検出。
- 対向 flow の確認: `O = flow[next].d[(d+2)%4] > 0`
- ペナルティ: `ENTRY_BIAS * corridor_length`
- これは guide path の統計的分散を促すが、invariant ではない

**Note**: Layer A は check_entering() ベースなので corridor bitmask (64本制限)
に依存しない。warehouse_large (1500+ corridors) でも動作する。
bitmask は既存の corridor_already_on_path 判定のみに使用。

**限界**:
- flow は guide path の統計値。実際の corridor 内 agent を正確に反映しない
- PIBT は guide path に従うが、衝突時は wait を選ぶ → flow と行動が乖離
- 「対向がもう corridor 内で waiting」「staged でこれから入る」は検出不可

**Unit test**: flow ベースで経路が分散するかを測定。
invariant テスト(hard gate)はこのLayerでは書けない。

### Layer B: Selective Retreat (Soft, Planner側)

**現状**: 実装済み。remote +1.4% (449 vs 443)。

**コスト見積もり修正**:
- O(stuck_count * BFS) は retreat target 決定のみ
- `require_guide_path = true` を立てると:
  1. 初回 guide path 計算 (custom_astar): ~0.1ms/agent
  2. その後 custom_frank_wolfe() が全 agent を対象に FW 実行 (~990ms)
  3. retreat agent は FW の iteration 対象にもなる
- つまりこれは「安い watchdog」ではなく「局所的だが replan を伴う介入」
- FW 予算 ~990ms の中で retreat agent の guide path 再計算が消費する時間は、
  全体の初期化フェーズ（guide path 計算）の一部として発生

### Layer C: Corridor Reservation (Hard, 未実装)

**これが本来の admission control**。

**必要な接続点**:
1. `Executor::process_new_plan()` — plan が staged_actions と tpg に積まれるタイミング
2. `staged_actions[i]` — 既に staged された FW を止められるか？
   → TESTED.md の教訓: staged_actions の clear/modify は TPG 不整合を起こす
3. `tpg[cell]` — cell の TPG queue

**設計上の問題**:
- custom_search.cpp の reservation だけでは staged 済み FW を止められない
- Executor.cpp の MCP で gate するなら、TPG との整合が必要
- TESTED.md で「TPG エントリの操作は cascading blocks を起こす」と実証済み

**Reservation lifecycle (未定義 → 定義案)**:
1. **取得条件**: agent が corridor entry edge を plan に含む時点で reservation request
   - plan 時点の reservation (soft) vs execution 時点の ownership (hard) のずれ:
     plan は ~10 tick 先を予測するが、execution は 1 tick ずつ。
     plan 時の reservation が execution で honored される保証がない。
   - 案: reservation は plan 時に取得するが、execution で corridor body に入った
     時点で ownership に昇格。plan-only reservation は N tick で expire。
2. **保持中の優先**: corridor 内 agent は highest priority (退出を最優先)
3. **解放条件**: corridor body 内の same-direction agent count == 0
   - 「body empty」判定は curr_states scan で O(corridor_length)
   - plan 層では flow count で近似可能だが、execution との gap あり
4. **方向切替**: 解放後、待機 queue の aging 順で次方向を決定

**Fairness policy (必須)**:
- aging: corridor 入口で待っている agent の待ち tick を tracking
- max_hold_time: N tick (= corridor_length * 3) で片方向を強制解放
- quota: 一方向に連続で通過できる agent 数 <= corridor_length
- starvation test: 同じ agent が 100+ tick 連続 wait しない assertion

**結論**: Layer C は Executor::process_new_plan() の plan-to-staging 境界で
enforce する必要がある。generic staged_actions 操作ではなく、
plan 自体を modification する形で reservation を反映する。
TESTED.md の「TPG + predicted_states は結合システム」の教訓に従い、
staged_actions/TPG の mid-flight 操作は行わない。
安全な実装パスが見えるまでは設計フェーズに留める。

### Layer D: Guide Path Quality Improvement (Soft, Planner側)

**名称変更**: ~~Intersection No-Stop Rule~~ → **Guide Path Quality**

**これは何か**: custom_astar で intersection vertex の vertex flow cost を
上げ、FW guide path が intersection を**長時間占有しない**経路を生成。

**これは何でないか**: 「交差点で wait しない」invariant ではない。
PIBT が wait を選ぶかは get_gp_h() の値で決まり、A* vertex cost は
guide path の形を変えるだけ。PIBT の tick-level 判断は制御できない。

**Unit test**: guide path が intersection を避ける経路を選ぶか測定。
「wait しない」テストは hook がないため書けない。

## 実装優先順位 (修正後)

1. **Layer A (Entry Bias)** — soft bias だが low risk。
   flow cost 変更のみ。invariant ではないが、statistical improvement は期待できる。
   ユニットテスト → 実装 → リモートベンチマーク。

2. **Layer B (Selective Retreat)** — 既に実装 +1.4%。
   コスト見積もりを修正して commit。

3. **Layer D (Guide Path Quality)** — Layer A の結果を見て判断。

4. **Layer C (Hard Reservation)** — 設計フェーズのみ。
   Executor TPG との接続を設計してからユニットテスト。

## Not In Scope

- pibt.cpp の変更 (unmodifiable)
- Executor MCP の変更 (Layer C が設計完了するまで)
- TPG エントリの直接操作 (TESTED.md で危険と実証済み)

## Files

| Layer | File | Change |
|-------|------|--------|
| A | custom_planner/custom_search.cpp | corridor entry edge penalty |
| B | custom_planner/custom_planner.cpp | selective retreat (done) |
| C | (設計のみ) | Executor.cpp + CorridorRegistry |
| D | custom_planner/custom_search.cpp | intersection vertex cost |

## Success Criteria (修正)

- Layer A+B: max_streak < 300 (current 441), warehouse > 450
- Layer C (if implemented): max_streak < 100, invariant テスト通過
- 全 layer: random/paris/brc202d に regression なし
- Fairness: 同じ agent が 100+ tick 連続 wait しない (Layer C に必要)
