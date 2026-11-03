# ATLAS LANE-AWARE ROUTE PLAN — route に lane コストを内在化して「凍結せず・階段しない」route-ranking を作る

Date: 2026-07-15
Status: IMPLEMENTED — unit GREEN (67/67). Adversarially verified before coding (V4/V6 REFUTED →
        both fixed). Remote measurement (Phase 6) pending. Commit pending (4 wiring files share
        the concurrent P8 session's uncommitted work; that session is committing live).
Branch: feat/planner-rewrite-s0a

## IMPLEMENTATION STATUS (2026-07-15)
- EDIT A (atlas/joint/route_guide.h): weighted d2p mirrors goal_distance.h (Dial, kSettled,
  settle-on-pop, settled-only query). Unit branch UNCHANGED (byte-identical). 6 new tests GREEN.
- EDIT B (atlas/route/oriented_astar.h + schedule/greedy_scheduler.{h,cpp}): RoutePrice.lanes/
  lane_penalty, forward-edge lane term (penalty*d, separate addend), stats.lane_charged;
  has_lane triggers cache-skip (V4 fix, no flavor-mixing). 4 new tests GREEN.
- EDIT C wiring: kRouteLanesGateEnv (knobs.h), RuntimeParams.route_lanes, route_lanes_effective_
  gate (controller ctor), route_price_for attaches lanes on ALL return paths, the line-852
  escalation seed now lane-aware (critic #2), banner atlas_route_lanes=/route_lanes_eff=.
- ADVERSARIAL VERIFY (9-agent workflow, before coding): V2/V3 CONFIRMED; V4 (cache flavor-mix)
  and V6 (weighted query returned tentatives) REFUTED → both fixed as above; critic flagged the
  charge-level engagement counter (mandatory) and the lane-blind 852 seed — both addressed.
- NON-REGRESSION: full unit suite ALL GREEN (67). integration telemetry_ownership FAILS, but it
  fails IDENTICALLY at clean HEAD (cc7263d) — a PRE-EXISTING bug from the concurrent session's
  own commit ddbd36b ([ATLAS:CONTEND] emitted with no owner= token, unmigrated by N2). Confirmed
  via a clean-HEAD worktree; independent of this change. Do NOT fix it here (their telemetry work).
- PHASE 6 (fulfill, same src 8b6d360, gaonly vs garl) = **KILL AS FIRST IMPLEMENTED**: tasks
  523 -> 247 (halved). Cause CONFIRMED by counters: fb_budget = 2,749,663 (49% of all rankings),
  fb_no_route = 0 -> the WEIGHTED-DIAL d2p was far more expensive than the unit BFS and exhausted
  the shared per-window budget, so half the fleet fell back to the Manhattan bound (the orz trap
  the RouteGuide exists to avoid). rot_shape DID fall -37% (25,847 -> 16,405) and route_lanes_eff=1,
  so the LANE LOGIC engaged and worked -- the throughput result was confounded by the budget blowup,
  not by the lane hypothesis. Root cause: the Dial made path-cell seeds TENTATIVE, so an on-route
  robot (the common case that must be a free hash lookup) paid to settle the whole field. The unit
  tests (budget 100000) could not see it; the real remote budget did.
- FIX (daedf4a): REMOVE the Dial/kSettled/wdist entirely. Lane-weight only the seed `togo` (suffix
  sum of edge_w) and the step accumulation, on the ORIGINAL cheap deque BFS answered at DISCOVERY.
  On-route is a hash lookup again; nothing settles the whole field. edge_w == 1 without lanes keeps
  it byte-identical; the six unit tests are unchanged and pass. HEAD compiles clean (head_builds).
- PHASE 6b/6c (fixed binary daedf4a, fulfill, same-binary 3-way) = **MECHANISM VALIDATED, HYPOTHESIS
  REFUTED**:
    arm             tasks  productive  no_route  moved      rot_shape
    phasebase_fix    3132     0.456     0.000    2,189,846  130,750   <- field descent (shipped)
    gaonly_fix        511     0.118     0.389      510,398   24,921   <- guide_all, FROZEN
    garl_fix         2843     0.419     0.000    2,101,818  135,997   <- guide_all + route_lanes
  * route_lanes UNFROZE guide_all completely: 511 -> 2843 (5.6x), held_no_better_cell 1,067,978 -> 0,
    fb_budget 49% -> 0, no_route 0.39 -> 0. The guide_all_kill VERDICT's proposed fix is CONFIRMED.
  * BUT un-frozen route-following (2843) is -9.2% BELOW field descent (3132). The rotation VERDICT's
    prediction ("route-ranking has never beaten field descent even un-frozen") is now CONFIRMED
    same-binary. rot_shape/move: garl 0.0647 vs phasebase 0.0597 -- route-following rotates slightly
    MORE, refuting the rotation hypothesis.
- SHIP DECISION: KEEP the code (all committed: aa5577c, a82926e, 8b6d360, daedf4a), DEFAULT-OFF.
  With guide_all off (the shipped fulfill config) the route_guide is not consulted and
  route_lanes_effective_ is false, so the default path is byte-identical -- zero regression. Do NOT
  turn route_lanes ON for fulfill (field descent wins). It is a VALIDATED prerequisite for the
  reference-architecture line (trajectory-following + per-window FW repair): route-following is now
  viable/un-frozen; the -9.2% gap is the missing repair loop's to close, not this node's.
- NOTE: `make unit` is currently broken by the concurrent session's untracked tools/lllg_stall_diag.cpp
  (a second main() swept into STANDALONE_OBJ) -- not in HEAD, not this change; individual unit tests
  and the cmake framework build are unaffected.

Owner arm: default-OFF env gate `LORR_ATLAS_ROUTE_LANES`（新設）

この計画は 2 本の独立した証拠列が**同一のコード行**を指した最初のノードである:
`guide_all` 凍結の機序（lane コストの二重課金/不払い）と、rot_shape 分解（場の階段降下が
回転の最大所有者）。どちらも「route が lane を知らないこと」を指弾している。

---

## 1. 根拠ログ（この計画が立つ土台 — 全て取得済みの現物）

| ログ / 出典 | 事実 |
|---|---|
| `atlas/plans/evidence/guide_all_kill/logs/hold_lines.txt:3` (phasebase) | baseline: moved=2,244,767 / held_no_better_cell=**35,094** / held_contended=516,237 / guide_rankings=0 |
| 同 `:7` (gaonly = guide_all) | moved=516,195 / held_no_better_cell=**1,097,726**（支配的シンク）/ held_contended=1,166,493 / no_route=**36.2%** |
| 同 `:11` (gafair_nl = guide_all + lanes 無効) | held_no_better_cell=**0**（予測が正確な値で的中）だが productive 0.376 < baseline 0.451、turning 0.1004→**0.1357** に悪化、held_contended=776,493 |
| `atlas/plans/evidence/rotation_is_a_cause/VERDICT.md` | 回転は fulfill で**唯一の確立された原因**（初窓から flat 2.99x、excess=493,495 robot-ticks=6.6%）。lanes OFF で rot/move 0.221→**0.361 に悪化**＝lanes は部分治療で保持必須 |
| 同 `:196-223` | rot_shape（"a greedily descended field STAIRCASES where an A* line runs straight"）= 回転の最大所有者 **46%**（fulfill 131,440 rollout-steps）。全マップ 46-50% |
| 同 `:154-182` | 参照は毎窓 ~890ms（予算の9割）を frank_wolfe の deviation 順修復に消費。atlas fulfill は util 0.222 / **778ms を毎窓捨てている** |
| `atlas/plans/evidence/fulfill_gap/VERDICT.md` | fulfill ギャップは経路長ではない（FW-moves/task 375.8 vs 357.9）。艦隊は迷っていない、**詰まっている**（ACTIVE_WAIT 38.4% vs 16.5%） |
| `atlas/joint/goal_distance.h:48-63` | 同型バグの修正実績: 「局所コストを大域目的が共有しない」→ フィールドに焼いて 470→71 修復（-85% → +151%） |
| `atlas/joint/pibt.cpp:319-327` | PIBT は `h + turn + lane` でスコア。`turn_cost=0`（既定）なので lane∈{0,2}（`kLanePinPenalty=2`, `controller_runtime.h:306`）。逆走ステップのみ +2 |
| `atlas/joint/route_guide.h:61-67,156-181` | d2p は **unit-cost BFS**（lane-blind）。seed togo も unit 歩数 |
| `atlas/route/oriented_astar.h` | **lane 参照ゼロ**（grep 確認）。ただし `RoutePrice`（snapshot/self/live/lambda、**lambda==0 でバイト同一**）というコスト項注入の既存パターンあり（`oriented_astar.h:135-169`） |
| `atlas/integration/controller_runtime.cpp:144-156` | lanes pin: warehouse-class（alternating PROVED ∧ corridor×5 ≥ free）のみ penalty=2、`goal_distance_.set_lanes(...)` |
| `atlas/integration/controller_runtime.cpp:721-762,848-856` | route は `scheduler_.first_leg_cells(...)` で取得し `route_guide_.set_path(r, cells)` に設置。guide 需要述語は `(guide_everywhere || !exact()) && path_goal(r) != errand_cell` |

**凍結の算術**（この計画の核）: route 上の逆走ステップは lane-blind route だと h が 1 しか
下がらず、PIBT が +2 を課金 → 前進 R+1 vs 待機 R で**待機が勝ち、永久 hold**
（held_no_better_cell）。lane-weighted なら h が 1+penalty=3 下がり、+2 課金後も net −1 で
**前進が勝つ** — フィールドが既に使っている算術（`goal_distance.h:642-653`）の route 側への複製。

## 2. 事前登録する反証可能予測（スコアでなくカウンタで判定）

- **P1（凍結）**: fulfill / `LORR_ATLAS_GUIDE_ALL=on` + `LORR_ATLAS_ROUTE_LANES=on` アームで
  `[ATLAS:HOLD] held_no_better_cell` が 1,097,726 → **baseline オーダー（≤ ~35k）** に落ちる。
  落ちなければ機構理解が誤り＝即 KILL（迂回せず y/n で次計画確認）。
- **P2（階段）**: 同アームで `[ATLAS:PIBT] rot_shape` < 131,440（rollout 単位）、かつ
  rot/move ≤ 0.177（非凍結 guide アーム gafair_nl の既測値。単位規律: rollout-step と
  tick 系は混ぜない・比を取らない）。
- **P3（供給）**: `no_route` ≈ 0 を維持（gaonly の 36% 退行を再現しない。Phase 0 で
  gafair_nl アームの正確な env を特定して踏襲する）。
- **P4（時間切断）**: rot/move の位相別値（0-300 / 1800-3000）が初窓から baseline より低く flat
  （原因テストの再適用。改善が「後から」現れる場合は別機構の混入を疑う）。
- ⚠ **throughput は約束しない**（cause is not a ceiling — 本キャンペーンの規律）。
  P1-P4 全通過後に初めて対検定で効果測定する。gafair_nl は凍結解除だけでは baseline に
  届かないことを既に示している（productive 0.376 < 0.451）— 本アームの上積みは
  「lanes を保持したまま」route-ranking が成立する点にある。

## 3. 変更点（3ファイル + 配線、全て atlas 所有・default OFF）

### 3a. `atlas/joint/route_guide.h` — d2p を lane-weighted Dijkstra 化
- `set_path` の seed `Entry{0, n-1-i}` → togo を **lane-weighted 残余コスト**
  `togo_i = Σ_{j≥i} (1 + lanes->cost(path[j], dir_j, penalty))` に変更。
- `expand_until` の BFS → **penalty>0 のときのみ** Dial（ring = penalty+2、辺コスト
  1..1+penalty）。エッジコストの向き規約はフィールドと同一（off-route セルから path 方向へ
  「出る」コスト — `goal_distance.h:630-634` の backward 規約に合わせる）。
- **penalty==0 / lanes==nullptr のとき旧 BFS 経路を保持**（orz/iron の HEAD 同一性維持。
  `RoutePrice` の lambda==0 バイト同一と同じ規約）。
- コンストラクタ/setter で `const LaneField*` + penalty を受け取る（`goal_distance_.set_lanes`
  と同型。配線元は `controller_runtime.cpp:150-156`）。
- budget / exhausted / kUnknown・kUnreachable の意味論は不変。決定性: 近傍順固定 +
  Dial ring 内 FIFO。

### 3b. `atlas/route/oriented_astar.h` — FORWARD 辺に lane コスト
- `RoutePrice` と同じ様式で lane 項を追加（struct 拡張: `const LaneField* lanes;
  int lane_penalty;`）。FORWARD 辺 (u,o)→(v,o) は方向 o で進むので
  `lanes->cost(u, o, penalty) × d`（d = move ticks。lambda の単位規約
  `oriented_astar.h:154-157`「price unit は d 倍して 1-per-move の参照重みを運ぶ」と同一）。
  CR/CCR はセルを変えないので不課金（参照の flow 規約と同型、`oriented_astar.h:143-146`）。
- **penalty==0 でバイト同一**（既存 lambda==0 と同じ性質。テストで固定する）。
- header-inline 規約を維持（single-TU unit suite が壊れるため。`oriented_astar.h:33-40`）。

### 3c. 配線 — `greedy_scheduler` / `controller_runtime` / `knobs` / banner
- 新 env gate `LORR_ATLAS_ROUTE_LANES`（`atlas/runtime/knobs.h`、既存 `kGuideAllGateEnv`
  (:168) と同型の三状態、**default OFF**）。ON かつ lanes pin 済み（penalty>0）のときだけ実効。
- **スコープ決定（重要・不可分）**: ON のとき scheduler の route cache を通る**全 first_leg
  検索**に lane 項を適用する。理由: priced/unpriced の 2 種の route が同じ cache
  （pose+goal キー）を共有すると「引き裂かれた世界」になる。lane 項は run 中不変なので
  cache key の変更は不要。副作用として scheduler の候補 ETA も lane-priced になるが、
  cache 一貫性のため不可分 — アーム B の効果に含めて計測し、分離が必要なら次ノードで
  subarm 化する。
- banner に `route_lanes=on/off` を印字 + engagement カウンタ `route_lane_searches` /
  `route_lane_cost_paid`（配線しても動かない null アームと区別する。ただし engagement
  assert は必要条件であって十分条件ではない — 9機構全 engage 全 NULL の教訓）。

## 4. 実行手順（TDD、AI運用10原則 第5・6・8原則準拠）

### Phase 0 — 前提確認（読み取り + ローカル実行。着手前に y/n）
1. `git status` / `git diff` clean 確認。
2. HEAD がビルドすること: `atlas/tools/head_builds.sh`（「作業ツリー GREEN ≠ HEAD GREEN」
   事故と、35e54ba 系 gitignore 欠落事故の直後なので必須）。
3. `guide_all_kill` の commands.txt / 評価スクリプトから **gafair_nl アームの正確な env**
   を特定（P3 の供給設定を踏襲するため）。
4. 並行セッション（recover/n2、telemetry ownership 着地待ち）と触るファイルが衝突しない
   ことを確認。**telemetry 系ファイルは触らない**。コミットは必ず明示パス指定
   （`git add -A` 禁止 — 並行セッション巻き込み事故の教訓）。

### Phase 1 — テスト先行（RED）
- `atlas/tests/unit/route_guide_test.cpp` に追加:
  (i) 逆走ステップを含む path で、そのステップに沿って h が 1+penalty 下がる。
  (ii) net −1 算術: h 差 3 に対し局所 +2 を足しても前進が待機に勝つ（凍結シナリオの再現と解消）。
  (iii) penalty=0 で旧挙動と完全一致（回帰固定）。
  (iv) budget / exhausted / kUnknown 意味論不変。
- `atlas/tests/unit/oriented_astar_test.cpp` に追加:
  (v) 等長 2 回廊で順行側を選ぶ（lane 項が PATH を決める — pop 順だけではない）。
  (vi) penalty=0 でバイト同一（lambda=0 テストと同型）。
- `make -C atlas unit` で新テストが**落ちる**ことを確認（RED）。

### Phase 2 — `route_guide.h` 実装（GREEN）
- 3a を実装 → 該当テスト GREEN → 明示パスでコミット。

### Phase 3 — `oriented_astar.h` 実装（GREEN）
- 3b を実装 → 該当テスト GREEN → 明示パスでコミット。

### Phase 4 — 配線 + 計装
- 3c を実装（knob / banner / カウンタ / scheduler・controller_runtime 配線）→
  `make -C atlas unit` + `make test` 全緑 → 明示パスでコミット →
  `atlas/tools/head_builds.sh` で HEAD-green 確認。

### Phase 5 — ローカル検証（走らせて初めて「何をするか」が分かる）
- 小マップ 1 run（OFF アーム）: banner `route_lanes=off`、カウンタ 0、既定挙動不変をログで確認。
- fulfill 短尺 1 run（ON アーム）: banner `route_lanes=on`、`route_lane_searches > 0`、
  `route_lane_cost_paid > 0` をログで確認。

### Phase 6 — リモート計測（make remote-*、判断単位 ≤10-20 分）
- アーム: **A** baseline（shipped、field descent + lanes pin）/
  **B** `LORR_ATLAS_GUIDE_ALL=on LORR_ATLAS_ROUTE_LANES=on`（+ Phase 0 で特定した供給 env）。
- まず fulfill 1 本で **P1-P4 をカウンタ判定**（`[ATLAS:HOLD]` / `[ATLAS:PIBT]` rot 分解 /
  `[ATLAS:M0]` closes=1・residue=0 必須。閉じない台帳の数字は使わない）。
- P1-P4 通過時のみ S=4 paired seeds スクリーン → 有望なら 8-seed 同一バイナリ ABBA。
  **二値ゲートの跨ぎ本数は検定ではない** — 対検定の CI で判定。
- 非退行アーム: ironmini / orz（penalty=0 でコード経路不変のはずだが、**計測で**確認する。
  「はず」は証拠ではない）。
- ship する場合も **fulfill クラスの per-map pin のみ**。global default にしない。

## 5. 判定ゲート（ship 規約）

1. 全 unit + `make test` GREEN、HEAD-green（head_builds.sh）。
2. OFF アーム: 全 6 マップで挙動同一（banner off / カウンタ 0 / 台帳 closes=1）。
3. ON アーム: P1-P4 全通過。
4. 効果: 8-seed ABBA、fulfill 対検定 CI 下限 > 0。他マップ非退行。
5. pin: fulfill（warehouse-class 判定 `controller_runtime.cpp:144-148`）のみ。

## 6. やらないこと（測定済み天井 — 再訴訟禁止）

- turn_cost 再調整（=1 同点 / =2 凍結で軸閉鎖）。
- route 供給の増量（KILL: 供給 2.5 倍でスループット単調減）。
- guide_all を lane-blind のまま再走（KILL 済み: 2920→1091）。
- executor 改変（platoon tax 0.884% < 5% bar で閉鎖）。
- order-cut 回収（天井 +0.3〜+7.6%）。
- 局所 PIBT lane サーチャージの増強（-85% の既測 KILL。コストは距離に入れる）。

## 7. リスク

- **R1: no_route 退行の再発**（gaonly の 36%）→ Phase 0 で gafair の供給 env を特定して
  先に適用。再発したら迂回せず停止し、y/n で次計画を確認（第2原則）。
- **R2: scheduler ETA の lane-pricing 副作用** → cache 一貫性のため不可分。アーム B に
  含めて計測。分離要求が出たら subarm 化を次ノードで。
- **R3: Dial 化による d2p コスト増** → penalty>0 は fulfill（70k セル・budget 有界）のみ。
  budget 意味論は不変なので暴走はしない。`cells_expanded` で監視。
- **R4: 並行セッション衝突** → telemetry 系不可触・明示パスコミット・着地順は owner 判断。
- **R5: 凍結が解けても throughput が付いてこない**（gafair_nl の前例）→ その場合
  P1-P4 は通過しつつ効果 NULL となる。これは「route-ranking は field descent に勝てない」
  仮説の初の公正なテストであり、NULL でも rot_shape/凍結の因果知見として記録して閉じる。

## 8. 出典 index

- 凍結機序と修正方向: `atlas/plans/evidence/guide_all_kill/VERDICT.md`（commit c2284d7）
- 回転=原因・rot_shape 分解: `atlas/plans/evidence/rotation_is_a_cause/VERDICT.md`（commit 0f6c979）
- fulfill ギャップの単位統一台帳: `atlas/plans/evidence/fulfill_gap/VERDICT.md`
- フィールド側の同型修正: `atlas/joint/goal_distance.h:48-63,642-664`
- PIBT スコアリング: `atlas/joint/pibt.cpp:252-327`
- route 設置経路: `atlas/integration/controller_runtime.cpp:721-762,848-856`
- lane pin: `atlas/integration/controller_runtime.cpp:144-156`, `controller_runtime.h:306`
- RoutePrice パターン: `atlas/route/oriented_astar.h:135-169`
- 参照(dp_fork)の対応機構: `src/dp_fork/map_config.h:370-383`（lanes/fw/cap）、
  `src/dp_fork/search.cpp:220-235,273-307`、`default_planner/search_node.h:111-135`、
  `src/dp_fork/flow.cpp:761-829`、`src/dp_fork/pibt.cpp:92-119`
- 監査: `atlas/plans/ATLAS_VS_DPFORK_ROOT_CAUSE_AUDIT.md`（§6.2-6.3, R3）
