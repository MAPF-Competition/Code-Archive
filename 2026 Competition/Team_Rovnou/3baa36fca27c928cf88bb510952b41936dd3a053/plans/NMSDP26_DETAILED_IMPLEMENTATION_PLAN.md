# NMSDP26 詳細実装計画 — 実装仕様書 (Rev 2)

Status: proposed, documentation only, implementation not started
  (Rev 1はCHANGES REQUIRED判定。本Rev 2でBlocker 7件 + High 5件を反映。§19に改訂ログ)
Campaign: `NMSDP26` (parent: `plans/NMS_DP_FORK_GAP_AND_IMPLEMENTATION_PLAN.md`)
Baseline: HEAD `21b22b1` "feat: add A0 fixed-boundary race core"
  (branch `feat/planner-rewrite-s0a`。A0Race核とそのテストは**既にコミット済み**)
Evidence: 2026-07-20 read-only sweep ×4 + Rev 2追補
  (`src/dp_fork/a0_fixed_boundary_race.h` 全338行・`AGENTS.md`・`plans/active.md:100-124` 精読)

Scope: 親計画のC0〜C10を、`plans/active.md:100-118` の現行mandate
（「per-future hindsightとbest fixed candidateの分離が先。fixed-candidate headroomのみが
multi-boundary frozen-ranker probeを許可する」）に整合する実行順 **R0→R1→R2→R3** へ
再編成し、着工可能な実装仕様へ展開する。親計画の判定原則・再開台帳・停止条件は
置換しない。FWRB26 / REGIME26 の所有ノードは実装しない（§15）。

---

## 0. 現物訂正台帳（CODE確度、anchorは現HEADで照合済み）

### 0.1 A0Race核は実装済み — C2/C3/C4は「新規設計」でなく「この核の拡張」

`21b22b1` が以下を追加済み（Rev 1はこれを見ずに並立設計をした。Rev 2で全面差替え）:

- `src/dp_fork/a0_fixed_boundary_race.h` (338行、framework-free、
  namespace `DPFork::A0Race`)。実装済みの資産:
  - **source/cohort ID分離**: `CandidateIdentity{cohort_id, source_id, role}` (`:33-37`)、
    `kProductionSourceId=256`、`kNegativeControlSourceId=239` (`:16-17`)。
  - **32→8 / 4/8分離**: `kRaceCohortSize=32`、`kHoldoutCohortSize=8`、
    `kCalibrationFutureCount=4`、`kHoldoutFutureCount=8` (`:19-23`)、
    `FutureSplit{calibration, holdout}` + `valid_future_split` (`:39-42,265-278`)。
  - **hindsightとbest-fixedの分離**: `analyze_fixed_boundary` (`:280-305`) が
    `fixed_summaries`/`best_fixed`（future横断で固定した候補の成績）と
    `hindsight_winners`（future毎の事後最良）を別量として返す。
  - **completion area**: `Outcome.completion_area` (`:48`)、
    `CandidateSummary.area_delta_sum` (`:61`)。
  - comparator `fixed_better` (`:196-213`): wins → lower_quartile_delta →
    worst_delta → area_delta_sum → cohort_id。
  - `select_holdout_cohort` (`:307-336`): calibration成績で8体
    （production + negative control 239 + 上位6）を決定的に選抜。
  - `complete_matrix` (`:144-162`): 全 (cohort × future) が `exact_boundary` かつ
    `prefix_executed` でなければ全体invalid（fail closed）。
- `rovnou/tests/a0_fixed_boundary_race_test.cpp` (241行、auto-discovered)。

**未実装**（`plans/active.md:116-118` どおり）: future-stream runner、runtime knob、
artifacts、ranker、admission。本計画のR1以降はこの未実装分だけを埋める。

### 0.2 candidate 239 の正式受領書 — negative control

`plans/active.md:110-115`: A0 receipt `0670e10` は immutable target-boundary twin の
決定性を **96/96** で証明。同受領書で candidate 239 は production に **108 vs 110** で
敗北（completion area 5828 vs 5943、owner review提示値）。
⇒ candidate 239 は**既知負例**であり、`A0Race::kNegativeControlSourceId=239` として
コードに固定済み。「239級winnerの再選択」を成功条件にしてはならない（Rev 1の誤り）。
正式artifact: `RESULT.md` SHA-256 `d30a36ee…` / archive SHA-256 `441be79b…`
（R0で `plans/nmsdp26_artifacts/` へ固定し完全digestを記録する）。
旧 `a0_oracle_seed3_summary.tsv` は**初期calibration artifact**に格下げ
（M7逆信号の診断価値のみ。効果主張には使わない）。

### 0.3 「maze +4.11% OP5 refiner」は現ブランチに存在しない

現ツリーのOP5は greedy 置換形のみ (`LORR_OP5`、`src/dp_fork/op5_engine.cpp:14-102`、
−11.1%の形)。incumbent-seeded refiner (`run_op5_racing`、`LORR_OP5_RACE`) は
`feat/generation-consistency-gm` 限定。移植元commit `6c035e4` は**14ファイル・
約1,188行・CMake変更込み**であり、丸ごとcherry-pickは禁止（§14.1 M-1で
現HEADへの最小差分移植として独立計画化）。

### 0.4 C1の素材と穴（Rev 1から維持、capture位置をRev 2で訂正）

- `struct A0BoundaryDigest` (`planner.cpp:1835-1845`) + `a0_snapshot_digest`
  (`:1847-1905`) が physical/planner/decided/priority/states/tasks/assignment/executor
  を既にdigest。未カバー: `KernelInput::predicted_states` (`executor_stage_kernel.h:29`)、
  `staged_action_codes`/`plan_action_codes`/`frozen_steps` (`:32-34`)、
  guide/flow世代カウンタ（`TrajLNS` は `traj_inited`/`dist2path_inited` フラグのみ）。
- **capture位置の訂正**: `post_setup_decided`/`post_setup_priority` が作られるのは
  `planner.cpp:5754` 以降、executor snapshot取得は `run_anneal_exec` 内 (`:3841`)。
  ⇒ boundary captureは**全入力が実在する `run_anneal_exec` 内の現digest構築点
  (`:3843-3848`)** で行う。`plan()` 冒頭 (`:5402-5404`) では不可能（Rev 1の誤り）。
- `TrajLNS.h` は `default_planner/` 所属（evalがpristine上書き）⇒ 世代カウンタは
  dp_fork側に置く。

### 0.5 governance の現物（`AGENTS.md` 全42行精読。Rev 1の誤りを3点訂正）

- **テスト置き場は `rovnou/tests/*_test.cpp` で auto-discovered**（`AGENTS.md:17`）。
  root `tests/` + Makefile/CMakeLists手動登録（孤児8本の系譜）は**使わない**。
  `rovnou/` に触る前に `rovnou/docs/CONSTITUTION.md`・`INTERFACES.md`・
  `TELEMETRY_SCHEMA.md` を読む（`AGENTS.md:30-32`）。
- **banner tokenは `knobs_banner.h`**（`AGENTS.md:19-20`。`TaskScheduler.cpp:890` 直書き
  ではない）。four-point = (a) single gate + `knobs_banner.h` token、
  (b) `verify_knobs.py` KNOB_MAP、(c) `bench.sh` docker `-e`、(d) unset/on/off二腕テスト。
  (b)(c)+root `Makefile` は write_deny ⇒ **各ノードにowner prerequisiteを付す**
  （Rev 1の「P0一括7 knob登録」は 1 task = 1 change 違反のため廃止）。
- **`scripts/**` への評価コード追加は禁止**（`AGENTS.md:26`）。分析ツールは
  `tools/nmsdp26/` に置く。
- 効果主張は `lorrh ab` のみ。stdout ≤ 20行。counterはexecutor到達を数える。

### 0.6 その他（Rev 1から有効なまま維持する確定事項）

- `LORR_ANNEAL_ADMISSION` は二重用途（`a0_record:`/`a0_inject:` → A0 config
  `planner.cpp:1488-1492`、それ以外 → `admission_rank_mode` `anneal_exec.h:137-145`）。
- rail分裂: feasibility 4系統 / score 5系統 / writeback 3系統、executor previewで
  採否を決めるのは `run_anneal_exec` のみ (`planner.cpp:3908-3965`)。
  EPIBT `Core` はprocess singleton (`epibt_core.h:1412`)。
- `run_anneal_exec` は `LORR_ANNEAL_EXEC=on` (`anneal_exec.h:40-47`、dispatch
  `planner.cpp:5957`) でなければ**呼ばれない** ⇒ admission系ABは両腕で
  generatorを明示ONに固定しないとinert（§12.5）。
- `room_syn` はinstance registry未登録 (`bench.sh get_input_file :222-254`) かつ
  proxy失格受領書あり ⇒ 効果判定から除外。
- `noise_floor.yaml` は `calibrated: false`（maze@3000等placeholder）⇒ PROVISIONAL。
- A0 deterministic twin は `episode_deadline = TimePoint::max()`
  (`planner.cpp:5359-5362`) の**work-quota実行**であり、96/96受領書はこの決定性の
  証明。⇒ R1 runnerのepisodeはbyte再現可能で、co-tenancyの時間汚染を受けない
  （A/A byte一致を各バッチの合格条件にする）。
- anchor drift: `op5_pool.h` は250行 / EPIBT short-commit の実体は
  `use_commit1`/`LORR_EPIBT_COMMIT1` (`epibt_core.h:198-205,254-258,446-448,572-591`) /
  deadline算術は `planner.cpp:5359-5367`（`PLANNER_TIMELIMIT_TOLERANCE` は
  planner.cpp内で未参照）。

---

## 1. ID/seed taxonomy（Rev 2新設 — 4種のseedを混同しない）

| 種別 | 実体 | 役割 | split規律 |
|---|---|---|---|
| delay seed | `bench.sh --seed` → `delayConfig.seed` (`bench.sh:490-506`) | episodeの遅延乱数。ABBAのpaired単位 | search / confirmation / holdout の3-way disjoint pool（ABBA用、§16.3） |
| **boundary ID** | (instance, delay seed, target_timestep) を `A0BoundaryDigest::combined` で同定 | 候補poolが生成された計画境界の同一性 | **C5 rankerのsearch/holdoutはこの単位で分割**（future単位ではない） |
| future_id | `closed_loop_future_seed_for_window` (`a0_oracle_probe.h:556-570`) 系のstream id | 同一boundaryからの反実仮想継続 | boundary内で `FutureSplit` の calibration 4 / holdout 8（disjoint、`valid_future_split`） |
| generator seed | `Restarts::seed_for(episode, r)` (`restart_racing.h:251-261`) 等 | 候補生成の乱数 | `Outcome.source_id` と併せてidentityの一部。splitには使わない |

用語対応（親計画語 → 現物）は親計画Rev 1調査から維持: `predicted_start` →
`KernelInput::predicted_states`、`residual_queue` → `staged_action_codes`+`visit_order`
（深さは `QDepth::summarize_residual_depth`）、`priority_bits` →
`encode/decode_a0_priorities`、milestone vector → `ExecutorCausal::MilestoneValue`、
installed prefix → `AnnealExec::committed_prefix`/`executor_admitted_block`。

---

## 2. governance規律（全ノード共通）

1. **1 task = 1 change**。各ノードは「worker実装部」と「owner prerequisite」を
   対で定義する（§各ノード）。owner prerequisiteが未着地のノードは着工不能。
2. 新knobは1ノード1本。four-pointは `knobs_banner.h` token + `verify_knobs.py`
   (owner) + `bench.sh -e` (owner) + unset/on/off二腕テスト。
3. テストは `rovnou/tests/*_test.cpp`（auto-discovery、登録不要）。着工前に
   `rovnou/docs/CONSTITUTION.md`/`INTERFACES.md`/`TELEMETRY_SCHEMA.md` を読む。
4. 分析・runner系ツールは `tools/nmsdp26/`。`scripts/**`・`Makefile`・
   `harness/**`・framework files・`default_planner/**` は不可触。
5. production実装は `src/dp_fork/**` のみ。`rovnou/` planner へ機構を実装しない
   （テストのみ置く）。
6. 各ノードはクリーンworktree。コミットは明示パス指定のみ。
   形式 `<type>: <description>`、コード内doc英語。
7. task fileを読まない。深いsuffixを書き戻さない。trace ON scoreを効果判定に
   使わない。

---

## 3. 実行DAG（Rev 2 — active.md現行mandate準拠の縮小起動）

```text
R0  baseline/artifact固定 (doc+artifact only)
 -> R1a LORR_A0_PROBE knob分離                    [1 change]
 -> R1b full-simulator future runner (tools/)     [planner変更なし]
 -> R1c A0Race join-schema拡張                    [1 change]
 -> R2  単一boundary: 32×4 calibration -> 8×8 holdout
      |-- best-fixed headroomなし --> room selector軸KILL（受領書化）
      `-- headroomあり
           -> R3 複数boundary収集 + boundary単位search/holdout
                -> G1 PlanningBoundary共通化       [behavior-neutral]
                -> G2 candidate row他generator拡張  [behavior-neutral]
                -> C4 相関/oracle-uplift行列 (tools/)
                     |-- selector gap --> C5 frozen ranker (boundary holdout)
                     |                     -> C6 prefix admission ABBA -> room pin
                     |-- generator headroom --> M-1移植 -> C8 -> C9 -> C10
                     `-- upliftなし --> そのgenerator×mapを閉鎖

FWRB26 / REGIME26 が大マップ予算を解放 + C4通過consumer
 -> C7 決定的quota governor
```

順序強制: 前ノードEXIT未達で後ノード着工禁止。G1/G2以降の**一般化はR2ゲート
通過後のみ**（「固定候補headroomが本当に存在するか」を先に決着させる）。

---

## 4. R0 — baseline/artifact固定（コード変更なし）

成果物（すべて `plans/nmsdp26_artifacts/` + `SHA256SUMS`）:

1. **正式96/96受領書の固定**: `RESULT.md`（SHA-256 `d30a36ee…`）と
   archive（`441be79b…`）。完全digestをSHA256SUMSに記録。中身の要点を
   receiptカード化: production 110 / candidate 239 108 / completion area
   5943 / 5828 / 96/96 deterministic / **candidate 239 = negative control**。
2. 旧 `a0_oracle_seed3_summary.tsv`（`de098f6b…`）を「初期calibration artifact」
   として格下げ保存（効果主張への引用禁止を明記）。
3. budget receipt: `budget_profile.json`（`ed7ec778…`）と
   `nms_sample_budget_profile.html`（`28ec9b41…`）の固定（親計画§3の8map/5class表
   の出典）。
4. **observer/決定性ゲートの定義**（Rev 2で緩和・精密化）:
   - byte一致要求は**決定的fixtureとa0_fixed_work twinのみ**
     （96/96受領書の再現確認 = A/A byte一致）。
   - wall-bounded production plannerには課さない。代わりに canonical semantic
     receipt（固定fixture上のdecision digest）+ A/A score分布がnoise floor内。
     （mazeの非決定性受領書と整合）
5. 本計画のbaseline/statusを現HEADに同期（本Rev 2で実施済み。以後HEADが進む度に
   R0を再照合）。

EXIT: digest全一致。欠損はfail closed。KILL基準なし。

---

## 5. R1 — full-simulator future runner（C3の三層分割）

親C3「Shared Final-Survival Evaluator」をRev 2で三層に分割する。
**`ExecutorStage::stage_plan` (`executor_stage_kernel.h:227`) はprefixの実行可能性・
位置・action列しか計算しない。将来の再計画・delay・task reveal・final tasksは
計算しないため、dp_fork内で閉ループ評価を模擬実装してはならない**（Rev 1の
`SurvivalEvaluator::run_trial()` 案は撤回）。

```text
層A (dp_fork内、既存):   exact boundary照合 + prefix install可能性
層B (外部runner、新規):  実Simulatorをepisode終端まで実行し final_tasks /
                         completion_area を回収
層C (framework-free):    既存 A0Race::analyze_fixed_boundary で集計
```

### 5.1 R1a — `LORR_A0_PROBE` knob分離（1 change）

- worker: `a0_record:`/`a0_inject:` 文字列の受け口を `LORR_A0_PROBE` へ移す。
  `LORR_ANNEAL_ADMISSION` に `a0_` 接頭辞が来たら明示エラー（無音二重解釈の根絶）。
  `knobs_banner.h` に `a0_probe` token。二腕テスト
  `rovnou/tests/a0_probe_gate_test.cpp`（unset/on/off + 旧接頭辞エラー）。
- owner prerequisite: `verify_knobs.py` KNOB_MAP 1行 + `bench.sh -e LORR_A0_PROBE`。
- RED: 旧knobにa0_文字列 → 現状は黙って動く（これがRED）→ 実装後エラー。
- EXIT: 既存record/inject動作がbit互換（96/96 twinの再現で確認）。

### 5.2 R1b — future runner `tools/nmsdp26/a0_future_runner.py`（planner変更なし）

- 入力: record済みboundary manifest（既存 `emit_a0_manifest` `planner.cpp:1993-2048`
  の出力）+ cohort定義（`A0Race::build_cohort` と同じ32体規約）+ `FutureSplit`。
- 動作: 各 (candidate, future) について、`LORR_A0_PROBE=a0_inject:...` と
  future_id由来のseedで**実Simulatorをepisode終端(3000t)まで**実行し、
  公式出力から `final_tasks` を、A0出力から `completion_area` /
  `exact_boundary` / `prefix_executed` を回収して `Outcome` 行TSVを出す。
- 決定性: a0_fixed_work twin（`episode_deadline=max()`）で走らせるため
  byte再現可能。**各バッチにA/A二重実行1組を含め、byte一致を合格条件にする**
  （92%等の部分一致は全体fail）。remote box使用、実行前 `pgrep` 単独占有確認
  （並列バッチはtwin決定性の受領書が取れた場合のみ）。
- 規模見積（R2分）: calibration 32×4=128 + holdout 8×8=64 = 192 episode
  + A/A対。room_150は窓あたり実測34.7msのためtwin実行は軽い。
  実測wall/episodeをR1b EXITで受領書化してからR2の並列度を決める。
- 禁止: task file読み取り / 窓内時間打切の追加 / runnerからのproduction knob変更。
- EXIT: 記録済み1 boundaryで production candidate の再replayが96/96受領書と
  一致（final_tasks=110の再現）。

### 5.3 R1c — A0Race join-schema拡張（1 change、既存WIPへの追加。並立ledger禁止）

`A0Race::Outcome` (`a0_fixed_boundary_race.h:44-51`) へ**candidate-level join列**を
追加する（C4行列の計算可能性の根拠。Rev 1の集約Summaryだけでは
Spearman/top-k/gain per µsが計算不能だった）:

```cpp
struct Outcome {
  // 既存: cohort_id, future_id, final_tasks, completion_area,
  //        exact_boundary, prefix_executed
  std::uint64_t boundary_digest = 0;          // A0BoundaryDigest::combined
  int source_id = -1;                         // 再生成間で安定なsource identity
  std::uint64_t installed_prefix_digest = 0;  // digest_action_block(committed prefix)
  std::int64_t generator_native_score = 0;    // 生成器固有score（単位はgenerator毎）
  int generator_rank = -1;                    // 生成時点のgenerator内順位
  std::uint64_t evaluation_us = 0;            // 層B replayの実測コスト
};
```

- `complete_matrix` に検証を追加: 行列内の `boundary_digest` が全行一致しなければ
  invalid（**別boundaryの誤結合の遮断**）。同一 `source_id` でも
  `installed_prefix_digest` が異なれば別candidate（**再生成された同名sourceの
  誤結合の遮断**）。
- RED（`rovnou/tests/a0_fixed_boundary_race_test.cpp` 拡張）:
  1. boundary_digest混在の行列 → invalid（現状は通ってしまう=RED）。
  2. 同一source_id・異prefix digest → 別行として扱われ重複検出しない。
  3. 既存テスト全GREEN維持（後方互換: 新フィールドはdefault初期化）。
- knobなし（純データ構造+reducer変更、framework-free）。owner prerequisiteなし。

---

## 6. R2 — 単一boundary固定候補race（GO/KILLゲート）

active.md現行mandateの直接実装。「per-future hindsight uplift」と
「best fixed candidateのuplift」を分離して測る。

手順:

1. record: room_150、owner選定の1 boundary（96/96受領書と同一boundaryを第一候補）。
   production + 生成31体（negative control 239を必ず含む: `build_cohort` 規約）。
2. calibration: 32体 × calibration futures 4本 → `analyze_fixed_boundary`。
3. `select_holdout_cohort` で8体選抜 → holdout futures 8本 × 8体。
4. 受領書（`plans/nmsdp26_artifacts/r2_receipt.tsv` + 要約）:

```text
hindsight_task_uplift（future毎事後最良の合計） … 「headroomの上限」
best_fixed: wins/ties/losses, lower_quartile_delta, worst_delta,
            task_delta_sum, area_delta_sum                … 「固定候補の実力」
negative control 239 がholdoutで非勝者であること          … 較正チェック
全行 exact_boundary && prefix_executed                     … fail closed
```

事前登録判定:

- **GO**（R3へ）: best_fixedが holdout 8 futuresで `wins > losses` かつ
  `task_delta_sum > 0` かつ `worst_delta` が事前登録閾値（owner設定、既定 ≥ −2）
  以上。
- **KILL**（room selector軸を閉じる）: 上記不成立、または
  hindsight_task_uplift > 0 なのに best_fixed ≤ 0 が「future過学習のみで
  固定候補headroomなし」を示す場合。KILLは受領書として親計画§11に記録し、
  roomはFWRB26/REGIME26系の消費者診断のみ継続。
- 較正フェイル: negative control 239がholdoutで勝者になったら判定自体を無効化し
  runner/boundaryを疑う（結果を採用しない）。

---

## 7. R3 — 複数boundary収集とboundary単位split

R2 GO後のみ。

- boundary収集: room_150で **異なるdelay seed × 異なるtarget_timestep** から
  ≥6 boundaryをrecord（boot期tick<200は除外 — boot濃縮の偽有意受領書）。
- split: **boundary ID単位**で search（例4本）/ holdout（例2本以上）をdisjoint分割
  （future単位holdoutだけでは「そのboundaryに過学習したranker」を検出できない）。
- 各boundaryでR2と同じ 32×4 → 8×8 を実行し、`Outcome` 行を蓄積。
- EXIT: search boundary群で best_fixed headroomが再現（≥過半のboundaryでGO条件）。
  holdout boundary群は**C5判定まで開封しない**（単一接触）。
- KILL: headroomがR2の1 boundary限りで再現しない → 「単一境界の偶然」受領書で
  selector軸を閉じる。

---

## 8. G1 — PlanningBoundary共通化（behavior-neutral、R2 GO後）

親G0。**capture点は `run_anneal_exec` 内の現digest構築点 (`planner.cpp:3843-3848`)**。

### 8.1 新規ファイル

- `src/dp_fork/planning_boundary.h`（<400行、namespace `DPFork::Boundary`）
- `src/dp_fork/generation_counters.h`（<80行、guide/flow単調カウンタ。
  bump点はguide phase末尾 `planner.cpp:666` 付近とFW後 `:683` 付近）
- `rovnou/tests/planning_boundary_test.cpp`

### 8.2 型（C++上のimmutability担保: private + accessor）

```cpp
namespace DPFork::Boundary {

struct Digests {
  std::uint64_t combined = 0;
  std::uint64_t physical = 0, planner = 0, decided = 0, priority = 0;
  std::uint64_t states = 0, tasks = 0, assignment = 0, executor = 0;
  std::uint64_t predicted_states = 0;   // 穴1: KernelInput::predicted_states
  std::uint64_t residual_queue = 0;     // 穴2: staged/plan codes + frozen_steps
  std::uint64_t guide_gen = 0, flow_gen = 0;  // 穴3: §generation_counters
};

class PlanningBoundary {
 public:
  static PlanningBoundary capture(const SharedEnvironment* env,
      const std::vector<State>& original_states,
      const std::vector<DCR>& post_setup_decided,
      const std::vector<double>& post_setup_priority,
      const ExecutorCausal::ExecutorSnapshot& snapshot,
      std::uint64_t guide_gen, std::uint64_t flow_gen);

  std::uint64_t boundary_id() const { return digests_.combined; }  // = combined
  int system_timestep() const;
  const Digests& digests() const;
  // 参照はすべてconst accessor。setterなし。
 private:
  PlanningBoundary() = default;
  int system_timestep_ = -1;
  std::uint64_t executor_generation_ = 0;
  std::vector<State> states_;
  std::vector<DCR> decided_;
  std::vector<double> priority_;
  std::vector<int> schedule_;
  // task_id/idx_next_loc/locations のsortedスナップショット
  Digests digests_;
};

enum class Mismatch { kNone, kTimestep, kStates, kTasks, kAssignment, kDecided,
                      kPriority, kExecutor, kPredictedStates, kResidualQueue,
                      kGuideGen, kFlowGen };
Mismatch validate(const PlanningBoundary& expected,
                  const PlanningBoundary& observed);  // first-diff reason
}
```

- **boundary_idはcombined digest由来**（timestep+generationだけでは同tick再計画を
  区別できない — Rev 1訂正）。
- digest実装は `A0Oracle::digest_words`/`mix_word` と既存appender
  (`append_a0_state_words :1756` / `append_a0_task_words :1769` /
  `a0_assignment_digest :1787` / `append_a0_executor_words :1807`) を呼び出す。
  新規appenderは `append_predicted_state_words` / `append_residual_queue_words`
  の2本のみ。既存カバー範囲は legacy `a0_snapshot_digest` と**bit一致**
  （パリティテスト。A0既存受領書を壊さない）。

### 8.3 knobと配線

- knob `LORR_BOUNDARY`（default OFF、`knobs_banner.h` token `boundary`）。
  ON時: capture + adoption点 (`:4085-4103`) でのmismatch理由集計のみ。
  **採否は一切変えない**。
- owner prerequisite: KNOB_MAP 1行 + `bench.sh -e` 1行。

### 8.4 REDテストとEXIT

RED: (1) task完了後のstale → kTasks (2) `idx_next_loc`のみ相違 → kTasks
(3) `staged_action_codes`のみ相違 → kResidualQueue（現digestは見ない=RED根拠）
(4) `predicted_states`のみ相違 → kPredictedStates (5) guide世代のみ相違 → kGuideGen
(6) 完全一致 → kNone + boundary_id一致 (7) capture後のenv変異が不可視
(8) legacyパリティ。
EXIT: OFF byte-identical（決定的fixture）/ ON採否不変 / capture費用のmicrobenchが
room窓の1%未満（超過なら§17の縮退形）。

---

## 9. G2 — candidate row の他generator拡張（behavior-neutral、R2 GO後）

親G1/G7。**新しいLedger類は作らない**。R1cで拡張した `A0Race::Outcome` 行と
`CandidateIdentity` を、A0以外のgeneratorにも発行する。

- 新規 `src/dp_fork/candidate_rows.h`（<300行）: 各railの採用/縮約点で
  `CandidateIdentity` + row素材（`generator_native_score`, `generator_rank`,
  `installed_prefix_digest`, boundary_digest）を集める薄いフック。
  - restart reduce (`planner.cpp:4959-4979`): native score = `RestartResult.score`。
  - refine (`:1382-1404`): native score = `score_action_block` 値。
  - anneal preview (`:3928-3965`) + adoption (`:4085-4103`)。
  - OP5 facade / EPIBT / portal はM-1/C8接続後のみ。
- `installed_prefix_digest` は必ず `AnnealExec::committed_prefix` 通過後に
  `A0Oracle::digest_action_block` で計算（priorityのみ相違で同一prefixの候補は
  同一digestへ潰れる — G1受領書要件）。
- route-family/diversity: unique installed prefix数、unique directed-edge set数、
  pairwise Hamming分布（min/median/max）を**episode集約のみ**保持。
  **digest値そのものはequality join専用のcategorical識別子であり、数値特徴量・
  順序量として使うことを禁止**（High-2対応）。
- knob `LORR_CAND_ROWS`（default OFF、token `cand_rows`）。
  owner prerequisite: KNOB_MAP + `bench.sh -e` 各1行。
- RED（`rovnou/tests/candidate_rows_test.cpp`）: 同一prefix候補の圧縮 /
  boundary_digest不一致row拒否 / 集約のみでstdout不増 / OFF identity。
- EXIT: restart/refine/annealの3 railで proposed→…→executed funnelが実fixtureで
  閉じる（executed joinは `ExecutionReceipt.plan_generation`、消費点 `:1919-1921`）。

---

## 10. C4 — 相関/oracle-uplift行列（diagnostic、R3後）

- `tools/nmsdp26/matrix.py`（**`scripts/` には置かない**）。入力 = R1b/R3の
  candidate-level `Outcome` 行TSV（R1c schema。集約でなく行）。
- 出力 `plans/nmsdp26_artifacts/matrix_<map>.tsv`:

```text
map generator boundary_digest n_candidates
spearman kendall top1_recall top5_recall top10_recall
best_fixed_uplift hindsight_uplift selector_final_uplift oracle_minus_selector
unique_prefixes_per_candidate final_gain_per_evaluator_us
lower_quartile_delta worst_delta wins losses
```

- 相関はboundary毎に `generator_rank`（生成時proxy順位）vs `final_tasks` 順位で計算
  し、boundary横断はmedian + 範囲で報告（プール禁止 — boundary混合の偽相関防止）。
- GO/KILL（事前登録、search boundariesのみで判定）:
  - GO: best_fixed uplift正が≥過半boundaryで再現 + downside gate + unique prefix増。
  - KILL-a: hindsightもbest_fixedも無 → generator×map閉鎖。
  - KILL-b: best_fixedは勝つがselector rank相関が閾値未満 → C5へ（これはGO側）。
  - KILL-c: evaluation_us合計が予算超過 → offline診断のまま留める。

---

## 11. C5 — Frozen Survival Ranker（diagnostic、C4 selector gap時のみ）

- `src/dp_fork/survival_ranker.h`（<300行）+ `rovnou/tests/survival_ranker_test.cpp`
  + 学習 `tools/nmsdp26/train_ranker.py`。
- **split規律（High-1対応）**: 学習=search **boundaries**のみ。判定=holdout
  **boundaries**（単一接触）。future holdoutはboundary内の分散推定にのみ使う。
- Feature schema（選択境界で観測可能なもののみ）:

```cpp
struct Features {
  ExecutorCausal::MilestoneValue milestones;   // staged prefix receipt
  int changed_reachable_actions;
  int staged_wait, staged_turn, staged_forward;
  int residual_depth;                          // QDepth
  int remaining_errands;
  std::uint32_t hamming_vs_incumbent;
  // 注: prefix/route digestはFeaturesに入れない（categorical join専用）
};
```

- 禁止入力: episode final outcome / holdout boundary・future id / future reveal /
  task file / wall-clock race順 / 64-bit hash値の数値利用。
- 出力は2値+棄権: `{prefer_candidate, prefer_incumbent, abstain}`。
  **downside条件はオンラインでは観測不能**なので、rankerは
  **予測downside（features→P(worst_delta<θ)の単調モデル）+ abstention閾値**を
  内蔵する（Blocker-7対応）。実測downside/worstはoffline検証にのみ使う。
- 係数はheader `constexpr` + `kRankerRevision`/`kRankerDigest` で凍結。
  confirmation/holdoutで再学習禁止。`rank()` はO(agents)・割当てゼロ・
  microbench <0.5ms（room規模）。
- knob `LORR_SURVIVAL_RANKER`（default OFF、token `survival_ranker`、
  診断のみ=採用不変）。owner prerequisite: KNOB_MAP + `bench.sh -e`。
- EXIT: holdout boundariesで best_fixed winner top-k recall閾値通過 /
  abstention率が事前登録範囲 / M7単独より相関改善。
- KILL: holdout boundaryで相関消失 → 「online利用不能」受領書でgenerator閉鎖。

---

## 12. C6 — Prefix Admission（production、C5通過後。room × anneal poolのみ）

### 12.1 新規ファイル

`src/dp_fork/prefix_admission.h`（<300行）+ `rovnou/tests/prefix_admission_test.cpp`。

### 12.2 挿入点と採用条件

挿入点 `run_anneal_exec` adoption (`planner.cpp:4085-4103`)。
`LORR_PREFIX_ADMIT=on` 時、`best_index` 確定前に**全て**課す:

1. `Boundary::validate == kNone`。
2. `ExecutorStage::KernelResult.valid`（既存述語 `:3938-3948`）。
3. C5 frozen ranker = `prefer_candidate`（`abstain` は incumbent維持）。
4. 予測downsideがabstention閾値内（rankerに内蔵。実測downsideを条件にしない）。
5. 同値 → incumbent維持（plateau drift防止。tiebreak採用はしない）。
6. 書き戻しは `executor_admitted_block` (`:4089`) 経由のみ + deep suffix防御assert。

### 12.3 room pin設計（Rev 2追加）

- `map_config.h` `struct MapConfig` (`:29`) に `bool prefix_admit = false;` を追加、
  `with_prefix_admit` helper（`with_fw_replan_cap :323-326` パターン）、
  room signature（`has_room_wall_signature :447`）の返り値のみ差し替え。
  env明示指定 > map default の優先順テストを二腕テストに含める。
- pin commitはABBA受領書後の別コミット（親計画§ship条件）。

### 12.4 受領書

`[ADMIT]` 1行/episode: `evaluated -> admissible -> selected -> staged -> executed`
+ predicted vs observed +1/+2/+4/+8（既存 `with_survival_observation`
`:2730-2732,4460-4465` をjoin）+ episode final。

### 12.5 ABプロトコル（Blocker-7: inert arm対策）

**両腕でgenerator構成を固定してONにする。** 反転は `LORR_PREFIX_ADMIT` のみ:

```bash
lorrh ab --problem room_150 --ticks 3000 --seeds 8 \
  --env-a "LORR_ANNEAL_EXEC=on LORR_ANNEAL_ITERS=24 LORR_PREFIX_ADMIT=off" \
  --env-b "LORR_ANNEAL_EXEC=on LORR_ANNEAL_ITERS=24 LORR_PREFIX_ADMIT=on" \
  --expect-a "anneal_exec=on prefix_admit=off" \
  --expect-b "anneal_exec=on prefix_admit=on" --yes
```

restart/refine/OP5/EPIBT等の他generatorは両腕で同一（既定OFF）に固定。
engagement smoke（1000t、`[ADMIT]` funnel非ゼロ）→ 効果（3000t、confirmation
seeds 8 paired ABBA）→ holdout（単一接触）の3段。
knob owner prerequisite: `LORR_PREFIX_ADMIT` のKNOB_MAP + `bench.sh -e`。

---

## 13. C7 — 決定的quota governor（C4通過consumer + 予算解放後のみ）

- `src/dp_fork/budget_governor.h`（<300行）+ `rovnou/tests/budget_governor_test.cpp`。
- **明示quota引数（High-3対応）**: cached `AnnealExec::iters()` を窓毎に変更する
  ことは不可能（getenv初回cache）。`run_anneal_exec` に `int proposal_quota`
  引数を追加し（既定 = 現行 `LORR_ANNEAL_ITERS` 値で挙動不変）、governorが
  次窓のquotaを渡す。
- quota決定は**前窓までの確定受領書カウンタのみ**（[ADMIT] funnel、
  admissible/proposal比、deadline miss数）。**live wall-msからの導出禁止**
  （決定性喪失）。wall deadlineは従来どおりhard stopとしてのみ機能。
- 禁止: 同窓scoreの自己増幅 / C4未通過consumerへの配分 / FWを切って余りを作る。
- knob `LORR_BUDGET_GOV`（default OFF、token `budget_gov`）。
  owner prerequisite: KNOB_MAP + `bench.sh -e`。
- RED: 同一受領書列→同一quota列（決定性）/ 未通過consumer quota=0 /
  deadline miss増→quota縮退 / OFF identity（quota引数=既定値）。

---

## 14. 条件付きノード群（C4 generator headroom時のみ）

### 14.1 M-1 — OP5 refiner最小差分移植（mazeの前提）

- `6c035e4`（14ファイル・約1,188行・CMake込み）の**丸ごとcherry-pickは禁止**。
  現HEADへ移植するのは3点のみ:
  (a) `LORR_OP5_RACE` gate（`op5_gate.h` 拡張、二腕テスト付き）
  (b) `run_op5_racing` 本体を現行refine rail（`Refine::pick_best` `refine.h:138-150`、
  `cells_conflict_free` `:164-196`）へ適合させた形
  (c) facadeのrefine-rail entry。
- テストは `rovnou/tests/op5_racing_test.cpp` として**書き直す**（旧treeのCMake
  登録は持ち込まない）。
- owner prerequisite: `LORR_OP5_RACE` のKNOB_MAP + `bench.sh -e`。
- EXIT: maze_40 3000t 8seed ABBAで+方向の独立再現。失敗 → maze C8系KILL受領書。

### 14.2 C8 — OP-SA revalidation ladder（一変更ずつ、既存knob最大再利用）

| 段 | 変更 | 実装 |
|---|---|---|
| 1 | operation assignment mutation | EPIBT `run_round_opsa` (`epibt_core.h:1248-1339`) をrefine rail採用に接続 |
| 2 | incumbent-seeded | incumbent actions → `AOp` 射影（新規<50行）で `cur_` 初期化 |
| 3 | completion/survival objective | `round_score` → `round_score_tput` (`:1080-1088`) → C5 Features順 |
| 4 | hard-clocked generation | 既存 `LORR_EPIBT_OPSA_FLIPS` (`:186-193`) |
| 5 | first-action commit | 既存 `use_commit1`/`LORR_EPIBT_COMMIT1` (`:198-205`) |

新knobはladder選択子 `LORR_OPSA_SHAPE` 1本のみ（owner prerequisite同上）。
判定: single-chainの marginal final gain/µs > 0（層B runnerで計測）。
正でなければC9へ進まない。

### 14.3 C9 — read-only clone substrate

- seal規律監査: 並列読み前の `seal_traj_dists`/`seal_heuristics` 全数確認
  （restart `:4898-4908` / refine `:1341-1342` / anneal `:3094-3095`）。
- **EPIBT `Core` singleton (`epibt_core.h:1412`) の分離**が主工事: per-worker
  instance化のRSS見積（dense reservation×workers）をmicrobenchで先に取り、
  超過ならEPIBTをclone対象外化。
- portal catalogは `shared_ptr<const>` (`:2635`) で不変共有 — 変更不要。
  workerはlive incumbent不変更（reduce-step commitの現構造維持）。
- EXIT: 2/4/8/16/32 sweepで unique oracle candidates/ms 増、RSS/lock wait gate内、
  TSan clean、固定seed決定性。

### 14.4 C10 — thread sweep / race

同一絶対deadline / 独立seed / single-worker bestを必ずpool内 / selectorはC6と同一 /
thread数は marginal final gain/µs でmap-class pin。
KILL: 8→16→32でunique winnerもupliftも増えない → 最小thread数へ。

---

## 15. マップ別実装順（委譲境界）

- **room_150（primary）**: R0→R1→R2→R3→G1/G2→C4→C5→C6（§12.5のpin）。
  KILLはR2/R3で確定し得る。room_synは使わない。
- **maze_40**: R2 GO + C4基盤成立後、M-1→（headroomあれば）C8。
  再開しない形: pipeline置換 / deep commit / pure turn minimization。
- **random_400**: C4を既存restart/refine poolに適用。REGIME26 AS-1とは同時arm禁止。
  NMS randomを根拠にFWを切らない。
- **bos/orz/fulfill**: FW再構築・guide失敗層別・residual queueは**FWRB26所有**、
  BO-1/AS-1/FU-1/FW-0/FW-1は**REGIME26所有**。NMSDP26はG1/G2のbehavior-neutral
  配線と、予算解放後のconsumer診断（C4）→C5/C6 pin→C7接続のみ。
  orzのdynamic admission再開はboundary-consistent task return + executor reachを
  別ノード起票。fulfillはboot期(tick<200)層別なしの効果引用禁止。
- **ironmini/iron**: REGIME26 IR-0/IR-1先行。NMSDP26はG1/G2 joinとC4診断のみ。
  `(cell,orientation)`全域A* / 全goal dense table / 回転最小化を主計画にしない。

---

## 16. 検証プロトコル

### 16.1 ノード共通ローカルgate

1. REDテストの失敗ログ保存（RED receipt）→ GREEN（新規core分岐80%+）。
2. integration: 実boundary → candidate → ExecutorStage or 層B runner。
3. E2E smoke: registry解決 / banner / gate off/on / funnel非ゼロ。
4. full test + knob lint (`lorrh lint knobs`) + protected diff + `git diff --check`。
5. 並列ノードはTSan + 固定seed決定性fixture。

### 16.2 計測gate

- 全score判定3000t。engagement smokeと効果ABを分離。
- `lorrh ab` + 両arm `--expect`（**generator固定を含む文字列**、§12.5）+
  同一binary + ABBA + 95% CI + sign p。生の `make remote-*` 単発は判定外。
- 実行前 `pgrep` 単独占有確認。R1b twin実行はA/A byte一致受領書を毎バッチ添付。
- tasks主指標。turn/WAIT/M7/flow/completion areaは説明変数。
  deadline miss / RSS / CPU / unique installed prefix / executor reach併記。

### 16.3 seed/boundary規律

§1のtaxonomy。delay seed 3-way pool（search/confirmation/holdout、disjoint、
holdout単一接触）。future split 4/8（`valid_future_split`）。
**ranker判定はboundary ID単位holdout**。noise floor未校正instance
（maze@3000等）のverdictはPROVISIONAL — room A/A校正をC6前に完了。

---

## 17. 停止条件

campaign全体（親§11継承 + Rev 2追加）:

- R1bで96/96受領書（production 110）が再現しない → runnerを疑い、修正不能なら
  campaign停止。
- R2/R3でbest-fixed headroomなし → room selector軸KILL（NMSDP26の主経路閉鎖。
  G1/G2以降の一般化ノードは起票しない）。
- C5がholdout boundaryで相関を再現しない → 「online利用不能」で該当generator閉鎖。

個別:

- M-1独立再現失敗 → maze C8系KILL。
- G1 capture費用がroom窓の1%超で縮小不能 → digest-only形へ縮退
  （boundary保持を諦めmismatch検出のみ）。
- C9 EPIBT分離RSS超過 → EPIBTをclone対象外化して続行。
- SA / racing / orientation / budget realloc / dynamic admission / FW再構築の
  各族は親§11の条件をそのまま使う。

---

## 18. リスク台帳

| リスク | 根拠 | 緩和 |
|---|---|---|
| 既存A0Race核との重複実装 | Rev 1がこれをやりかけた | R1c/G2は既存構造体の拡張のみ。並立ledger禁止を§9に明文化 |
| dp_fork内でのfinal tasks模擬 | `stage_plan` はprefixのみ計算 | 三層分割（§5）。層B以外でfinal_tasksを産出するコードを書かない |
| 239を勝たせる評価器バグ | 239=既知負例 | R2較正チェック: 239がholdout勝者なら判定無効 |
| 別boundary/再生成sourceの誤結合 | Outcomeにjoin鍵が無かった | R1c: boundary_digest + installed_prefix_digest + complete_matrix検証 |
| inert AB arm | `run_anneal_exec` はLORR_ANNEAL_EXEC=onでのみ実行 | §12.5: 両腕generator固定ON + expect文字列に明記 |
| 実測downsideのオンライン使用 | 未来情報 | C5: 予測downside + abstention。実測はoffline検証のみ |
| hash値の数値特徴量化 | 順序に意味なし | §9/§11: digestはequality join専用 |
| cached knobの窓毎変更 | getenv初回cache | C7: 明示quota引数。live wall-ms導出禁止 |
| 丸ごとcherry-pickによる汚染 | `6c035e4` 14files/1188行/CMake | M-1: 3点のみ最小差分移植 + rovnou/testsで書き直し |
| byte一致要求の過剰適用 | wall-bounded + maze非決定受領書 | R0: byte一致はfixtureとa0_fixed_work twinのみ。他はsemantic receipt + A/A分布 |
| 新knobの無音inert | bench.sh -e 必須（2026-06-11事故） | 各ノードowner prerequisite + engagement smoke |
| governance逸脱（scripts/一括knob/tests置き場） | AGENTS.md hard rules | §2: tools/nmsdp26/、rovnou/tests/、1ノード1knob |
| boundary/future/seed混同 | Rev 1の§2.3 | §1 taxonomy + boundary単位holdout |
| co-tenant時間汚染 | 過去のA/B汚染受領書 | R1b: twin決定性 + A/A byte一致 + pgrep |
| boot濃縮の偽有意 | 1000t偽有意受領書 | R3: boundaryはtick<200除外。効果は3000t |

---

## 19. Rev 2 改訂ログ（レビュー指摘 → 対応）

| # | 指摘 | 照合 | 対応 |
|---|---|---|---|
| B1 | baseline古い / A0Race WIPと重複 | CONFIRMED（現HEAD `21b22b1` でコミット済みまで確認） | baseline更新。§0.1に核の全資産を固定。C2/C3/C4を既存核の拡張へ全面差替（R1c/G2/§10） |
| B2 | `run_trial()` はfinal tasksを計算できない | CONFIRMED（`executor_stage_kernel.h:25-46`） | C3を三層分割（§5）。閉ループ模擬実装を撤回。層B=tools/の実Simulator runner |
| B3 | candidate 239はnegative control | CONFIRMED（`active.md:110-115`、`kNegativeControlSourceId=239`） | §0.2受領書化。R0でRESULT.md/archive digest固定。seed3 TSV格下げ。R2に較正チェック |
| B4 | 集約SummaryではC4行列を計算不能 / Outcomeにjoin鍵なし | CONFIRMED（`a0_fixed_boundary_race.h:44-51`） | R1c: candidate-level join schemaを既存Outcomeへ追加 + complete_matrix検証強化。並立ledger廃止 |
| B5 | C1のcapture位置に値が無い / immutabilityとboundary_id不備 | CONFIRMED（`post_setup_*` は `:5754` 以降、snapshotは `run_anneal_exec` 内） | §8: capture点を `:3843-3848` へ。private+accessor。boundary_id=combined digest |
| B6 | governance衝突（knob一括/scripts/tests置き場/Makefile） | CONFIRMED（`AGENTS.md:16-27`） | P0一括を廃止し各ノードowner prerequisiteへ分割。tools/nmsdp26/。rovnou/tests/ auto-discovery。knobs_banner.h |
| B7 | C6 armがinert / 実測downside条件は未来情報 | CONFIRMED（`anneal_exec.h:40-47`、dispatch `:5957`） | §12.5両腕generator固定ON。§11予測downside+abstention |
| H1 | seed種別の混同 / C5はboundary holdout | 妥当 | §1 taxonomy新設。§11/§16.3でboundary ID単位holdout |
| H2 | 64-bit hashの数値特徴量化 | 妥当 | §9/§11: equality join専用へ限定 |
| H3 | cached ITERSは窓毎変更不可 / wall-ms由来quotaは非決定 | 妥当 | §13: 明示quota引数 + 受領書カウンタのみ |
| H4 | `6c035e4` 丸ごとcherry-pick不可 | 妥当 | §14.1: 3点最小差分移植 + テスト書き直し |
| H5 | byte一致はwall-bounded plannerに過剰 | 妥当（maze非決定受領書とも整合） | §4-4: fixture/twin限定 + semantic receipt + A/A分布 |

---

## 20. 親計画から引き継ぐ不変条項（要約）

1. 1 node = 1 mechanism。RED先行。default-OFF。per-map pin。global default禁止。
2. 新knobはfour-point契約。engagement assert（banner+カウンタ）は必要条件であって
   十分条件でない。
3. 効果判定は同一binary `lorrh ab` / ABBA / 95% CI / sign p のみ。
4. counterは候補内部の意図でなく**executor到達**を数える。
5. trace/probe ONのscoreを効果判定に使わない。
6. framework files不可触。`rovnou` plannerへ機構を実装しない。protected pathsは
   owner経路のみ。
7. 深いsuffixは書き戻さない。task fileを読まない。
8. 過去のKILL/NULLは削除しない。再開は「異なるshapeを明記した新node」としてのみ
   （親計画§6の再開台帳に従う）。
