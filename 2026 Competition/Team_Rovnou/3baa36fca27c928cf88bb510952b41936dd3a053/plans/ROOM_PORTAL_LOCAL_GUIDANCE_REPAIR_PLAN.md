# ROOM PORTAL LOCAL GUIDANCE REPAIR PLAN

- 日付: 2026-07-18
- ブランチ: feat/planner-rewrite-s0a
- 対象: room-64-64-16 (42 one-wide doors, cap=100天井, DOOR/CAP-limited)
- 現状ベースライン: portal_phase anytime (LORR_ANNEAL_EXEC=on, H128/K4096/32T) は
  7-seed mean +8.14 tasks / 95%CI [−20.49, +36.78] / sign p=0.453 = **未決着**。
  formal 2-seed は 397→406 / 419→406 (mean −2)。
- 結論(前段分析のレビュー済み判定): 探索量は十分(≈29 cores, feasible 480–512/win,
  writebacks 244/251win)。欠陥は **候補空間(空間多様性ゼロ)・評価モデル(delay/TPG/
  in-flight/次タスク不在)・コミット構造(128評価/4コミット)・guidance未配線** の4系統。

> **2026-07-19 SUPERSEDED — executor service-completion preview:** 本書初版の
> 「committed 同値 + p90 改善は admissible」は誤り。ここでの p90 は fleet の
> next-errand 距離分布から選んだ replay horizon であり、実 throughput の percentile
> ではない。`worker_p95_us` も worker 実行時間であって throughput ではない。どちらも
> admission から除外した。
>
> 4-step 内の strict task/errand 改善は従来どおり即時 writeback する。deferred route
> は、公開済み in-flight queue を再実行しない next-install boundary へ snapshot を
> rebase し、candidate と同じ priority/seed で base route を使う counterfactual を
> **full available service window** まで同一 TPG staging kernel で比較する。変更は1 agent
> に限定し、(a) executor 到達 action 差、(b) selected portal の物理通過、(c) 変更 agent
> の次 errand が counterfactual より早く完了、(d) fleet milestone 非悪化、(e) door
> congestion 非悪化、の全てを満たす場合だけ lease を開く。door の
> `route_steps + overload_area` は二次順位・診断値であり、直接の service completion を
> 上書きしない。
>
> route heuristic は任意の後続 cell への Manhattan shortcut を許さず、直後の物理
> waypoint を追う。各窓では古い action 列を再生せず最新 state/TPG から4-stepを再生成し、
> base guide が detour を再現できなくても task-bound committed suffix を保持・rebaseする。
> lease 期限は `predicted next-errand completion step * max_counter + safety`。safety は
> communication window と公開 `maxDelay` の大きい方で、cap 自体にも safety を含める。
> `realized` は portal 到達ではなく実 TaskManager の task/errand 世代進行だけを数える。
> task identity 不一致・期限超過は fail-close する。
>
> 旧 local 1010-tick smoke の `proposed=1, executor_actions=3, realized=1` は
> staged preview と物理実行を混同しており、因果的 engagement 証拠として無効。
>
> **2026-07-19 R0/R1 CORRECTION — physical receipt + installed-prefix objective:**
> `Pending -> Activated` は task/generation/plan-generation が一致した GO 後の物理
> forward/turn receipt を最低1回観測した場合だけ進む。`Realized` は Activated 後の
> task/errand milestone に限定し、action 0 の自然進捗を成果へ帰属しない。
>
> SA の候補生成は長期 rollout を使用できるが、候補間の Metropolis 順位は executor
> snapshot がある場合、production と同じ stage kernel が返す4-step milestone receipt
> のみに基づく。snapshot 不在時も128-step horizonへ戻らず committed prefixへ
> fail-closed fallbackする。stuck ranking も commit windowだけから計算する。
> parallel portfolio は元から deep score で候補を枝刈りせず、全 feasible candidateを
> executor previewへ渡していた。長期 p90/final replayは候補診断値であり採否値ではない。
>
> deferred route lease は installed prefix が strict milestone gainを持つ場合だけ admissible。
> prefix同値をdeep service/portal gainだけで開く経路は閉鎖した。このため executorが
> multi-window commitmentを所有するまでは suffix-only leaseを提案しない。
>
> 旧 formal 8-seed ABBA は mean A-B=-1.25 tasks (-0.32%), 95% CI
> [-40.66,+38.16], sign p=0.7266 のNULL。R0/R1後のperformance ABBAは未実施であり、
> local build/test GREENは効果証明ではない。
>
> **2026-07-19 R2 — executor-kernel arm separation:** 旧 `anneal_exec=on`
> arm は SA prefix objective、lease、production stage kernel を同時に変更していたため、
> kernel 単独の因果比較になっていなかった。既存4点 knob `LORR_EXEC` に明示的な
> `stage` mode を追加し、`LORR_EXEC=stage` の場合だけ pure stage kernel を production
> install に使用する。unset / `LORR_EXEC=fork` は従来 staging、`default` は organizer
> executor のまま。したがって次回 ABBA は両腕で `LORR_ANNEAL_EXEC=on` を固定し、
> A=`LORR_EXEC=stage`、B=`LORR_EXEC=fork` として kernel だけを変える。
> `[Knobs] exec_stage_kernel=on|off` で arm identity を確認し、実到達は
> 終了 ledger `[EXEC_STAGE_KERNEL] calls=... accepted=... fallbacks=...` で確認する。
> この ledger は profiling/tick-dump gate より前で1回だけ出力され、通常 evidence run
> でも silent-inert にならない。`calls-accepted` は invalid result による legacy
> fallback 回数である。R2 は
> default-OFF の実験 arm であり、performance ABBA が GREEN になるまで map pin しない。
>
> **2026-07-19 R2 FORMAL ABBA — ENGAGED / PROVISIONAL UNDERPOWERED:**
> room 1000t、8-seed、同一バイナリで、
> 両腕の SA/lease/H128/K4096 を固定し A=`LORR_EXEC=stage`、
> B=`LORR_EXEC=fork` のみを変更した。mean(A-B)=+1.38 tasks
> (+0.73% vs B)、95% CI [-2.47,+5.22]、sign p=0.7266、5勝3敗で有意差なし。
> ただし room noise floor は未較正で、`lorrh verdict --uncalibrated` の正式判定は
> `PROVISIONAL UNDERPOWERED`、次段12 seedsである。したがってNULL確定とは呼ばない。
> 16 run は同一 `[BUILD] stamp=a81ebb5-20260719T033901Z`、invalid=0、planner/
> scheduler/entry timeout=0。banner は stage on/off 各8件、A全8件で
> `[EXEC_STAGE_KERNEL] calls=100 accepted=100 fallbacks=0` だったため、機構engagementは
> 完全成立した。現8-seedではproduction stage kernel単独のthroughput改善を確認できず、
> default-OFFを維持してmap pinしない。確定判定には12-seed昇格が必要。
>
> **12-seed escalation:** mean(A-B)=+1.75 tasks (+0.94% vs B)、95% CI
> [-5.25,+8.75]、sign p=0.7744、7勝5敗。24 run は同一
> `[BUILD] stamp=a81ebb5-20260719T034931Z`、stage on/off各12、A全件
> `calls=100 accepted=100 fallbacks=0`、invalid/error/timeout=0。それでもCIが0を跨ぎ、
> `lorrh verdict` は `PROVISIONAL UNDERPOWERED`、次段24 seeds。改善は未確認で
> default-OFF/map pinなしを維持する。
>
> **探索量の実測訂正:** 24論理core hostで8-seed各runのepisode平均CPUは
> A=766%、B=770% (各約7.7 core、2run合計約64% host)。plannerのSA batch内は
> `cores=14.3-15.7` の窓もあるが24 core飽和ではない。さらに `k=4096` は
> progressive経路の実候補数を表さない。固定ladderが初段を256に制限し、arena scoreで
> 順位付けせず先頭64→32へ切り、実ログは `final_full=32 pruned=224 previewed=32`。
> executor-causal selectorが比較するのは32候補だけで、51窓あたりwritebackはrunごとに
> 0-5件だった。したがって現状は単純なCPU不足より、(a) 4096設定と実候補漏斗の乖離、
> (b) 4-step task/errand milestoneの疎さ、(c) 固定candidate-id切詰めが強い制約。
>
> **再現性注意:** 12-seed昇格は先の8件へ4件追記せず全seedを再実行する。source/
> env/seed 1-8は同じだが別build stampで、前回とtasksが一致せず、paired deltaはseedに
> よって最大15 tasks変動した。
> deadline並列探索のschedule依存ノイズを含むため、seed数だけ増やす前に同一seed A/A
> repeatと候補漏斗の決定性を監査する必要がある。
>
> **2026-07-19 R3 — executor-prefix dense rank (実装済み、効果未判定):**
> 既存の default-OFF 4点 knob `LORR_ANNEAL_ADMISSION=near_commit` を、production
> stage kernel が実際に返す prefix の密な順位 arm として配線した。順位は
> task completion → early task area → errand completion → early errand area を絶対優先し、
> それらが全て同値のときだけ、未到達の current errand までの sealed guide distance、
> executor blocked slots、queue underrun、実行 forward/action 数で解く。front errand 到達後は
> 旧 goal の distance を数えず、距離だけで実 milestone を上書きしない。
>
> 同じ順位を (a) progressive の256→64→32 survivor selection と、(b) 最終4-step
> admission の双方へ使用する。`p90` arm は従来の milestone-only selector と固定ID pruning
> のままであり、off identityを保つ。snapshot/previewが無効なら新順位を使わず従来の固定
> railへ fail-closeする。`[ANNEAL_PAR]` は設定上限 `k=4096` と実生成数
> `generated=256` を分け、実 stage preview件数を `prefix_ranked`、新順位で落とした件数を
> `rank_pruned` として記録する。
>
> local room 100t seed1 smokeは同一 `[BUILD] stamp=a81ebb5-20260719T044443Z` で
> 両armともtasks=6となり、これは効果証明ではない。一方
> multi-stage ep2 は p90 armが `prefix_ranked=0 rank_pruned=0 writeback=0`、near_commit
> armが `prefix_ranked=320 rank_pruned=224 writeback=1`。後者は base/chosen milestoneが
> 同値のまま executor-reachable action 15件を変更しており、疎な4-step completionだけでは
> 起きなかった選択がproduction decision unitで発火した。root 112/112、rovnou CMake
> 45/45、knob self-test/runtime guard、本体buildはGREEN。正式な throughput 判定は同一
> binary ABBA (`near_commit` vs `p90`) 未実施で、default-OFF/map pinなしを維持する。

---

## 0. 検証済み事実台帳 (2026-07-18 検証、全て現作業ツリーの実読)

### P0-1: local guidance は配線されていない — CONFIRMED
- `GuidanceMode guidance_mode` 定義: `src/dp_fork/map_config.h:173`
- 設定: `with_local_guidance()` `src/dp_fork/map_config.h:351-353`
- 呼び出し(pin): `map_config.h:566, 590, 604, 608`
- **planner/PIBT からの参照はゼロ**(grep で src/ 全域確認)。`with_local_guidance(room)` は no-op。
- バナー `[MapConfig] room guidance=off` は `Guidance::active()`(旧 crisscross)を表示
  (`src/dp_fork/planner.cpp:2621-2622`)。guidance_mode とは別物。証拠にならない。

### P0-2: H128 は経路探索の深さではない — CONFIRMED
- `first_portal_approaches()` は各 agent の guide suffix 上の**最初の portal で break**
  (`src/dp_fork/anneal_exec.h:141-192`, break は 188 行)。
- `portal_phase_perm()` は fractional priority rank の入替のみ
  (`anneal_exec.h:199-226, 228-…`)。guide / portal / get_gp_h は不変。
- 候補生成は progressive 経路 (`planner.cpp:1661-1669`) も sequential SA 経路
  (`planner.cpp:2134-2140`) も `targeted_perturb` + `portal_phase_perm` のみ。
- 帰結: 全候補が同一 guide 場を下る = 空間多様性ゼロ。実測でも A/B の42ドア負荷
  ベクトル相関 0.991、B は safety/ADG blocked +6.69%。

### P0-3: 評価器 (arena replay) は実 executor と乖離 — CONFIRMED
- arena へコピーするのは loc/ori のみ (`planner.cpp:1484-1491`)。counter /
  current_action / delay 状態は既定値化 = in-flight 消去。
- `replay_candidate_chains` 呼び出し (`planner.cpp:1522-1524`) は delay_p を渡さず
  既定 0.0 (`tests/planner_arena/ae_calibrate.h:132-137`)。実ログは
  delay_blocked_ticks=87,467 (B, formal_seed1_B.log 末尾 PROF_COUNTER)。
- arena は NO TPG (veto/wedge のみ、`ae_calibrate.h:162-167` に明記)。実ログ
  adg_blocked_ticks=29,949。
- `FixedTaskChainSource` は task chain を一回だけ発行 (`ae_calibrate.h:110-130`)。
  完了 agent は replay 上で交通から消える → 深い suffix の混雑を過小評価。

### P0-4: 128 step 評価 / 4 step コミット — CONFIRMED
- 全窓 selected_steps=128 / commit_steps=4 (ANNEAL_PAR 行)。
- ep50: prefix 6/13→6/13, p90 48/70→52/74, final 54/76→58/80 = 改善はほぼ未コミット
  suffix。次窓の再計画で suffix は破棄される。

### P1: committed errands 悪化の採用 — **要訂正: 現コードでは再測が必要**
- 前段分析の「保護は tasks_done だけ」は**現作業ツリーに対しては誤り**。
  `anytime_admissible` (`anneal_exec.h:507-515`) は
  `task_chain_not_worse(committed)` を使い、`task_chain_better` (`482-488`) は
  tasks→errands の辞書式。**committed errands 悪化 (13→11) は現コードでは拒否される**。
- ただし ep0 ログ (prefix=0/13→0/11 採用, writebacks=1) は実在。anneal_exec.h は
  git diff HEAD 全行未コミット = **ログのバイナリ (stamp 20260717T144828Z) と現コードは
  別世代**。#1 RULE (verify against CURRENT code) の再発事例。
- 帰結: P1 は「修正済みか」を Phase 0 で再測して確定する。

### 探索量・採用の事実 — CONFIRMED
- cores 28.5–30.9 / feasible 480–512 / objective_unique 151–305。
- `accepted` は sequential SA 経路のカウンタ (`planner.cpp:2163-2171`) で、par 経路の
  採用は `anytime_best_index` → `total_writebacks` (`planner.cpp:2176-2183`)。
  ep250 で writebacks=244/251win = ほぼ毎窓採用済み。**採用不足ではない**。
- progressive は `Congestion::cong_w()==0 && !LocalPhi::enabled()` を要求
  (`planner.cpp:3257-3263`)。現アーキテクチャでは anytime と cong/phi は排他。

---

## 1. 設計原則 (既知 KILL 族の回避 — 違反する設計は書く前に棄却)

1. **PIBT 加算ペナルティ禁止**: room 渋滞レバーとして加算ペナルティ族は 3 例 KILL 済み
   (door_wait / door_rot / percell_cap 系、バナーに残骸 knob あり)。混雑・queue・方向別
   需要は **候補生成側 (portal 割当スコア) だけが読む**。PIBT の successor コストには
   一切加算しない。
2. **窓ごとの map-sized 構造禁止**: 同一バグ 3 回 (remote −68.3%)。候補ごとの guide
   再生成は不可。差し替えは **代替 door への局所 stitch (BFS/A* を cell 数上限つき)**
   に限定し、上限超過は候補を base guide へフォールバック。
3. **タスクファイル読み禁止** (owner 裁定): 評価器に未 reveal の次タスクを流す修正は
   不可。採否は executor snapshot に存在する reveal 済み task と staged window だけで
   判定し、p90 replay は候補生成診断に限定する。
4. **engagement assert 必須**: 新 knob / 新配線は banner 出力 + `LORR_EXPECT` 到達
   assert を同梱。P0-1 (未配線 no-op) はこのルール違反の実例。
5. **default-OFF + room pin のみ**: global default 変更禁止。map_config.h の room
   signature 経由で pin。
6. **テストは登録して初めて存在する**: 新テストは CMakeLists.txt / Makefile 両方に登録
   (孤児テスト 8+ の前科)。eval は BUILD_TESTS=ON でビルドされるため、提出前に
   `cmake -DBUILD_TESTS=ON` でのビルド確認必須。
7. **判定は 8-seed paired remote** (local seed noise sd≈1.9%、単発 screen 禁止)。
   frozen-binary compare、スコアでなくログフィールドで検証。
8. **rematch churn 注意**: guide path を窓ごとに揺らす変更は batch rematch KILL
   (orz −33% / iron10k −80%) の真因だった churn を再導入しうる。Phase 4 の stitch は
   「採用候補の stitch を次窓の base guide として保持」(warm-start) とセットで設計し、
   窓ごとの解体・再構築を禁止する。

---

## 2. Phase 0 — 台帳固定 (挙動変更なし、全 phase の前提)

### 目的
ログとコードの世代不一致を二度と起こさない計器と、P1 の現状確定、採用判定に必要な
telemetry を先に置く。

### 作業
- **0.1 世代一致計器**: `[BUILD]` stamp は既にある。box run スクリプト側で
  「git rev-parse HEAD + dirty flag」をログ先頭へ出す (scripts/bench.sh に1行)。
  以後の全判定はこの行があるログのみ有効とする。
- **0.2 P1 再測**: 現作業ツリー (errands 込み admission) をビルドし、room 1-seed
  1 run。全 ANNEAL 行で `prefix=` の errands が非悪化であることを grep で確認。
  - 悪化が残る場合: admission 経路のバグとして Phase 2 で修正 (テストは 0.3 で先行)。
  - 消えた場合: P1 は「未コミット修正で解消済み」と台帳へ記録。
- **0.3 admission 単体テスト (TDD、Phase 2 の RED)**:
  `tests/anneal_exec_test.cpp` へ追加 (登録済みテストなので glob 問題なし):
  - committed (0,13)→(0,11) は inadmissible
  - committed 同値 + p90 改善だけでは executor admission 不可
  - executor-reachable action 差0の候補は score に関係なく inadmissible
- **0.4 採用 telemetry (条件10)**: ANNEAL 行へ 2 フィールド追加:
  - `portal_drift_l1=` selected 候補と base の first-portal 割当ベクトルの L1 距離。
    ⚠07-18実測訂正: rank入替だけで 2-7 動く(reseed OFF対照腕で確認) =
    **DRIFT計器であり発火証拠に使用禁止**。reseed発火の受領書は
    `portal_routes=`(catalog内stitch候補数) と `portal_sel=`(勝者candidateの
    採用route数、ANNEAL_PAR行)。
  - 実到達側は既存 PROF_COUNTER + 42 door 再投影スクリプト (既存) を流用。
- ゲート: `make test` GREEN + 1 run で新フィールドが出ること。挙動変更なしなので
  A/B 不要。

## 3. Phase 1 — P0-1: guidance_mode の配線と到達証明

### 目的
`with_local_guidance()` を no-op から「planner が読む実フラグ」へ。ただしこの phase
では**制御対象を増やさない** (読めることの証明だけ)。挙動変更ゼロで着地する。

### 作業 (TDD)
- **1.1 RED**: `tests/map_config_test.cpp` へ「room config は
  `guidance_mode==kLocal`」のテスト、planner 側 accessor
  (`DPFork::guidance_mode_active()` 等) が room で kLocal を返すテスト。
- **1.2 GREEN**: planner.cpp の MapConfig 適用ブロック (2612-2622 付近) で
  `mc.guidance_mode` を planner-local state へ格納。バナーを
  `[MapConfig] room guidance=off guidance_mode=local` 形式へ拡張。
- **1.3 engagement assert**: `LORR_EXPECT=guidance_mode=local` 型の既存 expect 機構
  (scripts/verify_knobs.py) へ項目追加。
- ゲート: make test GREEN + バナー確認。スコア A/B 不要 (挙動不変)。

## 4. Phase 2 — P0-4 / P1: コミット構造と admission の整合

### 目的
「73–128 step 先の改善で採用し、4 step しか実行しない」ミスマッチを解消する。
評価 horizon の切り詰めだけでは p90 が executor に到達する保証はない。planner arena
の committed 判定も実 TPG を欠くため、採否を executor-bound preview に置き換える。

### 作業
- **2.1 executor-causal admission**: executor の最新 TPG/staged queue/system state/
  predicted state/frozen step を immutable snapshot 化。base/candidate を同一 snapshot と
  staging kernel で paired preview し、到達した task/errand completion curve の strict
  gain のみ採用する。executor 到達 action 差が0なら fail-closed で拒否。
- **2.2 horizon 切り詰め knob**: `LORR_ANNEAL_EVAL_HORIZON={full|p90|commit_mult}`
  (default full = 現挙動)。p90 は既に `p90_progressive_horizons` が計算している
  (`planner.cpp:3264-3272`) ので、`completion_curve_value` へ渡す final_ticks を
  p90_ticks に制限するだけ。score_p90 レールは既存。いずれも候補生成診断であり、
  executor admission のキーにはしない。
- **2.3 survival calibration**: 選択時の executor receipt と次 planner window で観測した
  task progress を対応付け、予測/実績の task/errand MAE を記録する。arena の replay
  MAE と混同しない。
- **2.4 A/B**: room 8-seed paired、腕 = {gate off, executor-causal gate on}。
  判定は tasks + executor receipt/survival + `portal_l1` + adg/delay blocked。
- 停止条件: gate-on の mean が負なら P0-4 は「単独では効かない」(Phase 4 の空間多様化
  が前提) と記録して Phase 3 へ。

## 5. Phase 3 — P0-3: 評価器の忠実度

### 目的
planner arena replay は候補生成の診断に降格する。採否に使う executor preview が
production executor の staging/TPG semantics と一致することを test と実走で固定する。

### 作業
- **3.1 pure staging kernel (TDD)**: wall truncate、TPG visit order、既存 staged queue、
  frozen step、window truncate を入力値だけで処理し、executor-reachable location/action
  trace を返す。TPG で落ちた goal は milestone に数えない RED を先行する。
- **3.2 immutable boundary snapshot**: executor が system/predicted states、TPG、
  staged queue、task progress を generation 付き immutable snapshot として公開する。
  planner は stale generation を採らない。初回 plan 前は snapshot 不在なので fail-closed。
- **3.3 single semantics**: gate ON の production `process_new_plan` も 3.1 の kernel を
  使用する。planner の base/candidate preview と実 Plan install の staging 意味論を
  二重実装にしない。gate OFF は従来 executor 経路を維持する。
- **3.4 paired receipt / survival**: 同一 snapshot 上で base/candidate の完了 task、
  完了 errand、完了面積を比較し、strict gain かつ reachable action 差>0のみ採用。
  次 window の実 task progress との MAE を `[ANNEAL_SURVIVAL]` に記録する。
- **3.5 A/B**: room 8-seed paired、腕 = {gate off, executor-causal gate on}。arena の
  `delay_p`/`inflight`/p90 と worker p95 は診断値であり、独立の admission arm にしない。

## 6. Phase 4 — P0-2: portal sequence の空間多様化 (本丸)

**status 07-18: 実装着地・受領書つきREAL NULL** — 8-seed paired 1000t で
mean(A−B)=+2.38 (reseed側 −1.28%)、CI [−4.75,+9.50]、全seedで発火
(portal_sel 最大21)。formal 3000t seed1 は 383→386。空間多様な候補を生成・
採用しても tasks 不応答 ⇒ 候補空間は room の拘束でない。default-OFF 維持。
残る欠陥系統は Phase 2/3 (評価器忠実度が最有力)。

### 目的
候補間で **first portal 割当そのもの** を変える。rank 入替 (現行) では 42 ドア負荷
相関 0.991 のまま = 空いているドアへ流れない。

### 設計 (KILL 族回避を織り込み済み)
- **4.1 代替 door 列挙 (窓あたり1回、map-sized 禁止)**:
  各 approach agent について、現 first portal の from_zone/to_zone と同じ zone 対を
  結ぶ door 集合 (zone adjacency は既存 zone_by_cell/door_mask から前処理で構築、
  **エピソード初期化時に1回**) から、距離順に K=3 個列挙。
- **4.2 候補生成**: 候補 index ごとに「portal 割当ベクトル」を変える
  (seed から door choice を決定的に導出)。割当スコアは queue 長 (door 5-cell 圏の
  現在占有) と方向別需要で重み付け — **読むのはここだけ、PIBT へは流さない**。
- **4.3 局所 stitch**: agent の現在地→代替 door→door 先の既存 guide 合流点までを
  局所 A* (探索 cell 上限 ~500/agent、上限超過は base guide へフォールバック)。
  stitch 結果は **candidate-local** な guide suffix override として PIBT rollout へ
  渡す (process-global trajLNS は触らない — progressive 排他制約の回避もこれで兼ねる)。
- **4.4 diversity 計器**: `portal_routes=`/`portal_sel=` 受領書 (07-18実装済)。
  **action_unique と portal_drift_l1 は多様性/発火の証拠として使用禁止**
  (action_unique 512 でも door 相関 0.991、drift_l1 は rank 入替だけで 2-7)。
- **4.5 warm-start (churn 対策、設計原則8)**: 採用候補の stitch 済み suffix を次窓の
  base guide として保持。非採用窓は base を維持 (窓ごとの解体・再構築をしない)。
- **4.6 ゲート**: guidance_mode==kLocal (Phase 1) かつ `LORR_PORTAL_RESEED=on`
  (default OFF、room pin)。engagement assert 同梱。
- **TDD**: stitch の単体テスト (合流・上限フォールバック・決定性)、代替 door 列挙の
  zone 対整合テスト。`rovnou/tests/fixtures/` の room fixture を流用可否確認、
  CMakeLists/Makefile へ登録。
- **A/B**: room 8-seed paired。一次判定 tasks、二次判定 `portal_sel`>0 かつ 42 door
  負荷相関 < 0.95 (= 空間多様化が実際に起きた証拠)。相関が動かないのに tasks が
  動いた場合は別因子を疑い採用しない (engagement ≠ 効果の前科)。

## 7. Phase 5 — candidate-local phi snapshot (条件付き)

Phase 4 が GREEN (tasks 有意 + door 相関低下) の場合のみ着手。
`LocalPhi` の process-global fields (`planner.cpp:3235-3255`) を candidate-local
immutable snapshot 化し、`progressive_anneal` の排他条件 (`planner.cpp:3262`) から
`!LocalPhi::enabled()` を外す。大工事のため着手前に独立の実装計画を提出して y/n。

---

## 8. 検証ゲート (全 phase 共通)

| ゲート | 基準 |
|---|---|
| ビルド | remote + `cmake -DBUILD_TESTS=ON` の両方 GREEN (eval はテスト込みビルド) |
| テスト | make test ALL GREEN、新テストは CMakeLists/Makefile 登録を diff で確認 |
| engagement | banner + verify_knobs.py expect。到達 assert なしの腕は無効 |
| 世代一致 | ログ先頭の rev+dirty 行と判定対象コードの一致 |
| スコア | room 8-seed paired remote (S=4 + paired stats)。単発は screen にも使わない |
| 採用条件 | tasks 改善 + 機構計器 (portal_sel / door 相関 / replay 誤差) が同方向 |
| 出荷形 | default-OFF、room signature pin のみ。他 4 マップ回帰 8-seed で無害確認 |

## 9. 非目標 (今回やらないこと)

- PIBT successor コストへの混雑加算 (KILL 族 3 例)
- 窓ごとの全 agent guide 再生成 (map-sized per window 禁止)
- 未 reveal タスクの評価器注入 (規約違反)
- H/K/threads の増加 (探索量は既に非制約と確定)
- cap sweep / door service 系の再訪 (07-16 に全 NULL 確定)

## 10. 実行順序と中断点

Phase 0 → 1 → 2 → 3 → 4 → (5)。各 phase 着地ごとにコミット (明示パス指定、
`git add -A` 禁止 — 並行セッションの WIP 巻き込み前科)。Phase 2/3 が両方 NULL でも
Phase 4 は独立に実行価値がある (欠陥系統が別のため)。Phase 4 が KILL なら
「room の anytime 系は候補空間でなく別軸 (scheduler 側等) が制約」と結論して撤退。
