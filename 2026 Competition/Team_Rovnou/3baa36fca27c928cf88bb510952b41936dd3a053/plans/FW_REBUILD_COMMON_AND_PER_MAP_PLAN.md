# FW再構築 実装計画 — 共通基盤とマップ別実装 (FWRB26) — Rev 2

Status: proposed, implementation not started（Rev 1はREVISE判定、本Rev 2で6 blocking + major指摘を反映）
Baseline: `a81ebb5` (budget profiler) + 検証済み07-19プロファイル
Evidence: `/private/tmp/dp_fork_budget_profile_20260719/budget_profile.json` / `budget_profile.html`
  (commit a81ebb5, binary sha256 b1f1e7b5…, c6a.8xlarge 32vCPU, GCC 11.4.0, 3000t 逐次計測)
Campaign namespace: `FWRB26`
Relation to REGIME26: `plans/PER_MAP_RUNTIME_REGIME_IMPLEMENTATION_PLAN.md` の
  **FW-0（§9）/FW-1（§10）を置換しない。C4パスとしてそのまま取り込む**（Rev 1の
  「supersedes」を撤回 — FW-1のGS byte等価要求の方が本Rev 1案より強く、正しい）。
  他ノード（Boston recall、iron tail、小マップslack）は独立に有効。

---

## 0. 確定した事実（全数検証済み、再検証不要）

### 0.1 実測（budget_profile.json、1000ms窓、300 windows）

| map | agents | FW avg | planner avg | FW比率 | guide_path p95 | CPU | regime | guide supply |
|---|---|---|---|---|---|---|---|---|
| bos_600 | 600 (cap∞) | 765.7ms | 838.9ms | 91.3% | 879.7ms | 1.0 core | frank-wolfe-bound | 100% |
| orz_1800 | 1800 (cap1200) | 771.5ms | 927.2ms | 83.2% | 878.5ms | 1.0 core | frank-wolfe-bound | 90.28% |
| fulfill_2500 | 2500 (cap6000) | 618.9ms | 816.6ms | 75.8% | 878.8ms | 1.0 core | frank-wolfe-bound | 87.46% |
| maze/random/room/room_syn | — | 1.3〜68.4ms | 窓の0.3〜7.8% | — | — | 1.0 core | headroom | 100% |
| ironmini_2000 | 2000 | 24.5ms | 926.0ms | 2.6% | 880.0ms | **25.6 core** | guide-astar-bound | 2.69% |

- CPU計は多コアを読める（ironmini 25.6 core）。3マップの1.0 coreは本物の単一コア律速。
- p95の算術は完全閉包: `1000 − PLANNER_TIMELIMIT_TOLERANCE(10) − MIN_PIBT_TIME(100) −
  TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE(10) = 880ms`
  （`default_planner/const.h` + `src/dp_fork/planner.cpp:4341`）。
- `FW wall / active_n`（bos 1.28 / orz 0.64 / fulfill 0.25 ms）は**proxy指標**。
  attempted/展開数のカウンタが載るC0完了までは「per-agent実測」と呼ばない（Rev 2訂正）。

### 0.2 コード構造（現行 = 逐次Gauss–Seidel、Rev 2で意味論を訂正）

- **実行順は guide A* → Frank–Wolfe**（planner.cpp:629 guide phase → :674-678 FW）。
  guideが先に走り、直列版guideループは**最初のupdate_traj失敗でbreak**して残agentを
  捨てる（planner.cpp:652-658）。orz supply 90.28%の犯人は「FWの締め出し」ではなく
  guide phase内部の失敗様式である可能性が高い（C0で失敗理由を層別する）。
- guide/FWの窓内分割は**窓開始時に決まる**: `guide_astar_end_time` は
  `guide_share`（`LORR_GUIDE_SHARE`、orzはpin=80）による予算比、`fw_end_time` は
  予算全体（static_guidance.h:180-230）。**FWの余り時間が自動的にguideへ流れる
  経路は存在しない**。
- `frank_wolfe()`（flow.cpp:762）: deviation順に remove_traj（共有flowから減算）→
  flow込みA*（`update_traj` :888、`lns.flow`ライブ参照）→ add_traj → 変化時
  Dist2Path再構築。agent Bの入力はagent Aのcommit結果（逐次座標降下）。
- **flowは有向辺カウント**: `flow[prev_cell].d[direction]`
  （flow.cpp:425-434 `subtract_traj_from_flow`）。セル集合では表現不能（同一セル
  別方向・同一辺の複数回通過・cycle multiplicity）。
- **fw_keep の実意味（Rev 1の誤りを訂正）**: `DeadlinePolicy.skip_frank_wolfe` は
  **常にfalse**（static_guidance.h:222-227「the loop is also the fleet guide-path
  repair mechanism」）。FWループを止めるのは `FWRealloc` のみ（planner.cpp:4361）。
  `fw_keep` が制御するのは **live pricing**（static_guidance.h:232-241）:
  - `fw_keep=on`（live_pricing on）: A*は live flow + λ·base の合成を読む
  - `fw_keep=off`（static active時 live_pricing off）: FWループは走るがA*は
    **static baseのみ**を読む（pure-static）
  以後、本計画ではこの軸を **live_pricing** と呼び、FW実行制御と区別する。
- デフォルト構成 `fw=on / fw_ms=-1 / fw_replan_cap=0（全件）/ LORR_FW_PASSES=1 /
  fw_cap=on（<5%変化率 or passes上限で打切）` ⇒ 正味「全active agentの1 full pass」。
- Jacobi（flow.cpp:437-542）の3欠陥:
  (a) agent試行ごとに全map flowコピー（:480）
  (b) goalハッシュ1024バケツmutexがA*全体を包む（:487-494）
  (c) stale snapshot上のcandidateを**再検証なしで**逐次commit（:510-540）
  なお `(void)lns.heuristics[goal]`（:452-457）は**map entryを作るだけ**で
  tableの完全構築は保証しない。
- **ms-cap受領書**（flow.cpp:56-58）: FWの時間打切は 2026-06-26 本番 −32%
  （fulfill −50% / bos −20% / orz −16%）。不完全なflow場は出荷不可。
  切るなら「時間」でなく「対象agent集合」（fw_replan_capは決定的、map_config.h:135-138）。
- **静的artifactのloader検査は不十分**（static_guidance.h:411-467）:
  magic/rows/cols/cells/endian/body checksumのみ。**障害物配置digestがなく、同寸法の
  別マップを誤ロード可能。active_bucketは読むだけで実環境と照合しない**（:461）。

### 0.3 既に存在する資産（車輪の再発明禁止 / 第6原則）

| 資産 | 場所 | 提供するもの |
|---|---|---|
| StaticGuide (GGO-G1) | `src/dp_fork/static_guidance.h` | .wベイク/ダンプ（`[GUIDE_BAKE]`）、ロード、λ合成読み（`flow_at_lambda`、live±λ·base）、**live_pricing切替（fw_keep）**、per-map StaticPin、`base_flow_store()`（eval上書き対策済） |
| guide/FW予算分割 | static_guidance.h:157-230 | `guide_share`による窓開始時の予算比分割（**C5の時間移譲はこの既存機構で行う**） |
| FW_Metric / replan順序 | flow.cpp:396-423 | deviation → last_replan_t → rand の決定的順序付け |
| fw_replan_cap | flow.cpp:78 / map_config.h:138 | 決定的top-K再計画（per-map pin可能） |
| Jacobi骨格 | flow.cpp:437-604 | per-thread MemoryPool、batch分割、逐次commit、run統計 |
| FWLOG | flow.cpp:121,:839-851 | attempted / succeeded / skipped_empty / changed / passes |
| FWRealloc | `src/dp_fork/fw_realloc.h` | FW全停止→restart-racing移譲の実験アーム |
| REGIME26 FW-0/FW-1 | PER_MAP…PLAN.md §9-10 | speculative並列の可換性受領書 + **tile version検証・逐次再実行・GS byte等価**の設計（C4はこれを実装する） |
| GGO 3-way split規律 | docs/GGO_G1_IMPL.md:165付近 | train/validation/hold-out完全disjoint seed、hold-out単一接触 |
| 既存テスト | `tests/fw_jacobi_test.cpp`, `fw_replan_cap_test.cpp`, `fw_multistart_test.cpp`, `parallel_guide_flow_snapshot_test.cpp` | 拡張先 |

### 0.4 Code-Archive 実物確認（アーキテクチャの参照点）

- **No Man's Sky**: `THREADS=32`、default planner無効、PIBTS+annealing、
  共通deadlineでbest-of-32採用（online FW = 0ms）。
- **Kitty Knight**: TrafficFlow OFF時wppl_plannerビルド、`TimeLimiter(time_limit−50ms)`。
- SYSU-LCIS / RAPID詳細は**未検証**（根拠に使わない）。
- 共通形: 静的・前処理済guidance + online予算ほぼ全部を並列anytime精錬。
- 注意: 我々はFW場が現にスコアを担う（fw OFF系 −44〜−50%受領書）。移植すべきは
  「FWを消す」でなく「毎窓全件逐次をやめる」。

### 0.5 profiler自身の導出policy（budget_profile.html）

bos/orz/fulfill: `astar=hold / flow=optimize-first / sa=hold`。本計画と整合。

---

## 1. ハードルール（全フェーズ共通、違反したらそのノードはやり直し）

1. **default-OFF + per-map pin**。global default変更禁止。
2. **engagement assert**: 新knobはbanner/`--expect`/カウンタで「届いた」受領書。
   engagement=必要条件であって十分条件でない。
3. **検証はログとカウンタに対して**。frozen-binary、採用は登録済みremote verdict
   （`lorrh ab`、両arm `--expect`、ledger記録）。**生の`make remote-*`単発は判定に使わない**。
4. **seed規律（Rev 2追加）**: search seeds（λ/K/α選択用）/ confirmation seeds（採用判定）/
   final hold-out seeds を**完全disjoint**にする（GGO_G1_IMPL.md:165の3-way split規律に従う。
   同じ8 seedで選んで同じ8 seedで判定する選択バイアスを禁止）。全マップ3000 ticks明示、
   bos/orz/fulfill=effect対象、maze/random/room/room_syn/iron系=A/A sentinel固定。
5. **map規模の構造をwindowごとに構築/コピーしない**（受領書: local−0.9%→remote−68.3%）。
6. **不完全なflow場をexecutorに渡さない**（ms-cap受領書）。時間打切knobは追加しない。
7. **eval制約**: `default_planner/*`はevalがpristine上書き。提出前に
   `cmake -DBUILD_TESTS=ON` + GCC 11.4確認。
8. **governance（Rev 2追加）**: `Makefile` / `scripts/bench.sh` / `scripts/verify_knobs.py` /
   `tests/*_guard_test.sh` / `harness/**` は **write_deny**
   （harness/configs/protected_paths.yaml）。workerは書けない。これらへの変更は
   **P0のowner作業**として切り出す。**1 node = 1 mechanism**。
9. framework files不可触。scheduler側はL1 TaskSchedulerのみ。
10. hot path（`flow_at`系はnode展開ごと）にgetenv・ロック・hash lookupを足す時は
    micro-bench先行（前例: getenv散布でiron −52%）。
11. 並列コードはTSan + 固定seed決定性テスト必須。
12. **task fileを読むのは反則**（owner裁定済）。C1aのベイク入力はAPIがrevealする情報と
    公開map geometryのみから合成する。

---

## 2. 共通基盤（Common Foundation）

依存DAG（Rev 2改訂、レビュー推奨形を採用）:

```
P0  owner governance / four-point / lorrh登録
 |
C0  behavior-neutral telemetry + observer-effect gate
 |
C1a static artifact契約（digest/provenance/合法データ源/3-way split）
 |
C1b static + live pricing（fw_keep=on）中立ゲート
 |
C2  mandatory rebuild + 正規化residual queue
 |
C3  有向辺カウントoverlay（microbench先行）
 |
FW-0 可換性受領書（REGIME26 §9そのまま）
 |
C4  ordered speculative GS（REGIME26 FW-1: tile version + 逐次再実行 + byte等価）
 |
C5  決定的operation-budgetガバナ
 |
consumer gate（guide第二pass/再分割 or 検証済みanytime消費者）
 |
per-map disjoint confirmation ABBA（§3）
```

### P0. owner governance wiring（新設、owner所有、コード変更なし）

worker着工前にownerが行う登録作業。これが無い限りC0以降は実行不能。

- 新knobの**全列挙**とfour-point登録: `LORR_FW_RESIDUAL` / `LORR_FW_JACOBI_VALIDATE` /
  `LORR_FW_GOVERNOR`（Rev 1の「新knobは作らない」記述は虚偽だったので撤回。
  作るknobはこの3本のみと宣言し、verify_knobs.py側はownerが更新）。
- dp_fork新テストの正式登録経路（Makefile/CMakeLists両方、ownerが配線。
  孤児テスト受領書があるため登録diffを受領書にする）。
- `lorrh` ノード定義（1 node = 1 mechanism で C0〜C5を分割登録）、
  ledger記録先、instance registry照合。
- 判定プロトコルの固定: `lorrh ab` + 両arm `--expect` + 3000t + §1-4のseed pool。

### C0. FW計測基盤 + observer-effect gate（挙動変更ゼロを証明付きで）

追加カウンタ（すべて`LORR_FW_LOG`系OFF時に**計測でゼロコストを証明**）:
- dp_fork側A*の展開ノード数・per-attempt µs
- Jacobi: flow-copy bytes、goal-lock待ちµs、stale-reject数
- pass前後の`flow_sumsq`差分（**governor入力用の補助指標**。§C4の通り
  A*意味論の保存証明には使わない）
- **guide失敗の層別（Rev 2追加、C5の前提）**: guide phaseの
  required/attempted/succeeded、失敗理由（deadline到達 vs 探索失敗）、
  first-failure breakで捨てられた後続本数（planner.cpp:652-658）。
  orz 90.28% / fulfill 87.46%の供給不足の犯人を確定する。

observer-effect gate（Rev 2追加、出荷条件）:
- OFF時: 固定seedでdecision byte一致（trace OFF/ONのA/A）
- expansion hot-loopのmicrobench、wall差 <1%

Exit: 3マップの1-agentあたりFWコスト差を展開数×µs/展開で分解した受領書 +
guide失敗タクソノミ。kill基準: なし。

### C1a. static artifact契約（C1ベイク着工前の前提）

現loader（static_guidance.h:411-467）の不足を埋める契約を先に定義・実装する:

- **map digest**: 障害物配置のFNV digest（`env.map`のwalkable bitmap）をヘッダに追加
  （format versionをW001→W002へ。W001は読込拒否でなく明示エラー文言）。
  同寸法別マップの誤ロードを構造的に排除。
- **active_bucket一致検査**: 読むだけ（:461）から、ロード時に
  `active_bucket(env)`と不一致なら fail closed へ。
- **provenance**: 生成元commit / 生成日時 / instance signature / 生成手順IDを
  sidecar（.w.meta）に記録。filename fallback禁止（instance registry照合）。
- **合法データ源の定義**: ベイク入力は (a) 公開map geometry、(b) 自前生成task stream
  （APIのreveal規約に整合する分布）、のみ。**task fileは読まない**（ルール12）。
  hidden向けは signature dispatch（per_map_dispatch前例）で供給し、
  一致しないhidden mapではロードせずlive-onlyへfall back。
- **過学習ガード**: GGO_G1_IMPL.md:165の3-way split（train/validation/hold-out
  完全disjoint、hold-out単一接触）をベイクにも適用。
  seed/task streamへの過学習はvalidation poolで検出。

テスト（実装前にRED）: 同寸法別マップ拒否 / bucket不一致拒否 / W001明示エラー /
provenance欠落拒否。`tests/`新規1本（P0の登録経路経由）。

### C1b. static base + live pricing 中立ゲート

- **本線は全マップ `fw_keep=on`（= live_pricing on: A*が live + λ·base を読む）**。
  Rev 1の「bos/orz off起点」は fw_keep の意味を取り違えた誤りであり撤回。
- `fw_keep=off`（pure-static読み）は**比較アームのみ**（「liveのpricingに価値があるか」
  の対照実験としてだけ走らせる）。
- FWループ自体は全アームで走り続ける（skip_frank_wolfeは恒偽。止めるのは
  FWReallocだけで、本計画では使わない）。
- アーム: λ ∈ {50, 100, 200} × live_pricing {on, off対照}。search seedsで選び、
  confirmation seedsで中立以上を確認。

Exit: 3マップ各々で「base場常駐 + live_pricing on + FW現行のまま」がスコア中立以上。
kill基準: base場常駐だけで有意悪化するマップはC2以降の対象から外す（orzのchurn
受領書があるため、orzはchurnカウンタ〔窓あたりtraj変更agent数〕をExit条件に含める）。

### C2. mandatory rebuild + 正規化residual queue（全件passの廃止）

Rev 2改訂: 固定K={64,…}はhidden scaleと必須再計画を扱えないため撤回。構造は

```
work = all mandatory invalidations            # 上限なし。切ってはならない
     + top K_optional deviation agents        # K_optional = ceil(α·active_n)
```

- **mandatory** = goal変更・traj無効化agent（guide phaseの対象集合と同期）。
  Kで切らない。mandatoryだけで窓が溢れる窓はfull-pass相当として全部処理。
- **K_optional** はαで正規化（α sweep: {2.5%, 5%, 10%, 20%}。local/hiddenの
  規模差に自動追従）。
- **fairness/age**: 最大未再計画window数 W_max を仕様化（どのagentも
  W_max窓以内に必ず一度はdeviation再評価される。stale-path恒久放置の禁止）。
- 順序は既存FW_Metric（deviation→last_replan_t→rand）で決定的。
  knobは `LORR_FW_RESIDUAL`（default OFF、P0で登録済）。
- FWLOGに `mandatory_n / optional_n / starved_agents(>W_max)` を追加。

計測ゲート: 対象を全件→mandatory+K件に絞った時、FW時間が attempted数に
線形追従すること（しなければmetric更新/heuristic warmの固定費が犯人 ⇒ 先に潰す）。

Exit: 各マップでα sweepの中に「FW時間 ≤ 200ms かつ confirmation seedsで中立以上、
starved_agents=0」の点が存在。kill基準: 全αで有意悪化 ⇒ そのマップは
全件均衡化が必要という受領書。

### C3. 有向辺カウントoverlay（Jacobiのメモリ帯域欠陥の除去）

Rev 2改訂: overlayの単位は**セルではなく有向辺**。

- データ構造: `(prev_cell, direction) → delta_count` の**sparse multiset**
  （自trajの減算分。同一辺複数回通過はcountで表現）。実装は
  「小さいopen-addressing hash（key=(cell<<2)|dir）+ count」を想定し、
  microbenchで flat配列オフセット案と比較。
- 合成読み: `snapshot[cell].d[dir] − overlay.count(cell,dir)`（λ·baseはその外側の
  既存`flow_at_lambda`合成のまま）。
- **microbench先行（ルール10）**: 「全コピー1回+素の読み」vs「コピーゼロ+overlay読み」
  をbos/fulfillの実traj長分布で比較、A*が>10%遅くなるなら縮退案
  （agentごと差分適用済みsnapshotをbatch冒頭に1回だけ作る）、それも駄目なら
  C3破棄（C4はコピー版のままでも成立）。
- **heuristic tableの扱い（Rev 2改訂）**: 「全goal tableの完全pre-warm」は
  **要件にしない**（dense table大量構築の爆発を再現するため禁止）。
  許すのは (a) entry逐次作成 + goal単位lockの**区間縮小**（A*全体でなく
  table growth部分のみ）、(b) tableのimmutable snapshot化、(c) 競合時の
  exact speculative rerun（C4へ委譲）、のいずれかのみ。

テスト（実装前にRED、`tests/fw_jacobi_test.cpp`拡張）:
- **同一セルから異なる方向へ出る2辺**を含むtraj
- **同一有向辺を2回通る**traj（cycle/revisit multiplicity）
- overlay合成読みがコピー版とbyte一致のflow値を返す等価性
- TSan clean + 固定seed決定性

Exit: per-attemptコストからflow-copy bytes項が消え、スレッドスケーリングが
帯域でなくA*計算律速になる受領書。

### FW-0. 可換性受領書（REGIME26 §9をそのまま実行）

C4着工の前提。内容・受領書要件はREGIME26 §9の定義に従う（本計画で再定義しない）。

### C4. ordered speculative GS（= REGIME26 FW-1。Rev 1のvalidate案を撤回）

Rev 1の「candidate/incumbentをlive flow上で比較しflow_sumsq非悪化を不変条件にする」
案は**自己混雑バイアスで数学的に誤り**のため撤回:
- 現在のflow Fにはincumbent自身 x_old が含まれる。逐次FWは除去してから探索する。
  正しい差分は ΔΦ = Φ(F − x_old + x_new) − Φ(F)。同一F上の比較はincumbentにだけ
  自己混雑が乗る。
- `flow_sumsq`は有向辺カウント二乗和のみで、A*実コスト（λ·base、対向流、
  頂点項）を含まず、非悪化は意味論保存の証明にならない。

採用する設計は**REGIME26 FW-1そのもの**:
- tile versionの検証、競合candidateはcurrent flow上で**逐次再実行**、
  結果は逐次Gauss–Seidelと**byte一致**（FW-1 §10の受領書要件・
  「≥60% speculative commit率」等の閾値もFW-1の定義に従う）。
- uncommitted speculative結果の部分適用禁止（FW-1:402）。
- 近似Jacobi（stale commit容認）は**env-only probe armとしてのみ**残す:
  意味論保存を主張せず、採否は最終throughput ABBAのみで判定
  （knob `LORR_FW_JACOBI_VALIDATE` はこのprobeの退避スイッチ。P0登録済）。

テスト: byte等価テスト（固定seed、逐次版とspeculative版のtraj/flow完全一致）を
実装前にREDで用意。TSan必須。

Exit/kill: FW-1の定義に従う。8スレッドで壁時計半減しなければAmdahl受領書を
添えてC4を閉じ、C1+C2+C5で戦う（「並列化は主レバーでない」は想定内。
executor軸5回KILLの教訓）。

### C5. 決定的operation-budgetガバナ + consumer gate

Rev 2改訂: 停止判定は壁時計でなく**決定的な操作数単位**で行う
（時間閾値はマシン差で非決定になり、byte等価テストとABBAを壊す）。

- 停止条件: 「直近passの changed率 < 閾値」（既存fw_cap形）+
  「Δflow_sumsq/attempt < 閾値」（C0カウンタ。**補助指標として**使う —
  意味論保存の証明でなく停止ヒューリスティクスなのでflow_sumsqで足りる）。
  いずれも attempted数・changed数という決定的カウンタのみで判定。
  knob `LORR_FW_GOVERNOR`（default OFF、P0登録済）。
- **consumer gate（Rev 2追加）**: 解放予算の受け手は事前に検証された消費者に限る。
  1. **guide供給の回復**: 現行実行順（guide→FW）では「FWの余りをguideへ渡す」は
     不成立。仕様化するのは次のいずれか:
     (a) **窓開始時の再分割** — 既存`guide_share`でguide取り分を増やす
     （orzはpin=80が既にある。C2でFW所要が縮んだ受領書を根拠にsweep）、
     (b) FW後の**第二guide pass**（新規実装、C0のguide失敗層別で
     「deadline到達が犯人」と出た場合のみ）、
     (c) 余剰の次window持ち越し。
     選択はC0の失敗タクソノミ受領書で決める。first-failure breakが犯人なら
     時間移譲では直らない（break様式の修正ノードを別途起票）。
  2. **SA/restart**: `plans/active.md:108`により**A0 probe（correlation /
     oracle-uplift / writeback / survival）全通過までclosed**。通過するまで
     C5の移譲先に数えない。
- 空回りガード: 消費者の試行数増をSolverStatsで受領書化
  （dec_fwoff −5.1%=未消費の教訓）。

Exit: 3マップで「FW操作数が減った分、検証済み消費者の仕事が増え、
confirmation seedsで中立以上」。

---

## 3. マップ別実装

**共通**: pinは`map_config.h` signature dispatch経由。maze_40 / random_400 /
room_150 / room_syn は不可触（A/A sentinel、変化=即revert）。iron系はスコープ外
（REGIME26所有。全armでironmini A/A無影響確認を出荷条件に含める）。

### 3.1 bos_600（FW 765.7ms / 91.3%、256×256開放グリッド）

- 構成: C1a/C1b（開放地形は場が定常でstatic化に最適）→ C2（α起点5%〜。
  goal変更〜911/300窓でmandatory負荷は軽い ⇒ residual本命マップ）→ C5。
- C5消費者: guide supplyは100%なので受け手はsearch層のみ。ただし
  **SA/restartはA0通過までclosed**のため、それまでbosのC5は「FW操作数の縮小」
  自体を成果物とし、予算移譲はconsumer gate通過後に第二段として起票。
- マップ固有: C0で展開数過大が出たら、bos限定のλ調整（探索を狭める）をper-map arm化。
  Manhattan recall修復はREGIME26 B系ノード所有。
- 判定: confirmation seeds paired、tasks基準1461、schedule_errors=0維持。

### 3.2 orz_1800（FW 771.5ms / 83.2%、cap1200、blocked 90.1%回廊）

- C1a/C1bは最重要かつ最危険（場の価値最大: orz +81%受領書 / churn最脆弱:
  batch-rematch −33% KILL）。**churnカウンタをExit条件に内蔵**。
- C2: α起点10%（active 1200）。第一目的はguide supply 90.28%→100%の回復だが、
  **手段はC5 consumer gateの決定に従う**（C0の失敗層別で「guide deadline到達」なら
  guide_share再分割〔既存pin80のsweep〕、「first-failure break」なら
  break様式修正ノードを別途起票 — 時間移譲では直らない）。
- 判定: confirmation seeds paired、tasks基準1164 + guide_supply_pct + churn。

### 3.3 fulfill_2500（FW 618.9ms / 75.8% + scheduler p95 490ms boot、500×140倉庫）

- ms-cap時−50%と最脆弱 ⇒ 最保守ロールアウト。C1bは本線どおり
  `fw_keep=on`（live_pricing on）で入る（Rev 1の「fulfillだけon起点」は
  意味論誤解由来の区別だったので削除 — 全マップonが本線）。
- C2: α起点20%（goal変更頻度最高: guide_paths_required 21651/300窓 ⇒
  mandatory比率が大きく、residualの絞り代は3マップ中最小の想定。
  mandatoryだけで溢れるならfull-pass縮退が正しい挙動）。
- schedulerのboot期cold BFS（tick0-190、p95 490ms正体）は**独立ノード**
  （L1 TaskScheduler warm-up、メモリゲート制約。本計画に含めない）。
- RSS 8.5GiBのためC1a base場常駐のRSS受領書必須。boot期(0-190t)層別で
  本体効果を判定（boot濃縮の偽有意受領書）。
- 判定: confirmation seeds paired、tasks基準4971 + guide_supply_pct + RSS。

### 3.4 pin表（最終形の想定、すべて受領書後にのみ書く）

| map | C1b (λ / live_pricing) | C2 (α) | C5消費者（gate通過が前提） | 触らない既存pin |
|---|---|---|---|---|
| bos_600 | sweepで決定 / **on本線** | 5%起点 | (gate後) search層 | — |
| orz_1800 | sweepで決定 / **on本線** | 10%起点 | guide_share再分割 or break修正 | cap1200, chain_tail_exact, guide_share80, guide_admit_fill |
| fulfill_2500 | sweepで決定 / **on本線** | 20%起点 | guide_share再分割 or break修正 | lanes, cap6000 |
| maze/random/room/room_syn | pinしない | — | — | 全既存pin維持 |
| iron系 | pinしない | — | — | 全既存pin維持（A/A確認のみ） |

live_pricing=off（pure-static）はどのマップでもpinしない。C1bの対照アーム専用。

---

## 4. 検証プロトコル（全ノード共通）

1. remote box、実行前pgrepでbox単独占有確認（co-tenant汚染受領書）。
2. 効果判定は **`lorrh ab` + 両arm `--expect` + ledger記録**（P0で配線）。
   生の`make remote-*`は開発イテレーション専用で判定に使わない。
3. seed pool: search / confirmation / hold-out 完全disjoint（§1-4）。
   全マップ3000 ticks明示。effect対象=bos/orz/fulfill、sentinel=残り5マップ固定。
4. engagement受領書（banner/カウンタ）→ 効果受領書（カウンタ）→ スコア、の3段。
5. 提出前ゲート: `cmake -DBUILD_TESTS=ON` + GCC 11.4 / default_plannerシンボル
   非依存scan / python checkbox規約。
6. コミットは明示パス指定のみ。実装は各ノードごとにクリーンworktree
   （現worktreeには他作業WIPが載っている）。

## 5. 中止基準の要約

- 各ノードのkill基準は本文中に定義。killは失敗でなく受領書（天井の確定）。
- 最短価値経路は **P0→C0→C1a→C1b→C2**（並列化なしで全件→mandatory+K件）。
  C3/FW-0/C4は第二経路で、「並列化は主レバーでない」結論も想定内。
- 本計画が丸ごと死ぬ条件: C1bとC2が3マップ全てでkill ⇒ 残る手はFW自体の
  高速化（A*展開削減、C0受領書ベース）のみ。

## 6. リスク台帳

| リスク | 根拠 | 緩和 |
|---|---|---|
| 不完全flow場で艦隊崩壊 | ms-cap −32%受領書 | mandatory無truncation + base場常駐。時間打切knob禁止 |
| **validateの自己混雑バイアス** | Rev 1欠陥（本Rev 2 §C4） | FW-1のbyte等価方式を採用。近似JacobiはABBA判定のみ |
| **同寸法別マップの誤ロード** | loader検査不足（:440-456） | C1a map digest + bucket照合 fail closed |
| hot path読み退行 | getenv散布 iron −52% | C3 microbench先行、per-callロック禁止 |
| **観測自体の退行** | Rev 1未証明（C0） | observer-effect gate（byte一致 + wall<1%） |
| map規模構造の毎窓構築 | local−0.9%→remote−68.3% | C3の目的そのもの |
| orz guide churn | batch-rematch orz −33% | C1b/C2にchurnカウンタ内蔵 |
| **seed再利用の選択バイアス** | Rev 1欠陥 | 3-way disjoint seed pool（§1-4） |
| **heuristic全warm爆発** | dense table受領書 | 全table warm禁止（C3の3択のみ） |
| proxy→true逆転 | 4例 | confirmation + hidden-scale ABBA |
| 並列race | B3受領書 | TSan + byte等価 + 決定性テスト |
| 解放予算の空回り | dec_fwoff −5.1% | C5 consumer gate + 試行数受領書 |
| governance逸脱 | protected_paths.yaml | P0でowner配線完了までworker着工禁止 |

## 7. Rev 2 改訂ログ（REVISEレビューへの対応、全指摘を現物照合済み）

| # | 指摘 | 照合結果 | 対応 |
|---|---|---|---|
| B1 | fw_keepの意味が逆（=live_pricing制御、FWループはskip恒偽） | CONFIRMED（static_guidance.h:222-241） | §0.2訂正、C1b本線を全マップon、pin表修正、名称をlive_pricingへ |
| B2 | overlayの単位はセルでなく有向辺 | CONFIRMED（flow.cpp:425-434） | C3を(prev,dir)→count multisetへ、REDテストに別方向/反復辺を明記 |
| B3 | validate比較の自己混雑バイアス + flow_sumsqの証明力不足 | CONFIRMED（数理 + flow_sumsq定義） | C4をREGIME26 FW-1（byte等価）へ差し戻し。supersedes撤回 |
| B4 | guide→FW実行順で時間移譲が未成立、SA/LNSはclosed | CONFIRMED（planner.cpp:629-678 / active.md:108） | C0にguide失敗層別追加、C5にconsumer gate新設、guide_share再分割を正規経路化 |
| B5 | artifact契約不足（digest/bucket照合/provenance/合法データ源/3-way split） | CONFIRMED（static_guidance.h:411-467 / GGO_G1_IMPL.md:165） | C1a新設 |
| B6 | protected paths違反 + knob追加の自己矛盾 | CONFIRMED（protected_paths.yaml write_deny） | P0新設、knob3本を全列挙 |
| M1 | 固定Kはhidden scale/必須再計画を扱えない | 妥当 | C2をmandatory + ceil(α·active_n) + W_max fairnessへ |
| M2 | heuristic全pre-warmは爆発リスク | CONFIRMED（:452-457はentry作成のみ） | C3で全warm禁止、3択に限定 |
| M3 | C0ゼロコスト未証明 | 妥当 | observer-effect gate追加、per-agent値をproxyと明記 |
| M4 | seed再利用バイアス | 妥当 | 3-way disjoint seed pool（§1-4、§4-3） |
