# rovnou 実装計画 V5 - V4 批判レビューと 2x 検証プログラム

## 位置づけ

本書は `IMPLEMENTATION_PLAN_V4.md` をレビューした上で置き換える正本である。
V4 は履歴として変更しない。V5 は「2x を約束する設計書」ではなく、同一バイナリの
`lorrh ab` で **dp_fork 比 2x を証明または棄却するための実装契約**である。

対象はまず large-open / game / orz クラスとする。warehouse、room、maze を含む全 map で
一律 2x という主張は、現時点の実測と leaderboard の双方に反する。最終提出は map ごとの
portfolio とし、rovnou が勝たない map は dp_fork を維持する。

不変条件:

- 人間が map、機構、ship を決める。worker は 1 node につき 1 変更だけ実装する。
- 新機構は 1 gate、default-OFF、four-point、TDD RED -> GREEN とする。
- incumbent OFF は action bytes、banner、map pin の 3 面で不変とする。
- 効果主張は `lorrh ab` のみ。同一バイナリ、ABBA、両 arm `--expect` を必須とする。
- trace-on run から性能値を読まない。trace は因果分類、untraced A/B は効果判定にだけ使う。
- counter は horizon-wide intent ではなく executor に渡った step-0 action を数える。
- protected path は worker が変更しない。必要な配線は owner task として先に完了させる。

---

## 1. V4 レビュー評決

### 1.1 Critical findings

#### C1. `K x rate` の単位が壊れている

V4:11-15 は dp_fork の `0.31 tasks/tick` を 1 体あたり rate として扱い、
`3000 x 0.25 / (1200 x 0.31) = 2.02` と計算している。しかし `0.31` は fleet 全体の
throughput であり、per-agent rate ではない。正しい定義は次である。

```text
T(K) = completed_tasks / episode_ticks
q(K) = completed_tasks / executed_active_agent_ticks
T(K) = mean_executed_active_agents x q(K)
```

dp_fork の公称点を `T(1200)=0.31` と置くなら、
`q(1200)=0.31/1200=2.58e-4 tasks/active-agent-tick` である。K=3000 で 2x にする条件は
`q(3000) >= 2*0.31/3000 = 2.07e-4` であり、「rate 0.25」ではない。
V4 の 2x 中心式は次元解析を通らないため、その式から柱 A-D の成立性は導けない。

#### C2. 2x の acceptance が定義されていない

V4:20-24 は map ごとに「可/不可」を分ける一方、V4:22 は orz クラスだけを 2x 主戦場とし、
V4:100 は提出ゲートへ直結している。単一 map 2x、official suite 合計 2x、score 2x、
tasks/wall-second 2x のどれを指すかが固定されていない。これでは達成も棄却もできない。

#### C3. 最初の K-ladder が既知に壊れた proxy を再利用する

V4:82 の `orz-proxy_3600` は、実 task pair の複製による task-2x-dup artifact と
PIBT depth clip の交絡が既知である。`project_orz_root_cause_final.md:34-36` は、今後の proxy は
real task pair を bootstrap-resample せよと明記している。V4 の G2X-0 は、最初のコンパスを
既知に不正な計器へ依存させている。

#### C4. supply を改善すれば高 K throughput が上がる、という因果が未証明

V4:41-45 と V4:90-94 は `supply_ratio >= 90%` を fleet unlock の入口にしている。しかし既存の
supply counter は route が executor に届いた量ではなく、budget 内で search が完了した量である。
さらに `project_centre_little_decomposition.md:75-90` は現行 gap の直接証拠を path commitment と
executor 到達 move% に置いている。supply 90% は必要条件になり得るが、2x の十分条件でも
高 K admission の compass でもない。

#### C5. 反証済みの K*/regional admission を前提を変えただけで再提案している

V4:51-54 の柱 C は supply と portal p95 を加えた admission だが、park-in-place K* は e2e KILL、
regional ramp metering は engaging arm で neutral-to-negative、dynamic fleet も orz で NULL である。
再開に必要なのは「新しい信号」ではなく、parked agent の物理、task ownership、executor 到達量を
変える新機構の証拠である。V4 はそれを示していない。

#### C6. 柱 D は worker の所有境界を越える

V4:56-58 の task stealing / scheduler dynamic selection は `src/TaskScheduler.cpp` の変更を要求する。
同ファイルは protected path であり、worker は変更できない。また scheduler 軸は map 条件付きで
大部分が閉じている。これは rovnou planner node ではなく、必要なら人間が別 campaign として
承認する scheduler-track task である。

#### C7. 現在の portal backend では柱 A/B/flow を合成できない

V4 は portal skeleton、lattice、priced routing を同じ基盤として扱う。しかし現行
`GoalHeuristic::portal_active()` は congestion、region price、LaneField のいずれかが有効なら false
になる (`rovnou/fast/goal_heuristic.h:100-103`)。現在の portal memory win と flow/lane routing win は
同時に使える設計ではない。統一 cost backend なしに V4 の統合見積は成立しない。

#### C8. hard rules に適合する node 分解がない

V4 は lattice knob だけを名指しし、skeleton、admission、scheduler の master gate、banner、
`KNOB_MAP`、docker `-e`、unset/on/off test を列挙していない。柱単位は複数機構を含み、
`1 task = 1 change` にも適合しない。protected な `verify_knobs.py` と `bench.sh` を誰が配線するかも
未定義である。

#### C9. benchmark protocol が現在の harness contract と一致しない

V4:5、V4:82、V4:88-100 は独自の `3000t x 8` / `5000t x 3->8` を使うが、現 contract は
T1s=1000/3000、T1h=5000+slope、T2=official table を分離する。さらに効果主張は
`lorrh ab` に限定されたが、knowledge index 上は H0 完了、H1 の A/A calibration が先頭である。
H1 と noise floor が未完なら G2X-0 を開始してはいけない。

### 1.2 Major findings

- V4:48 の「容量の構造的倍化」は未実証である。NMS の +42% は transfer evidence であり、2x の証明ではない。
- V4:35 の portal は per-goal memory を小さくしたのであって goal 数への線形性を消していない。
- V4:91 の `wall neutral` は CPU、p99 deadline、timeout、RSS の上限を定義していない。
- V4:113 の「数百 build x 1.5ms /8」は region-pair 数、goal churn、cache invalidation を上限化していない。
- V4:103-105 は V3 を参照するだけで、master plan 自体が node を再現できない。
- V4:145-146 の根拠台帳は artifact path、binary stamp、seed、horizon を持たず監査不能である。
- `rovnou/maps.yaml:31-44` のコメントは最新の warehouse +22.2% 構成を反映しておらず、code comment を baseline 台帳に使えない。
- `src/MAPFPlanner.cpp:47-117,596-915` に episode state、routing、control、telemetry が集中し、
  1 node の diff が独立しにくい。V4 はこの ownership debt を扱っていない。

### 1.3 V4 から維持するもの

- 2x を K と q の積として分解する発想。ただし単位を修正する。
- large-open / orz を主戦場とし、room/warehouse に一律 2x を要求しない判断。
- portal gate kernel、flow-in-distance、corridor lane、deadline、EXEC_COMPAT、fork-join determinism。
- K-ladder で throughput knee が右へ動くかを見る考え。ただし honest fixture と executor counter を使う。
- kill criterion を実装前に登録し、長尺 slope を終値と併読する規律。

---

## 2. 2x の性能契約

### 2.1 Primary metric

seed `s` の同一 instance、同一 horizon について:

```text
A_s = dp_fork numTaskFinished
B_s = rovnou numTaskFinished
D2_s = B_s - 2*A_s
```

large-open 2x PASS は次をすべて満たすこととする。

1. `mean(D2_s) > 0`。
2. `D2` の paired 95% CI lower bound > 0。
3. exact two-sided sign test `p <= 0.10`。
4. 同一バイナリ、ABBA、両 arm の banner `--expect` が一致。
5. timeout、planner error、invalid action が A より増えない。
6. T1h の後半 throughput、moved、EXEC-STOP、empty-queue、RSS slope が非悪化。

現在の lorrh が `B - 2A` verdict を持たない場合、harness owner が protected な stats/CLI に
`baseline_multiplier=2` を追加し、golden test を通すまで「2x 達成」を宣言しない。

### 2.2 Diagnostic metrics

`K_configured` や horizon-wide planned moves を使わず、executor に渡った値だけを使う。

```text
K_exec(t) = step-0 action row を executor に渡した active agent 数
q_exec    = completed_tasks / sum_t K_exec(t)
move_exec = executor に渡した step-0 FW 数 / active agent-step
```

K-ladder の目的は、各 node 後に `T(K)` の最大値と knee が右へ動いたかを測ることである。
高い configured cap 自体は成功ではない。

### 2.3 Portfolio metric

最終候補は map ごとに `{dp_fork, accepted rovnou node}` の良い方を pin する。

- local goal: large-open official instance で 2.1 PASS。
- portfolio goal: T2 の per-instance median task 合計が dp_fork portfolio の 2x 以上。
- safety: どの map も accepted pin が dp_fork を下回らない。勝たない map は dp_fork のまま。

portfolio 2x は headroom の大きい map の寄与で達成してよい。全 map 個別 2x とは主張しない。

---

## 3. Campaign preconditions

コード機構を作る前に次を満たす。

### G0-A: harness readiness

- `lorrh ab` が H1 の A/A calibration 済み noise floor を使う。
- `B - 2A` paired verdict が golden test で固定される。
- T1s/T1h/T2 の状態遷移と protected diff lint が動作する。
- 未達なら owner task を起票し、worker は performance node を開始しない。

### G0-B: honest large-fleet fixture

- `orz-proxy_3600` の task 複製版を判定に使わない。
- official/real task pairs を seed 固定で bootstrap-resample し、agent 数だけを変える。
- task length、pickup/drop distribution、duplicate rate、unreachable rate を元 instance と照合する。
- fixture 作成は protected `example_problems/**` の owner task とする。
- fixture hash、generator hash、seed、binary stamp を ledger に記帳する。

### G0-C: baseline freeze

同じ binary で次を再測定し、古い code comment を baseline に使わない。

- dp_fork current portfolio。
- rovnou current best: portal、flow、lanes、deadline、EXEC_COMPAT の map別 arm。
- `K in {current pin, next rung, full fleet}` の最小 ladder。
- trace OFF の tasks、T/q、timeout、RSS、slope。

exit は「どの K で、どの executor 到達損失が増え、T(K) が崩れるか」を ledger row で説明できること。

---

## 4. 目標アーキテクチャ

新アーキテクチャの中心は「4本柱の一括建設」ではなく、persistent route と executor-native
step-0 decision を一つの episode owner が管理する小さな pipeline である。

```text
EnvSnapshot
  -> RovnouSession::plan(immutable snapshot)
     -> RouteBookSnapshot      persistent route/cursor/version
     -> RoutingCostSnapshot    one immutable edge-cost view per plan call
     -> JointStepPlanner       cell PIBT + executor-compatible projection
     -> ExecutedStepLedger     only step-0 actions handed to executor
  -> Plan actions
```

### 4.1 Ownership

- `RovnouSession` が episode mutable state の単一 writer になる。
- `EpisodeConfig`、static topology、per-call cost は immutable value として渡す。
- worker thread は agent-indexed scratch だけを所有し、固定順 reduction する。
- `src/MAPFPlanner.cpp` は snapshot、session call、action handoff だけに縮める。
- behavior-neutral extraction は独立 node とし、性能機構と同じ diff に入れない。

### 4.2 継承する validated substrate

- iterative PIBT work bound。
- exact portal gate kernel。
- flow cost は distance field 内に入れる。
- corridor map の lane field。
- field-work deadline と degradation ladder。
- EXEC_COMPAT step-0 contract。
- deterministic fork-join。

### 4.3 明示的に建てないもの

- park-in-place K* / online admission controller。
- regional scalar Phi / regional ramp metering。
- scheduler task stealing。別 owner campaign の承認なしには触らない。
- full `(loc,ori)` one-action solver、deep commit window、within-run SA、best-of-N racing。
- supply ratio だけを gate にした fleet unlock。

---

## 5. 実装 DAG

各 ID は独立 lorrh node であり、1 node に複数 ID を入れない。

```text
R0 session extraction (behavior neutral)
 -> P1 faithful soft path score
    -> P2 repair ordering
       -> P3 priced route generation
 -> M0 high-K executed-loss ledger
    -> [largest causal loss only]
       A route-book supply
       B alternating lattice probe
       C executor-head coordination
       D PIBT work-bound correction
 -> K0 static K ladder / pin only
 -> I0 existing-WIN composition (no new code)
 -> T1h -> T2 -> per-map pin
```

### R0: session extraction

目的: `src/MAPFPlanner.cpp` の rovnou state/pipeline を `rovnou/adapters/` の単一 session owner へ移す。

- 新しい性能 gate は作らない。既存 gate の意味を変えない。
- RED: OFF action hash、current rovnou golden replay、two-run determinism、config freeze。
- GREEN: action bytes、counter JSON、banner が extraction 前後で一致。
- kill: 1 byte でも変われば revert。性能改善を理由に差分を許容しない。

### P1: faithful soft path score

V3 S-1a を最優先に戻す。dp_fork 忠実形 `d2p(c) + togo(c)` を current goal/flow distance と
別 arm で直接比較する。waypoint goal replacement は使わない。

- gate: `LORR_ROVNOU_PATH_SCORE`、default OFF。
- RED unit: exact gp values、stay symmetry、cursor-forward-only、no-path fallback。
- RED integration: OFF hash、unset/on/off、same path version across calls、executor-safe action replay。
- mechanism exit: route survival >=5 calls、deviation <=20%、executed move% 非悪化。
- effect exit: lorrh T1s WIN on target map。trace run の score は読まない。
- kill: 2個目の設計 node までに task WIN が無ければ path-score family を seal。

### P2: deviation-ranked repair

P1 が mechanism と T1s の双方で生存した場合だけ開始する。

- missing/stale/deviation を別 bucket とし、deviation 降順で bounded repair する。
- 1 call の repair cap は knob とし、全 agent rebuild を禁止する。
- counter は「repair route が次の executor step で使われた agent 数」を追加する。
- exit: used-repair / built-repair が上がり、P1 に対して lorrh WIN。
- kill: supply CPU 増に対して used-repair が増えない、または tasks NULL/KILL。

### P3: priced route generation

P2 が WIN の場合だけ、route build が current immutable `RoutingCostSnapshot` を読むようにする。

- lane/flow/portal の mode 判定を route build と joint step で共有する。
- price は edge cost 内にだけ入り、step-only brake penalty を禁止する。
- portal + flow/lane の合成はこの node で初めて実装し、現行の相互排他を解消する。
- exit: route cost conservation、strict descent、OFF hash、P2 比 lorrh WIN。
- kill: cache invalidation または field build が p99 deadline/timeout を悪化させる。

### M0: high-K executed-loss ledger

behavior を変えない diagnostic node。Kごとに step-0 opportunity を次へ排他的に分類する。

```text
goal_done | inactive | route_missing | pibt_work_bound | pibt_blocked
projection_turn | projection_train_demote | no_empty_head | forward_handed_off
```

- 合計が active agent-step と一致する conservation test を RED で置く。
- `forward_handed_off` は action handoff の直前で数える。
- trace OFF hash が一致すること。
- 3 seeds で同じ loss class が最大、かつ active opportunity の 20%以上なら branch entry。
- 最大 class が20%未満なら「単一機構で2x」の根拠なしとして build を止め、人間へ返す。

### A: persistent portal route book

entry: `route_missing` または route-smear/deviation が最大 loss。

- shared template は region/portal pair 単位で持つが、agent route は実 start/goal endpoint を保存する。
- local stitch は bounded、route cursor は単調、goal change で version を更新する。
- supply build ではなく、その route が step-0 decision に使われた時だけ `route_used_exec` を数える。
- first node は template/cache だけ、second node は consumption だけと分ける。
- exit: K ladder の knee が1 rung以上右へ移動し、current best 比 lorrh WIN。
- kill: supply>=90% でも route_used_exec または T(K) が動かなければ seal。

### B: alternating lattice probe

entry: `pibt_blocked` と counter-flow が最大 loss。corridor LaneField の open-map再利用ではなく、
NMS 型の全域交互方向 edge weight を独立機構として扱う。

- static O(cells)、large-open pin only、default OFF。
- hard mask を使わず全 edge の有限性と goal reachability を unit test する。
- portal backend と同じ `RoutingCostSnapshot` に統合し、別 heuristic を二重構築しない。
- mechanism gate: counter-flow handoff 低下、moves/task +10%以内、timeout/RSS非悪化。
- effect gate: T1s current-best 比 WIN。+42% を移植前提値にしない。
- kill: 2 design nodes で +5% 未満、または detour/rotation が増えて task KILL。

### C: executor-head coordination

entry: `projection_train_demote + no_empty_head` が最大 loss。

- 既に refuted された full `(loc,ori)` solver は再実装しない。
- current cell PIBT の candidate acceptance に「現在空いている head から始まる chain」を組み込み、
  executor-compatible projection 後の大量 demotion を事後処理から決定時制約へ移す。
- first node は 1-step head feasibility だけ。multi-step window は含めない。
- exit: handed-off FW 増、STOP非増、task WIN。
- kill: handed-off FW が増えても tasks が NULL、または既存 EXEC_COMPAT と同じ action hash。

### D: PIBT work-bound correction

entry: `pibt_work_bound` が active opportunity の20%以上。

- work budget の単位を root/step/call のどれにするか pure test で固定する。
- iterative stack、安全性、決定論は維持する。
- budget increase と algorithmic pruning を同じ node に入れない。
- exit: failed root が減り、p99 deadline 中立、task WIN。
- kill: work 増だけで wall/timeout が悪化、または failed root 減が executor FW に変換されない。

### K0: static K ladder and pin

A-D のいずれかが T1s WIN してから実行する。新 controller は作らない。

- honest fixture で同じ mechanism ON のまま K を静的 sweep する。
- measure: T(K)、q(K)、executed loss waterfall、timeout、RSS、slope。
- output: argmax K と 95% uncertainty。K が高いことではなく T(K) 最大を採る。
- adoption: map-class pin。global default は禁止。
- kill: knee が右へ動かない node は fleet-unlock 寄与なしとして seal。

### I0: composition

個別に WIN した既存 gate を env で組み合わせるだけで、新コードを書かない。

- pairwise interaction を current portfolio と比較する。
- `A+B` が各単体 best を下回れば複合 pin にしない。
- 2x 判定は最終構成対 dp_fork の `D2=B-2A` で行う。

---

## 6. 各 node の機械的テンプレート

実装 node の handoff は次を全て埋める。

1. objective: 1文、1機構。
2. map scope: 1 map class。
3. one gate: master env knob、default OFF。
4. four-point:
   - `EpisodeConfig` gate + `knobs_banner.h` token。
   - protected `verify_knobs.py` KNOB_MAP entry は owner が事前配線。
   - protected `bench.sh` docker `-e` は owner が事前配線。
   - unset/on/off two-arm test。
5. RED unit test。
6. RED integration/golden replay test。
7. GREEN implementation。
8. changed-code line/branch coverage >=80%。coverage が測れない node は T0 PASS にしない。
9. executor-reaching counter と conservation test。
10. pre-registered mechanism exit、effect exit、kill。
11. `lorrh eval --tier t0`、次に T1s。worker は score を stdout に出さない。
12. `git diff`、protected diff lint、hotpath lint、knob lint。
13. commit は明示 path のみ、message は `<type>: <description>`。

protected owner 配線と mechanism implementation は別 commit / 別 node にする。worker が
four-point を満たすために protected file を直接編集してはいけない。

---

## 7. Promotion ladder

### T0

- unit、integration、golden replay、off identity、determinism、coverage >=80%。
- knob lint、hotpath lint、protected diff lint。
- compile/test の成功は効果 claim ではない。

### T1s

- contract の 1000/3000 ticks、6/8 seeds。
- current accepted pin 対 candidate。同一 binary、ABBA、両 expect。
- mechanism counter が予測方向で、paired verdict が WIN の時だけ次へ。

### T1h

- 5000 ticks、2 -> 4 seeds。
- second-half throughput、move、STOP、empty queue、RSS、timeout を判定。
- short-run WIN が反転または slope 劣化なら NULL/KILL。

### T2

- official 11 instances、3-run median、box on-demand。
- per-map MIXED は portfolio 分岐し、global enable しない。
- large-open 2x は `D2`、全体は portfolio task sum で判定する。

### Ship

- accepted T2 node のみ。
- env 未設定 pin、OFF identity、explicit env override の3不変量。
- hidden eval 非退行を確認するまでは「performance gate proved」であり「full plan complete」ではない。

---

## 8. Campaign kill criteria

次のいずれかで large-open 2x campaign を停止し、到達上限を報告する。

1. honest fixture で dp_fork/rovnou とも K を上げても T(K) が増えず、q collapse の回収可能 loss が20%未満。
2. P1-P3 が path mechanism と task effect の両方で生存しない。
3. M0 の最大 loss に対応する A-D branch が2 node連続で NULL/KILL。
4. 個別 WIN を compose しても T1h best が dp_fork の1.5x未満で、残 loss ledger に次の50% headroomがない。
5. T1h で timeout、RSS、後半 slope のどれかが悪化し、degradationで回復しない。

停止時は「2x 未達」を失敗で隠さない。best verified ratio、CI、K knee、最大未回収 loss、
次に必要な ownership（planner / scheduler / executor）を ledger に残す。

---

## 9. 最初の実行順序

1. G0-A: harness owner が A/A calibration と `B-2A` verdict を完成。
2. G0-B: fixture owner が bootstrap-resampled large-fleet fixture を完成。
3. G0-C: current binary の baseline freeze。
4. R0: session extraction、behavior neutral。
5. P1: faithful soft path score。生存時だけ P2、P3。
6. M0: high-K executed-loss ledger。
7. 人間が M0 の最大 loss に対応する A/B/C/D の1 branchを選択。
8. branch node -> K0 -> I0 -> T1h -> T2。
9. `D2` PASS 後だけ per-map ship pin を提案。

この順序では、V4 のように lattice、skeleton、admission、scheduler を同時に建てない。
2x に必要な headroom が観測できない段階ではコード量を増やさない。

---

## 10. 根拠台帳

- `docs/knowledge/project_orz_root_cause_final.md:25-40`: throughput equilibrium、hidden fleet 推論、proxy artifact。
- `docs/knowledge/project_rovnou_supply_parallel.md:31-58`: supply collapse、KPI修正、fleet-cap全域負け。
- `docs/knowledge/project_rovnou_portal_kernel.md:87-110`: exact portal、memory win、long-run requirement。
- `docs/knowledge/project_rovnou_kstar_controller.md:25-50`: park-in-place controller e2e KILL。
- `docs/knowledge/project_meter_refuted.md:25-47`: regional admission neutral-to-negative。
- `docs/knowledge/project_rand_kstar_curve.md:16-35,58-75`: K knee、high-K collapse、static fieldの限界。
- `docs/knowledge/project_rovnou_flow_pricing.md:17-50`: step penalty KILL、distance-field reroute WIN。
- `docs/knowledge/project_rovnou_warehouse_flow_amortised.md:11-48`: cadence+budget+parallel prewarm WIN。
- `docs/knowledge/project_centre_little_decomposition.md:62-90`: executed move gap と path commitment。
- `docs/knowledge/project_nms2024_archive_audit.md:14-65`: transfer evidence と P0 null の境界。
- `AGENTS.md:15-32`: one-change、TDD、four-point、lorrh-only、protected path、per-map pin。
- `harness/CONTRACT.md:139-158,194-228,383-396`: stats、knob lint、T1s/T1h/T2 contract。
- `rovnou/fast/goal_heuristic.h:95-103`: portal と lane/flow/region の現行相互排他。
- `src/MAPFPlanner.cpp:47-117,596-915`: current state ownership と live pipeline。

数値を更新する場合は本文へ直接上書きせず、artifact path、binary stamp、fixture hash、seed、ticks、
`lorrh` node id をこの台帳へ追加する。
