# NMS と dp_fork の差分台帳・共通／マップ別実装計画

Status: C3 fixed-boundary racing core implemented; runner and production wiring not started

Campaign: `NMSDP26`
Scope: `dp_fork` production behavior only. This document does not authorize a code change.

## 0. 結論

`dp_fork` に足りないものは、単純な「A*」「SA」「32コア」「5-step macro-op」ではない。
これらの部品は、すでに全部または一部が存在する。

不足している中心は次の閉ループである。

```text
同一世代の planning boundary
  -> 実行可能な複数候補
  -> executor と同じ kernel で install prefix を評価
  -> offline final-task survival/downsideでrankerを校正
  -> frozen rankerで候補を選択
  -> executor 到達を受領
  -> 次窓以降に改善が生存したかを照合
  -> 実現改善/µs が正の consumer にだけ余り時間を配分
```

NMS は「within-run SA」「best-of-N racing」「向き込み距離」「macro-op」が普遍的に
無効ではないことを示す反例である。しかし NMS の成功は、それらを現在の
`dp_fork` の priority permutation、proxy score、長い suffix に接続すれば勝てることを
証明しない。再検証では、棄却された**方式名**ではなく、棄却時と NMS で異なる
探索単位、評価関数、実行境界、予算レジームを一つずつ分離する。

実装順の第一候補は、NMS の32 workerを移植することではない。A0ではまず、同一
boundaryの候補poolに複数futureで再現する固定候補headroomがあるかを判定する。
futureごとのhindsight winnerしか存在しない場合、それはオンラインselectorでは
利用できない。固定候補headroomが確認できた後にだけ、複数boundaryで観測可能特徴から
選ぶfrozen rankerを検証し、その後にOP5/EPIBT/SA/racingを再開する。

## 1. 文書の所有境界

この計画は、以下を置換しない。

- `plans/active.md`: 現在の owner execution order と V1/V2 判定。
- `plans/FW_REBUILD_COMMON_AND_PER_MAP_PLAN.md` (`FWRB26`): bos/orz/fulfill の
  Frank-Wolfe 再構築、ordered speculative GS、budget governor。
- `plans/PER_MAP_RUNTIME_REGIME_IMPLEMENTATION_PLAN.md` (`REGIME26`): assignment、
  Boston exact TOP-K、fulfill chain cache、FW feasibility、iron guide tail。

この文書が所有するのは、NMS と `dp_fork` の候補生成・評価・採用・実現の差分、
再検証条件、そして各マップがどの共通ノードを使うかである。

production implementation は `src/dp_fork/**` に限定する。TDD用テストは repo の
機械契約に従うが、`rovnou` planner へ機構を実装しない。framework、`default_planner`、
`harness/**`、評価スクリプト、Makefileは変更しない。

各 implementation node は必ず次を満たす。

1. 1 node = 1 mechanism。
2. RED test を先に作り、REDを実測してから実装する。
3. 新機構は default-OFF、単一 gate、per-map pin。
4. 新 knob は four-point 契約を満たす。
5. effect claim は同一 binary の `lorrh ab`、ABBA、95% CI、sign p のみ。
6. counter は候補内部の意図ではなく executor 到達を数える。
7. trace/probe ON の score を効果判定に使わない。

## 2. 証拠と確度

### 2.1 固定した入力

| 証拠 | 内容 | digest / revision |
|---|---|---|
| `nms_sample_budget_profile.html` | NMS canonical 2024 snapshot の5クラス、3000 tick、32 worker実測 | SHA-256 `28ec9b417d440c013dea8b91690337bcd3fba902b6e4ae5889397c29cce539aa` |
| `/private/tmp/dp_fork_budget_profile_20260719/budget_profile.json` | `dp_fork` 8 proxy、全て3000 tick | SHA-256 `ed7ec77833a5c4d8f43ab951224d76e9fa37e0c678c343fe34be2f2279f2660a` |
| `/private/tmp/a0_oracle_seed3_summary.tsv` | room A0 256 candidate の exact-boundary replay要約 | SHA-256 `de098f6b211a4c51c5787f81991db80c9efce052fe4d03ac38f910f762fb8946` |
| current source | `dp_fork` candidate/search/selection/writeback seams | HEAD `0670e1032cacd855863bf088bd7eaffef8bca6a7` |
| NMS source | Code-Archive canonical winner snapshot | `44950d1b61b7482b4529a9dc127fa9d220962bdc` |

ローカル `/private/tmp` の証拠は実装時に campaign artifact へ固定し、digest不一致なら
fail closed とする。この文書の数値は実測済みだが、A0の正式な効果判定は未実施である。

### 2.2 確度ラベル

- `CODE`: active source の分岐・データフローから確定。
- `MEASURED`: 上記 artifact または登録済み ABBA で確定。
- `INFERENCE`: CODE/MEASUREDからの強い推論。implementation前にprobeが必要。
- `OPEN`: まだ答えがなく、この計画の実験対象。

### 2.3 主要コードanchor

| 事実 | anchor |
|---|---|
| dp_fork guide A*の後にserial FW | `src/dp_fork/planner.cpp:502-723` |
| restart/refine/annealの順序と同一deadline | `src/dp_fork/planner.cpp:5932-5969` |
| parallel restart、SA、block/tput/tput2 | `src/dp_fork/restart_racing.h:1-450` |
| executor preview/milestone/survival観測 | `src/dp_fork/executor_causal_selection.h:89-280` |
| A0 final survival/downside comparator | `src/dp_fork/a0_oracle_probe.h:750-822` |
| NMSと同じ129個の5-step pool | `src/dp_fork/op5_pool.h:1-188` |
| EPIBT op-SAとshort commit gate | `src/dp_fork/epibt_core.h:126-223,1238-1417` |
| NMS active macrosと32 threads | Code-Archive `Solution/settings.hpp:10-61` |
| NMS 32 clone raceとargmax | Code-Archive `Solution/Planner/eplanner.cpp:21-122` |
| NMS greedy seed、deadline SA、先頭action | Code-Archive `Solution/Planner/PIBT/pibts.cpp:951-1064` |
| NMS向き込みHMとparallel build | Code-Archive `Solution/Objects/Environment/heuristic_matrix.cpp:10-97` |
| NMS OperationsMap | Code-Archive `Solution/Objects/Environment/operations_map.cpp:5-54` |

## 3. 1000ms窓の実測比較

### 3.1 dp_fork — 全8 proxy、3000 tick

単位は窓あたり平均ms。CPUはプロセス平均で、`100% = 1 core`。

| map | total | scheduler | guide A* | FW | rollout | guide supply | timeout | CPU | regime |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| maze_40 | 2.8 | 1.1 | 0.1 | 1.3 | 0.2 | 100.00% | 0 | 103% | quality-bound |
| random_400 | 58.7 | 0.9 | 6.9 | 45.2 | 1.1 | 100.00% | 0 | 108% | quality-bound |
| room_150 | 34.7 | 0.1 | 0.8 | 33.1 | 0.7 | 100.00% | 0 | 104% | quality-bound |
| room_syn | 77.8 | 0.7 | 6.0 | 68.4 | 2.7 | 100.00% | 0 | 102% | quality-bound |
| fulfill_2500 | 887.7 | 71.1 | 172.0 | 618.9 | 24.6 | 87.46% | 0 | 103% | scheduler boot + FW-bound |
| bos_600 | 842.9 | 4.0 | 46.0 | 765.7 | 26.9 | 100.00% | 0 | 100% | FW-bound |
| orz_1800 | 928.1 | 0.9 | 101.1 | 771.5 | 52.8 | 90.28% | 0 | 102% | FW-bound |
| ironmini_2000 | 926.1 | 0.2 | 857.5 | 24.5 | 37.9 | 2.69% | 20 | 2558% | guide-A*-bound |

含意は二つである。

- 小4マップは計算時間ではなく、候補と評価の知能が制約である。
- 大4マップは、NMS型探索に時間を足す前に既存律速を解く必要がある。
  bos/orz/fulfillはFW、ironはguide A*が予算を所有する。

### 3.2 NMS — canonical 32 worker、全5クラス3000 tick

| class | agents | entry avg | scheduler+handoff | seed | 32-worker race | effective cores | worker CPU中SA | tasks |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| city | 3,000 | 966.1 | 6.5 | 5.2 | 938.2 | 31.94 | 98.81% | 39,483 |
| game | 6,500 | 979.8 | 102.9 | 7.4 | 838.7 | 31.88 | 96.01% | 21,368 |
| random | 800 | 951.1 | 2.0 | 2.8 | 945.9 | 31.96 | 99.31% | 10,558 |
| sortation | 10,000 | 992.6 | 23.3 | 10.5 | 917.4 | 31.82 | 92.91% | 118,588 |
| warehouse | 10,000 | 989.6 | 22.3 | 9.9 | 919.2 | 31.82 | 96.30% | 116,247 |

NMS は固定の A*→flow→SA 時間比ではない。scheduler後、32個の独立solver cloneが
同一絶対deadlineまで走り、score最大の1個を選ぶ。active buildでは online A* と
Frank-Wolfe は無効で、起動時の向き込み HeuristicMatrix と OperationsMap を使う。

この表は「32 coreを埋めれば勝てる」を証明しない。32-way raceの入力となる
single-worker solver、129個の固定5-step operation、weighted directed distance、
push/backtrack feasibilityが一体であることを示す。

## 4. NMS の実物と dp_fork の対応

| 層 | NMS | dp_forkの現状 | 判定 |
|---|---|---|---|
| online A* | active pathでは未使用 | guide A*を毎窓実行 | 同名比較は不可 |
| online flow | active pathでは未使用 | bos/orz/fulfillの主律速 | 最大構造差 |
| distance | `(cell,orientation)` weighted reverse Dijkstraを前処理 | cell guide、ALT/lazy/dense/orient資産が混在 | 部品あり、consumerが別 |
| action atom | 129個の3–5-step oriented operation | OP5に同じ129 pool、EPIBTにmulti-action op | **欠落ではない** |
| feasibility | operation全体のvertex/edge reservation + inheritance/backtrack | OP5/EPIBT/PIBT/ExecutorStageに複数の実装 | **欠落ではないが統合未完** |
| proposal | agentのoperation割当を局所再構築 | priority permutation、OP5 refiner、EPIBT op-SA、portal route | 多数ある |
| SA | 各solver内部でdeadlineまで反復 | restart SA、anneal_exec、EPIBT op-SA、OP5 SA | **欠落ではない** |
| parallelism | 32 full independent clones、read-only substrate | parallel restart、guide_par、refine/anneal parallel | **欠落ではない** |
| selector | weighted heuristic progress最大 | block/tput/tput2、prefix milestones、A0 survival | production selector未決着 |
| execution | best macroから先頭actionのみ返却 | framework prefix、深いsuffixは切断 | 方向は一致 |
| persistence | 毎窓再生成でもNMS scoreが機能 | roomではin-window gainが次窓に生存しない | マップ依存の主ギャップ |
| scheduler | task stealing、dynamic active fleet、exact lookup | map別scheduler、generation mismatch疑い | transactionが不足 |
| budget | scheduler後の残りをraceが消費 | phase capはあるがconsumer価値と未接続 | 共通gap |

### 4.1 NMS selectorをそのまま移植できない理由

NMS scoreは `smart_dist(idle)-smart_dist(operation)` のrobot-power加重和である。
warehouse/sortationはuniform、game/randomはpriority二乗、cityはpriority線形である。
task completion、WAIT、turn、final survivalを直接数えない。

NMS実測では、SAが選んだmacroのturn率は city `2.85% -> 3.84%`、random
`6.89% -> 13.00%`、warehouse `1.25% -> 2.02%` と増える。gameだけ
`22.35% -> 22.03%` と僅かに減る。NMSの勝因を「回転最小化」と解釈できない。

一方A0の初期roomサンプルでは、同一候補でもM7改善は5回中2回、final改善は5/5。
256候補中、M7改善104、final改善40、両方14であった。M7改善群のfinal改善率
13.5%は非改善群17.1%より低い。candidate 239はfinal=29を5/5、baselineは29を
1/4だった。しかしimmutable task-chain snapshotを使った正式deterministic twinでは、
production 110 tasksに対しcandidate 239は108 tasksであった。したがって初期サンプルは
selector headroomの証明ではなく、candidate 239は今後のnegative controlとする。
残る問いは、候補poolに複数futureで勝つ固定候補が存在するかである。

## 5. dp_fork の不足点台帳

### G0. planning boundary の世代一致が共通契約になっていない — CODE/OPEN

schedule、task/errand index、plan goal、predicted start、executor residual queueが同一世代で
あることをcandidate generationからadoptionまで証明する共通value objectがない。
A0はexact snapshot digestでfail closedにできるが、room限定probeである。

不足物:

- immutable `PlanningBoundary`。
- task/errand generation、physical/planner/executor snapshot digest。
- candidateごとのboundary id。
- adoption時のboundary再検証と個別fail-closed reason。

### G1. 「何個作ったか」はあるが route-family diversity の受領書がない — CODE

restartのseed/permutation差、OP5候補数、portal route数は記録できる。しかしexecutorに
届くprefixが、cell/edge/door/task milestoneのどこで異なるかを統一的に測らない。
priority bit列の多様性は、実行経路の多様性を保証しない。

必要なのは候補数ではなく次の集合である。

```text
unique installed-prefix digest
unique directed-edge set
unique first-conflict resolution
unique task/errand milestone vector
pairwise action Hamming distance
```

### G2. final-task survival evaluator は診断用で、production選択の共通APIでない — CODE

`executor_causal_selection.h` はExecutorStage previewとsurvival観測を持ち、
`a0_oracle_probe.h` は複数trial、worst delta、downside、wins/lossesで選べる。
しかしA0はroom限定のrecord/inject probeで、通常のrestart/refine/OP5/EPIBT候補が
この評価を共通利用しない。

### G3. selector相関とoracle upliftのmap別台帳がない — MEASURED/OPEN

過去のblock/tput/tput2/robot-power/M7は、候補pool内のfinal throughput順位を安定して
再現できていない。candidate 239は正式futureで負けたため、headroomの例ではなく
negative controlである。各候補器について、次を別々に出す必要がある。
各候補器について、次を同時に出す必要がある。

- proxy rank vs final-task rank: Spearman/Kendall、top-k recall。
- proxy winnerのfinal uplift。
- future別hindsight oracleのfinal uplift。
- futureを跨ぐbest fixed candidateのfinal uplift。
- 複数boundary holdoutでのfrozen ranker uplift。
- hindsight - fixed - rankerの各gap。
- downside、worst seed、survival probability。

### G4. 候補器が同じno-worse railへ統合されていない — CODE

`run_refine_racing`、`run_restart_racing`、`run_anneal_exec`、EPIBT、OP5は異なる入口、
score、feasibility、writebackを持つ。OP5の置換形がmazeで−11.1%だったのに、
incumbent-seeded refiner形は+4.11%になった事実は、methodよりrailが支配することを示す。

### G5. budget allocator が「実現改善/µs」をconsumer契約にしていない — CODE

`episode_deadline`、guide/FW分割、phase capはある。しかし余った時間を受け取る候補器が、
そのマップでfinal survivalを改善できるかというgateと接続されていない。固定20/65/15や
「空いているからSA」は採用しない。

### G6. 読み取り専用・cloneable search substrateが統一されていない — CODE

NMSはHeuristicMatrix/OperationsMapをread-only共有し、workerはagent-sized mutable stateを
持つ。`dp_fork` はRolloutCtxを分離したが、lazy table sealing、LRU/mutex、flow snapshot、
portal catalog、traj writebackなどの所有権が候補器ごとに異なる。32 workerを先に増やすと、
memory、mutex、snapshot stalenessが主因になり得る。

### G7. candidate writeback と次窓survivalが一つの受領書で閉じていない — CODE

traj/commit writeback、ExecutorStage preview、follow-up countersは存在するが、
`selected -> staged -> executed -> survived at +1/+2/+4/+8 windows -> final tasks`
をcandidate idとboundary idでjoinする共通ledgerがない。

### G8. NMSとlocal mapの対応はproxyで、hidden scaleの採用条件がない — OPEN

city↔bos、game↔orz、warehouse/sortation↔fulfillは構造上の参照であり、同一instanceではない。
randomも800対400で密度が異なる。NMSにiron相当はない。map-class pinには、agent数、
walkable cells、blocked率、goal reuse、turn share、phase saturationを含むregistry条件が必要。

## 6. 「再提案禁止」の再開台帳

過去のKILL/NULLは削除しない。ただし永久禁止とも扱わない。NMSまたは新しいdp_fork証拠が
棄却時の前提を反証した場合、**異なるshapeを明記した新node**として再検証できる。

| 仮説族 | 過去に棄却されたshape | NMS/新証拠による反証 | 再開条件 | 再棄却条件 |
|---|---|---|---|---|
| within-run SA | priority perturbation、flat replay objective、次窓でgain消失 | NMSはoperation割当SAを全クラスで使用。OP5 refinerはmaze +4.11% | operation単位、incumbent-refine、final-survival selector、hard generation budget | single-chain oracle upliftなし、またはsurvival<0 |
| best-of-N racing | priority seed diversity + block/tput scoreはNULL | NMSは32 independent operation-SAを採用 | single-workerに正のmarginal gain、route-family diversity、selector top-k recall、read-only clone | K増加でoracle候補が増えない、またはwinner final upliftなし |
| `h(cell,ori)` | 単独orientation heuristicでfacing loss上昇 | NMSは向き込みweighted HMをmacro-op score/feasibilityに使用 | standalone置換でなくoperation evaluationの一要素、turn/length/flowを分離、map別oracle | turn減でもtasks/WAIT/supply悪化、memory/deadline超過 |
| 5-step macro-op | OP5置換形KILL、random生成爆発 | NMSの中心。dp_fork OP5 refinerはmazeで反転WIN | incumbent seed、clocked generation、completion price、no-worse rail | generationが窓を超える、oracle headroomなし |
| online flow削減 | FW-off→SA reallocはrandom −2.7% | NMSはonline FWなしで勝つが、static weighted field+operation searchを持つ | FWRB26のstatic+live中立gate後、同じconsumerを維持 | FW field除去でtasks悪化、consumerが回収不能 |
| Gauss-Seidel並列 | arbitrary Jacobi/GS batching NULL | NMSは直接反証しない | REGIME26/FWRB26のordered speculative、tile version、conflict時serial rerun、byte一致のみ | commit率/速度gate不通過 |
| deep commit | stale suffix、task churnでKILL | NMSは5-stepを評価するが実行は先頭actionのみ | **再開根拠なし**。深い評価+短いcommitを使う | depth>framework prefixは実装しない |
| supply-ratio unlock | guide供給率だけでfleetを解放 | NMSはdynamic cap+task stealing+pushable ballastを組合せる | admission、scheduler、plan generationを同一boundaryで評価 | supplyだけ改善しfinal tasks不変 |
| park/cap | static parked fleet、単純uncapがKILL | NMSはclosest-to-finishを毎窓選び、parkedをpushableにしtaskを戻す | generation-consistent dynamic admission、task return receipt、executor reach | churn/invalid schedule/queue悪化 |
| scalar regional price | additive local penalty KILL | NMSはscalar priceでなくdirected static weights | scalar再試行はしない。directed edge fieldは別族として扱う | 同じ加算形なら再開しない |

特に、NMSの存在は「dp_forkの過去のNULLが測定ミス」とは言わない。普遍命題を反証し、
探索shapeを変えた再試験を正当化する。対照腕は必ず現行incumbentである。

## 7. 共通実装計画

以下は順序付きで、各項目が独立した `lorrh` node である。前nodeがEXITを満たさなければ
後nodeを実装しない。

### C0. Evidence reconciliation receipt — behavior-neutral

目的: baseline、instance、binary、knob、3000 tick、observer effectを固定する。

成果物:

- 8 map budget receiptとNMS 5-class receiptのschema固定。
- A0 artifact digest、candidate count、accept/reject reasonの再現。
- trace OFFのfrozen binaryとtrace ONのobserver-effect比較。
- map-class registry。filename fallback禁止。

EXIT:

- 同一seedのtrace OFF A/Aが既知noise floor内。
- receiptに欠損があれば以降fail closed。

### C1. Immutable PlanningBoundary — behavior-neutral

目的: G0を解く。候補の入力を一個のimmutable valueにする。

候補フィールド:

```text
boundary_id
system_timestep
task_id[] / errand_index[] / goal_cell[]
physical_state_digest
planner_state_digest
executor_snapshot_digest
predicted_start_digest
residual_queue_digest
priority_bits_digest
guide/flow generation ids
```

実装範囲: `src/dp_fork/**` のsnapshot/admission helperとplanner wiringのみ。
framework stateはread-only snapshotする。candidateはboundaryを変更できない。

RED tests:

- task completion後のstale candidateを拒否。
- physicalは同じでもerrand indexが違えば拒否。
- residual queueだけ違う場合も拒否。
-完全一致のみaccept。

EXIT: OFF byte-identical。ONでも候補採用を変えず、mismatch理由だけを集計。

### C2. Candidate identity and route-family ledger — behavior-neutral

目的: G1/G7を解く。全候補器に共通のcandidate idを与える。

記録:

- `boundary_id, generator, seed, parent_id, candidate_id`。
- proposed/evaluable/feasible/selected/staged/executed/survived。
- installed-prefix digest、directed-edge digest、milestone vector。
- candidate pairwise diversityは集約値のみ。stdoutを増やさずartifactへ出す。

RED tests:

- priorityだけ違い同一prefixならunique=1。
- actionが違ってもexecutorが同じprefixにstageすればunique=1。
- boundaryを跨いだid joinを拒否。

EXIT: existing restart/refine/anneal/OP5/EPIBTの少なくとも1器ずつでfunnelが閉じる。

### C3. Shared Final-Survival Evaluator — diagnostic, default-OFF

目的: room限定A0の評価核をgenerator非依存にする。production adoptionはまだ変更しない。

設計:

- ExecutorStageと同じkernelでinstall可能prefixだけをreplay。
- exact boundary一致が前提。
- frozen production binaryと共通乱数で、candidateごとに同じ合法future streamを使う。
- task fileを読まず、boundaryでreveal済みのtask/errand chainだけを使う。
- racing cohortではcandidate 0をproduction incumbentとして必ず含める。これは現行A0の
  source candidate id `256` (`kProductionCandidateId`)からのcohort-local写像であり、
  raw generator candidate 0とは別物である。
- raw candidate 239をnegative controlとして必ず含め、source/cohort両idをartifactへ残す。
- comparatorはfinal-task改善確率、下側分位と最大損失、post-boundary完了曲線面積、
  candidate idの順で辞書式にする。曲線面積は両端を含む同一tick範囲で計算する。
- path length、turn、M7、flowはtie-break/diagnosticに格下げ。

単一boundaryのracing契約:

1. installed-prefixが異なる事前選定32候補を、4 calibration future streamsで評価する。
2. cohort-local production candidate 0とraw negative-control candidate 239は選定結果に
   関係なく含める。raw generator candidate 0には別のcohort idを割り当てる。
3. 上位8候補を、未使用の8 holdout future streamsで評価する。
4. M7、旧final proxy、prefix diversityは候補の事前選定にだけ使い、holdout結果で
   候補集合、順位規則、閾値を変更しない。
5. 8 holdoutはscreeningであり、効果確定は逐次CIを含む別のconfirmation gateで行う。

このracingは同一boundaryにおけるcandidate-spaceの診断である。future streamごとに
勝者を選ぶhindsight oracleは実装不能な上限であり、全futureに固定した1候補の成績と
混同しない。同一boundaryでは観測可能特徴が不変なので、futureごとに候補を変える
online rankerは構成できない。

RED tests:

- high M7/low finalよりlow M7/high finalを選ぶ。
- mean gainが正でもworst/downside gate違反を拒否。
- malformed/infeasible/mismatched candidateをfail closed。
- candidate 239がproductionより悪いfixtureでwinnerにならない。
- calibrationとholdoutのfuture idが重なればfail closed。

EXIT: candidate 239を安定して棄却し、productionより悪い候補を注入しない。同一boundaryで
future別hindsight upliftとbest fixed candidate upliftを別々に再現可能なartifactへ出す。

2026-07-20 receipt (`0670e10`): immutable task-chain snapshotのdeterminismは96/96で
PASS。同一futureでproduction 110、candidate 239は108でthroughput FAIL。96回は同一future
の再現試験であり、96独立性能標本ではない。snapshot修正は維持し、candidate 239の反復は
停止する。現行`select_oracle_candidate()`は複数trialを集約して1候補を返すため、実体は
best-fixed selectorである。per-stream hindsight、calibration/holdout分離、boundary holdout
rankerは未実装であり、名前だけを根拠にoracle receiptとして扱わない。

Local core receipt: `a0_fixed_boundary_race.h`はframework非依存・production consumerなしで、
source/cohort ID写像、4/8 future splitの非重複、完全なphysical-prefix receipt matrix、
per-stream hindsightとbest-fixedの分離、survival-first comparator、controlを予約した
32→8 calibration selectionを実装する。runtime gate、banner、runner、ranker、admissionは
まだ存在せず、production behaviorは変更しない。runner wiringは別nodeとしてfour-pointを
満たすまで着工しない。

### C4. Correlation and oracle-uplift matrix — diagnostic only

目的: generatorごと、mapごとに探索を再開する価値を判定する。

対象候補器:

- incumbent + restart permutations。
- OP5 incumbent-seeded refiner。
- EPIBT op candidates。
- portal route candidates。
- anneal_exec candidates。

計測:

```text
proxy rank correlation
top-1/top-5/top-10 final recall
per-stream hindsight oracle uplift
best fixed candidate uplift across future streams
observable-feature frozen-ranker uplift across held-out boundaries
hindsight-minus-fixed gap
fixed-minus-ranker gap
unique installed prefixes / generated candidate
final gain / evaluator_us
```

GO:

- best fixed candidateが未使用futureでもbaselineよりpaired final tasksで正。
- downside/worst gateを満たす。
- installed-prefix diversityが増える。

KILL:

- per-stream hindsight oracleにもupliftがない: generatorを閉じる。
- hindsightは勝つがbest fixed candidateが勝たない: fixed-boundaryではfuture luckだけと判定し、
  selector欠陥を主張しない。
- best fixed candidateは勝つが既存selectorが負ける: generatorを増やさずC5へ。
- evaluator costで窓を超える: trial数/窓を減らすのでなくoffline診断に留める。

### C5. Frozen Survival Ranker — diagnostic, default-OFF

目的: オフラインoracleをオンラインで利用可能な低コストrankerへ変換する。

`final_tasks` は候補選択時には未知であり、A0の実runをそのままproduction evaluatorに
できない。C3/C4のfinal-survival結果は教師ラベルであり、オンラインrankerの入力は
selection boundaryで観測可能な情報だけに限定する。

候補入力:

- ExecutorStage milestone vector。
- completed task/errand数、remaining chain、prefix-changed数。
- staged WAIT/turn/forward、queue/blocked/stuck、terminal distance。
- incumbentとの差分とroute-family id。

禁止入力:

- episode final outcome、held-out seed id、future task reveal。
- task file、wall-clock race order、候補生成後に判明する情報。

同一boundary内のfuture stream splitはrankerの汎化検証にならない。最初は小さな辞書式
ruleまたはmonotone modelとし、複数のexact boundaryをboundary id単位でsearch/holdoutへ
分割する。search splitで係数・threshold・feature schema・artifact digestを凍結し、
confirmation/holdoutでは再学習しない。

EXIT:

- held-out boundaryでbest fixed candidateのtop-k recallが事前閾値を通過。
- production候補のbaseline比downside/worstを分類できる。
- ranker costがcandidate generation予算を奪わない。
- M7単独よりfinal rank相関が改善する。

相関が再現できなければ、best-fixed headroomは「online利用不能」としてそのgeneratorを閉じる。

### C6. Prefix Admission — one generator, one map, default-OFF

目的: C4でbest-fixed-to-ranker gapが証明され、C5を通過した候補器だけproduction選択へ接続する。

最初の候補はroom A0で決める。複数generatorを同時に接続しない。

採用条件:

1. boundary一致。
2. ExecutorStage valid。
3. C5 frozen rankerでstrict survival優位。
4. downside/worst gate通過。
5. incumbentと同値ならincumbentを維持し、plateau driftを防ぐ。
6. deep suffixを書き戻さない。

受領書:

```text
evaluated -> admissible -> selected -> staged -> executed
predicted final delta -> observed +1/+2/+4/+8 -> episode final delta
```

効果gate: room 3000t 8-seed ABBA。screening 1000tはengagement確認だけ。

### C7. Value-per-microsecond Budget Consumer — default-OFF

目的: G5を解く。固定時間比を廃止し、通過済みconsumerにだけ余り時間を渡す。

入力は前窓までのfrozen receiptのみ。

```text
marginal_final_survival_candidates_per_ms
marginal_admissible_candidates_per_ms
marginal_executed_gain_per_ms
deadline miss / RSS / contention
```

禁止:

- 同じ窓のscoreを見て予算を自己増幅する非決定的制御。
- C4未通過consumerへの配分。
- FWを先に切って余り時間を作る。

最初は小マップの自然headroomだけを使う。大マップはFWRB26/REGIME26が予算を解放し、
かつC4 consumer gateを通過した後だけ接続する。

### C8. NMS-shape OP-SA revalidation — conditional

C4でOP5/EPIBT best-fixed headroomがあり、C5/C6がranker gapを閉じた場合だけ実装する。

NMSとの差分を一変更ずつ試す。

1. operation assignment mutation。priority permutationではない。
2. incumbent-seeded refiner。pipeline replacementではない。
3. completion/survival primary objective。
4. hard-clocked candidate generation。
5. first-action/framework-prefix commit。

まずsingle-chainでmarginal final gain/µsを測る。正でなければ32-wayへ進まない。

### C9. Read-only clone substrate — conditional

C8 single-chainが勝ち、memory/lock profileで並列余地が確認された場合のみ実装する。

- immutable operation table、distance rows、guide snapshotを共有。
- worker localはagent state、reservation、candidate ledgerのみ。
- lazy build、LRU mutation、traj writebackをworker hot pathから除外。
- workerはlive incumbentを変更しない。join後main threadだけがadmitする。

EXIT: 2/4/8/16/32 thread sweepで、unique installed-prefix candidates/msとbest-fixed
upliftが増え、RSSとlock waitがgate内。

### C10. 32-way race — conditional, last

C9通過後の直交レバー。NMSを理由に最初から32固定にしない。

- 同一絶対deadline。
- 独立seed、同一immutable boundary。
- single-worker bestを必ずcandidate poolに含める。
- selectorはC6と同一。
- thread数はmap-class pin。CPU数ではなくmarginal final gain/µsで決める。

KILL: 8→16→32でunique installed prefix、hindsight ceiling、best-fixed upliftのいずれも
増えない場合、最小thread数へ戻す。

## 8. マップ別実装計画

### 8.1 maze

現状: 2.8ms/窓、100% guide supply。予算ではなく品質が制約。OP5置換形は−11.1%、
incumbent-refiner形は+4.11%。within-run anneal_execはNULLだった。

順序:

1. C1/C2でgenerationとroute-family receipt。
2. C3/C4でOP5 refiner候補のhindsight ceilingとbest-fixed upliftを再測定。
3. +4.11%のOP5 refinerを現行HEAD・3000t・8seedで独立再現。
4. best-fixed headroomがある場合だけC5 rankerを作り、boundary holdout通過後にC6 maze pin。
5. single-chainの追加iterationがfinal winnerを増やす場合だけC8。

再開できる反証: OP5 refinerの既存WINとNMS operation-SA。

再開しない形: pipeline replacement、deep commit、pure turn minimization。

### 8.2 room / room_syn

現状: 34.7–77.8ms/窓、100% supply。portal reseedは発火済みNULL。A0の初期calibrationは
headroomを示唆したが、正式deterministic twinでcandidate 239はproduction比−2 tasksの
negative controlになった。M7が逆信号だった事実だけではselector headroomを証明しない。

順序:

1. C0でA0 artifactを固定。
2. C1/C2/C3を最初に検証するprimary map。
3. C4でportal/anneal/current production poolを別々に評価。
4. best fixed candidate upliftが複数boundaryで再現したらC5 room-only ranker。
5. C5 holdout通過後にC6 admissionをABBAし、勝った後だけC7で余り900ms前後を配る。

KILL:

- hindsight winnerだけ、またはseed3の一境界だけならproduction化しない。
- candidate generationを増やしてもunique installed prefixが増えなければ停止。
- cap/door penalty/portal reseedをselector修正と同時に変更しない。

### 8.3 random

現状: 58.7ms/窓、100% supply。NMS randomは32-core operation-SAの反例だが、agent数、
密度、score pinが異なる。dp_forkではFW-off→parallel diversityが−2.70%、robot-powerもNULL。

順序:

1. C1–C4で既存restart/OP5/EPIBT poolのoracle upliftを測る。
2. proxy scoreだけが悪ければC5/C6、generator自体にheadroomがなければ閉じる。
3. C8はoperation assignmentに限定。priority raceを再実装しない。
4. C10はC8 single-chain勝利後のみ。

REGIME26のAS-1は独立軸で、同時armにしない。NMS randomを根拠にFWを切らない。

### 8.4 bos

現状: 842.9ms/窓のうちFW 765.7ms、1 core。guide supplyは100%。NMS cityは
online FWなしだがstatic weighted HMとoperation-SAを持つため、単純FW-offの根拠にならない。

順序:

1. FWRB26 C0–C2とREGIME26 BO-1/AS-1が所有する律速・assignmentを先に判定。
2. C1/C2はbehavior-neutralなので併行可能。
3. FWRB26が解放した時間のconsumer候補をC4で診断。
4. oracle upliftがある場合だけC5/C6をbosへpinし、C7で予算を接続。
5. C8/C10は最後。

禁止: FWを外して未検証SAへ時間移譲、Manhattan誤診に基づく全置換、NMS cityとのtask数比較。

### 8.5 orz

現状: 928.1ms/窓、FW 771.5ms、supply 90.28%。chain-tail exactは登録済みWIN。
回廊マップでchurnに弱い。NMS gameはdynamic cap、task stealing、lattice、operation-SAを
組合せており、どれか一個の効果ではない。

順序:

1. 既存chain-tail exactをincumbentとして維持。
2. FWRB26でFW価値を保ったまま時間を解放。
3. C1/C2でtask/guide/plan generationとroute churnをjoin。
4. C4でOP/EPIBT候補のoracle upliftを測る。
5. dynamic admissionを再開する場合は、supply ratioではなくboundary-consistent
   task return + executor reachを一変更として設計する。

KILL: batch rematch型churn、supplyだけ改善、route turnover増でtasks不変。

### 8.6 fulfill

現状: scheduler p95 490msはtick 0–190のcold BFS boot。定常schedulerは約58ms。
plannerはFW 618.9ms、guide 172.0ms、supply 87.46%。dense tableをscan中にbuildする形は
1窓1割当へ退行した。

順序:

1. REGIME26 FU-1と既存scheduler枝刈り計画でbootを解く。
2. FWRB26でFW価値を保ったまま再構築。
3. C1/C2でtask reveal、assignment、goal、candidate、executorを同一generationにする。
4. scheduler/FW後に残る時間があり、C4 oracle upliftが正ならC5/C6/C7。
5. NMS warehouse型OP-SAは最後。warehouse/sortationのNMS scoreがuniformであるため、
   robot-power移植は対象外。

禁止: scan内full-table build、全goal warm、FW-off→SA、boot 1000t効果を3000t効果として引用。

### 8.7 iron

現状: guide A* 857.5ms、supply 2.69%、20 timeout、25.58 cores。NMSに同等規模・
同等距離構造の直接proxyはない。parallel guideはrace fix後に条件付きWIN実績があるが、
現計測でも既に多coreを使用している。

順序:

1. REGIME26 IR-0でprewarm/search/apply/lock/straggler tailを再分解。
2. IR-1はIR-0がserial applyを選んだ場合だけ。
3. C1/C2でguide generationとexecutor reachをjoin。
4. guide supplyを増やした候補がfinal survivalを改善するかC4で確認。
5. C8/C10は、guide backlogとtimeoutを解消し、なお計算とoracle headroomが残る場合だけ。

`(cell,orientation)`全域A*、全goal dense table、回転最小化は主計画にしない。NMS HMは
向き込みだが前処理共有・weighted graph・macro-op consumerとの組合せであり、ironへ
そのままscaleしない。

## 9. 実行DAG

```text
C0 evidence receipt
  -> C1 immutable boundary
  -> C2 candidate/route ledger
  -> C3 final-survival evaluator
  -> C4 hindsight / fixed / ranker matrix
       |-- fixed-candidate headroom -> C5 multi-boundary frozen ranker -> C6 prefix admission
       |                                               -> 3000t ABBA
       |-- generator headroom -----> C8 single-chain OP-SA revalidation
       |                                -> C9 read-only clone substrate
       |                                -> C10 thread sweep / race
       |-- hindsight only ---------> close fixed-boundary selection axis
       `-- no hindsight uplift ----> close generator on that map

FWRB26 / REGIME26 frees big-map budget
  + C4-passed consumer
  -> C7 value-per-microsecond budget allocation
```

推奨map順は `room -> maze -> random -> bos -> fulfill -> orz -> iron`。
roomはgenerator/selector分離診断、mazeはOP5 refiner反証、randomはNMS反例の近傍、
big mapsは先行律速の依存があるためである。

## 10. 検証プロトコル

### 10.1 各nodeのローカルgate

1. RED testが対象欠陥で失敗することを保存。
2. GREEN unit tests。
3. integration: real planner boundary -> candidate -> ExecutorStage。
4. E2E smoke: map registry、banner、gate off/on、funnel。
5. full test、knob lint、protected diff、`git diff --check`。

### 10.2 計測gate

- 全score判定は3000 tick。
- mechanism engagement smokeとeffect ABを分離。
- 8 seed ABBAを基本とし、search/confirmation/holdout seedを分離。
- same binary、両arm `--expect`。
- tasksを主指標とし、turn/WAIT/M7/flowは説明変数。
- deadline miss、RSS、CPU、unique installed prefix、executor reachを併記。

### 10.3 ship条件

mapごとに全て必要。

1. mechanismが発火。
2. oracleまたはproduction selectorがexecutor到達候補を改善。
3. 3000t tasksのCIが事前閾値を通過。
4. worst/downside gate通過。
5. timeout、invalid schedule/action、RSSに退行なし。
6. per-map pin。global default禁止。

## 11. 停止条件

このcampaign全体を止める条件:

- C3 evaluatorがexact boundaryで再現不能。
- C4で全候補器・全小マップのoracle upliftがゼロ。
- oracle upliftはあるがC5のonline costが窓予算を超え、低コスト近似がfinal rankを再現しない。

個別族を止める条件:

- SA: single-chain marginal final gain/µs <= 0。
- racing: thread増でunique installed prefix、hindsight ceiling、best-fixed upliftが増えない。
- orientation: turn低下がtasksまたはsupplyへ変換されない。
- budget realloc: consumerのexecuted gainが増えない。
- dynamic admission: task return/adoption churnまたはgeneration mismatchが増える。
- FW再構築: FWRB26の独自kill基準に従う。

## 12. 最終的に目指す構成

全マップ一律の `A* -> FW -> SA` ではない。

```text
Common:
  immutable boundary
  candidate identity
  executor-exact prefix evaluation
  frozen survival-ranker admission
  realized-gain budget governor

Small maps:
  current incumbent
  + proven refiner candidates
  + optional OP-SA/race only after oracle gate

bos/orz/fulfill:
  value-preserving FW rebuild
  + map scheduler/assignment fixes
  + only proven candidate consumer

iron:
  guide throughput/tail first
  + admission only after guide reaches executor and survives
```

NMSから移植すべき最上位原則は「32 threads」ではない。
**read-onlyな共有基盤上で、valid incumbentを保持し、同じ絶対deadlineまで独立改善し、
短い実行prefixだけを安全に採用する**ことである。`dp_fork` に必要なのは、その原則を
final throughputと世代一致で閉じる選択・受領基盤である。
