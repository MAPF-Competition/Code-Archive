# Atlas vs dp_fork Root-Cause Audit

Date: 2026-07-13

Status: current-code architecture audit plus remote diagnostic evidence

Decision: **Atlas の shell は維持する。ただし、scheduler の距離供給と planner の
global trajectory objective は dp_fork と同等の機構まで置換する。executor の全面
書き直し、局所価格の再訴訟、order-cut 総数の回収を次の主戦場にはしない。**

This document answers one question: why does current Atlas still fail to beat the
live `dp_fork` implementation on five of six canonical development instances?
It does not claim an official score, a current statistical verdict, or a 2x win.

## 1. Executive verdict

Atlas が `dp_fork` を超えられない主因は、現在では causalPIBT の基本形でも
executor の GO/STOP 安全性でもない。両者の最大の差は、**PIBT が読む cost-to-go
の質と、その cost-to-go を十分な fleet 規模へ締切内に供給する方法**にある。

`dp_fork` は次の一続きの機構を本番経路で使う。

1. scheduler は warm 済み goal field / ALT / Manhattan を O(1) で参照し、マップ別
   fleet cap と dispatch を使う。
2. planner は各 robot の persistent trajectory を global A* で生成する。
3. A* の目的関数には lane、opposite-flow、vertex-flow、static guidance が入る。
4. causalPIBT は単なる goal distance でなく、その trajectory への距離で cell を
   rank する。
5. executor は sparse TPG で、深い prefix の spatial order を tick ごとに保つ。

Atlas は correctness-rich な shell、cell-based causalPIBT、deep prefix、temporal
order、certification、conservation ledger まで到達した。しかし主経路では、個々の
goal distance field を独立に下る構造が中心であり、globally priced trajectory は
使っていない。さらに small/medium map の scheduler は候補ごとに oriented A* を
実行する。この二つが fleet-wide route supply と congestion shaping を制約する。

重要な反証は `ironmini` である。Atlas は同じ remote 診断で `703 vs 616` と勝つ。
したがって「Atlas shell/executor は本質的に遅く、全廃が必要」は成立しない。
open/large map では Atlas の直接場 + causalPIBT + executor が機能する。必要なのは
global rewrite ではなく、**map-class portfolio の中で dp_fork の強い planning kernel
を Atlas shell に接続すること**である。

## 2. Evidence hierarchy

### 2.1 Current remote diagnostic screen

既存の remote artifact を再利用した。新しい run は起動していない。同じ remote
上では別 session の `m0cut_v2` sweep が走っていたため、その process には触れず、
完了後に sweep が atomic rename で確定した最終 TSV を読んだ。

Remote facts at inspection time:

```text
host       ssh.almightty.org
OS         Ubuntu 22.04.5 / WSL2
compiler   GCC 11.4.0
CPU        24 logical CPUs
memory     19 GiB
ticks      3000
seed       0
```

これは evaluation **toolchain** と一致するが、documented evaluation resource
`32 CPU / 128 GiB` とは一致しない。よって以下は current-code root-cause screen で
あり、ship verdict ではない。

Artifacts:

```text
results/atlas_sweep/m0cut_v2.tsv
sha256 0353e0b37517c07a144e8a267163d89ecf129c4838f1cdb0d0c76c4cf456403c
Atlas build 38e6844-20260713T141034Z
Atlas binary sha256 e388ed5cdd9e

results/atlas_sweep/dp_fork.tsv
sha256 27e26043d545004e8620070f08cec60636f8e1cbb618dd0d4320d0c803e8bc81
dp_fork build 1e594e3-20260713T022700Z
```

`1e594e3..HEAD` で `src/dp_fork/**`, `default_planner/**`, framework dispatch files
に変更はなかったため、baseline は現在の dp_fork algorithm と整合する。ただし
build stamp と binary hash は異なる。従ってこれは same-binary A/B ではない。
さらに Atlas arm は dirty diagnostic instrumentation を含む build であり、stamp の
commit hash だけでは byte-exact source を復元できない。TSV hash と binary hash は
「観測した artifact」を固定するが、その build を ship/reproduction evidence には
昇格させない。これも current table を diagnosis に限定する理由である。

The completed Atlas artifact is mirrored under
`atlas/plans/evidence/m0cut_v2/`. Running its `verify.sh` re-derived and passed:
one binary across six maps, Atlas engagement, `eq1=eq2=1`, `eq3=1`, zero unknown
cut buckets, zero deadline overrun, and the large-map route-research engagement.
The verifier and manifest validate Atlas's internal diagnosis; they do not turn the
separately built dp_fork TSV into a same-binary effect arm.

Canonical identity hashes, dimensions, fleets, and horizons match on every row:

| key | Atlas | dp_fork | Atlas / dp_fork | diagnostic result |
|---|---:|---:|---:|---|
| fulfill-2500 | 2,946 | 4,996 | 0.590 | lose |
| random-400 | 1,855 | 2,309 | 0.803 | lose |
| maze-40 | 262 | 289 | 0.907 | near parity |
| room-150 | 223 | 368 | 0.606 | lose |
| orz-3600 | 1,088 | 1,441 | 0.755 | lose |
| ironmini-2000 | 703 | 616 | 1.141 | win |

The raw sum is `7077 / 10019 = 0.706`. This is **not** a competition score and
must not be used as a portfolio verdict: unlike instance task counts cannot be
summed without the registered normalisation and virtual-best denominators.

### 2.2 Historical same-binary ABBA

`atlas/plans/evidence/p5_remote/README.md` is older than the present Atlas code,
but it is the strongest evidence that the prior gap was real rather than arm drift:

- one binary, controller selected only by `LORR_CONTROLLER`;
- ABBA order and registered delay seeds;
- 3000 ticks;
- every Atlas correctness/deadline gate clean;
- Atlas lost every paired map, with every reported t-CI below zero.

Since then Atlas improved substantially, so the old ratios are not current ratios.
The artifact proves the direction of the historical defect, not the present effect
size. A new same-binary eight-seed run is still required for a current verdict.

### 2.3 Leaderboard context

`leaderboard_summary.md` identifies the submitted incumbent profile as rank 7,
score `5.326`; the leader is `9.957`. The leader remains `1.43x-2.88x` ahead of
the incumbent on the listed instances. Therefore the campaign has two separate
thresholds:

1. Atlas must first reach and statistically beat current dp_fork.
2. Only then can a strict `2x dp_fork` campaign be credible.

Current evidence does not support skipping threshold 1.

## 3. Measurement infrastructure finding

The root Makefile already has the right general primitives:

- `remote-push` records source provenance before rsync (`Makefile:282-301`);
- `remote-build` builds through the remote bench path (`Makefile:303-305`);
- `remote-ab` requires two explicit engagement expectations and uses the paired
  harness (`Makefile:448-458`);
- `remote-status` exposes running jobs (`Makefile:579-581`).

However, `harness/configs/engines.yaml:49-61` still says Atlas is unlinked and maps
it to the read-only `LORR_ATLAS_TAX` probe. That is stale. Atlas is linked into the
normal binary by `CMakeLists.txt:152-166,193-201`, and the framework entries dispatch
through `LORR_CONTROLLER=atlas`.

Consequences:

- the sanctioned lorrh engine registry cannot currently run a valid Atlas effect arm;
- custom Atlas sweeps provide diagnostics, but do not replace registered same-binary
  ABBA, A/A calibration, `--expect`, and run-owned artifacts;
- updating the protected harness registry is an owner action and must precede any
  new full-stack ship claim.

This is a measurement blocker, not the algorithmic cause of Atlas's lower tasks.

## 4. Problem-derived requirements

The dual-timescale problem fixes the architecture boundary:

- scheduler chooses valid unopened work and may change it only before pickup;
- planner owns spatial paths and their intended temporal order;
- executor may re-time via GO/STOP but may not reroute;
- one high-level action needs multiple execution ticks;
- delays can force mid-action STOP;
- planning is periodic and deadline bounded.

From these rules, a high-throughput stack needs:

1. cheap fleet-wide assignment prices;
2. persistent spatial routes long enough to cover a planning window;
3. a global route objective that prevents thousands of individually shortest paths
   from sharing the same bottleneck;
4. temporal order that survives planner/executor decoupling and delay;
5. per-map scale control and deterministic parallelism;
6. ledgers that distinguish intent, accepted prefix, staged motion, GO/STOP, and
   completed motion.

Atlas is strongest on 4 and 6. dp_fork is currently stronger on 1, 2, 3, and 5.

## 5. Scheduler comparison

### 5.1 dp_fork

The live implementation uses a cheap distance interface before matching:

- `src/TaskScheduler.cpp:108-118`: `fast_dist` reads a warmed goal heuristic and
  uses ALT/Manhattan fallbacks;
- the custom scheduler computes task-chain costs from this service rather than
  running one full oriented route per candidate;
- `src/dp_fork/map_config.h:353-493` pins scheduler/planner policies by topology;
- room uses an active fleet cap of 100 (`map_config.h:404-410`);
- orz uses cap 1200 plus guide admission/share (`map_config.h:437-446`);
- random uses static guide `rand_64.w` with lambda 43 (`map_config.h:411-423`);
- iron enables deterministic parallel guide generation (`map_config.h:461-490`).

The unopened-task reassignment mechanism is real:
`src/TaskScheduler.cpp:223-333` filters tasks with `idx_next_loc == 0`, builds a
Hungarian subproblem, requires strict total gain, and applies released/taken tasks
transactionally. It is not universal: the fulfill default-scheduler path returns
before this custom refinement. Therefore it explains a particular scheduler arm,
not the whole dp_fork advantage.

### 5.2 Atlas

`atlas/schedule/greedy_scheduler.cpp:233-353`:

1. preserves opened assignments;
2. scans all available tasks for each free robot;
3. takes a Manhattan top-K;
4. evaluates each retained pair with `chain_eta`;
5. unless `cheap_candidate_price` is enabled, that path calls an oriented A* on
   every cache miss (`greedy_scheduler.cpp:35-105`).

In the inspected remote arm, `atlas_cheap_price=off` on fulfill, random, maze, and
room; it is on only for orz and iron. The planner summaries accumulated millions of
candidate evaluations and tens to hundreds of millions of A* expansions. The work
is deadline-safe, but deadline safety does not make it an effective fleet-wide
pricing service: it simply stops after serving a bounded subset.

Atlas also implements transactional unopened-task reassignment, but the registered
maze arm was engaged and statistically NULL. It remains default-OFF. Reassignment
is therefore not the next global lever.

### 5.3 Scheduler verdict

The immediate parity target is not a more elaborate matcher. It is **reference-
equivalent distance supply**:

- O(1) field lookup on field-sized maps;
- ALT/portal/guide lower bounds on large maps;
- no exact oriented A* in the candidate hot loop;
- map-class fleet caps tested as isolated arms;
- exact candidate recall and assignment legality fixtures.

Only after scheduler-isolation proves residual assignment regret should auction,
SA, or broader reassignment be reopened.

## 6. Planner comparison

### 6.1 The common part: cell-based causalPIBT

The large early Atlas defect has already been fixed. Both planners now:

- rank neighboring cells plus the current cell;
- reserve the desired cell while rotation is derived from that choice;
- block the chain root's origin to prevent a rotation cycle;
- use causal push/vacate recursion and a forward-cell preference.

Atlas implements this shape in `atlas/joint/pibt.cpp:135-270`; dp_fork implements
it in `src/dp_fork/pibt.cpp:141-235`. Rewriting causalPIBT again is not justified
by current evidence.

### 6.2 The decisive difference: what PIBT is descending

dp_fork does not normally ask each agent to greedily descend an independent raw
goal field:

- `src/dp_fork/pibt.cpp:92-126` ranks a cell by distance to the agent's guide
  trajectory when one exists;
- `src/dp_fork/search.cpp:62-369` builds that trajectory with a global A*;
- lane cost enters the A* g-cost (`search.cpp:128-145,220-235`);
- opposite-direction and vertex flow enter the objective
  (`search.cpp:273-307`);
- `default_planner/search_node.h:111-132` orders nodes by
  `op_flow + all_vertex_flow + f`;
- `src/dp_fork/planner.cpp:456-708` refreshes required guide paths and runs the
  Frank-Wolfe flow loop;
- `planner.cpp:2402-2413` rolls causalPIBT over those guides.

Atlas ranks against `GoalDistance`, or optionally against its own `RouteGuide`
(`atlas/joint/pibt.cpp:203-247`). In the current remote arm:

```text
atlas_guide_all=off
atlas_price=0
lanes enabled only for fulfill
```

Thus most Atlas decisions descend independent per-goal fields. Atlas has tested
route-following variants and dynamic local price variants, but the registered
results do not establish a replacement for dp_fork's full global trajectory
objective: guide-everywhere variants regressed, P3 head-on price was NULL, and the
raw crowd term was harmful. Those results rule out the tested implementations;
they do not prove that globally priced trajectory guidance is unnecessary.

### 6.3 Planner verdict

The next planner node must be a **trajectory service**, not another one-step PIBT
tie-breaker:

- persistent per-agent path identity;
- global A* cost containing the applicable lane/static/flow terms;
- deterministic versioned snapshots;
- causalPIBT ranks cells by distance to the accepted trajectory;
- Atlas executor receives only the resulting action rows and temporal hints;
- per-map pin; iron may keep the current direct-field path.

The first exit is dp_fork parity under planner isolation, not a 2x full-stack claim.

## 7. Executor comparison

dp_fork stages up to the communication-derived window and records forward-cell
visit order in a sparse TPG (`default_planner/default_executor.cpp:146-280`). At
each tick, a forward action receives GO only when its agent is first in the target
cell's TPG queue (`default_executor.cpp:1042-1081`). This makes deep prefix safe
without placing planner W actions in the staged motion queue.

Atlas now has the equivalent architectural responsibilities through deep action
prefixes, `TemporalOrder`, per-tick certification, and `ExecutionRuntime` ledgers.
The current fulfill diagnostic closes:

```text
published 1,893,331
staged    1,338,890
completed 1,326,488
in_queue       1,321
eq1=1, eq2=1
```

Once a motion is staged, almost all of it completes. The large reduction occurs
before staging, where temporal order trims incompatible/overlong promises. The
cut ledger also shows that total `order_cut` is not recoverable headroom.

Therefore an executor rewrite is not the primary next node. Executor changes need
a recorded-plan isolation arm proving that dp_fork's executor completes more of
the **same** spatial plan. Without that evidence, changes risk optimizing a layer
that already closes its conservation equations.

## 8. What the current logs say

### 8.1 Exclusive Atlas M0 ownership

| map | productive | starved | contended | turning | no_route | reading |
|---|---:|---:|---:|---:|---:|---|
| fulfill | .454 | .174 | .133 | .101 | .009 | route/order supply and bottlenecks |
| random | .505 | .150 | .068 | .155 | .000 | global path shape missing |
| maze | .523 | .116 | .049 | .167 | .011 | closest to parity |
| room | .236 | .260 | .179 | .176 | .000 | fleet saturation and route supply |
| orz | .433 | .176 | .127 | .102 | .105 | large-map route supply failure |
| iron | .762 | .013 | .015 | .012 | .161 | open-map motion succeeds |

The pattern is diagnostic, not a causal regression: Atlas wins where productive
share is high and contention/starvation are low; it loses where route supply and
shared bottlenecks dominate. Iron's `no_route` label coexists with a win, so that
counter must not be read alone. The exclusive ledger must be interpreted jointly.

### 8.2 order_cut is not the missing 30%

| map | cut motions | oversupply | legitimate contention | no-supply blocker |
|---|---:|---:|---:|---:|
| fulfill | 529,474 | 178,081 | 311,855 | 28,964 |
| random | 76,217 | 32,121 | 39,274 | 3,700 |
| maze | 6,165 | 3,429 | 2,543 | 101 |
| room | 33,923 | 11,663 | 17,314 | 3,617 |
| orz | 618,116 | 251,274 | 327,490 | 21,185 |
| iron | 335,958 | 323,656 | 11,717 | 535 |

Most cut motion is either more prefix than the window can execute, or a legitimate
temporal conflict. The potentially recoverable no-supply bucket is only about
`0.1%-10.9%` of cut motions depending on map. Persistent RouteStore work may still
help a specific class, but total rejection/order-cut cannot be presented as its
headroom.

### 8.3 Large-map route research is expensive

Current orz diagnostic:

```text
cut route lookup miss rate   0.9976
other route lookup miss rate 0.7796
other A* expansions          677,037,723
```

Current iron diagnostic:

```text
cut route lookup miss rate   1.0000
other route lookup miss rate 1.0000
other A* expansions          571,427,291
```

Iron tolerates this because the map is open and productive motion is high; orz does
not. This is why one global large-map policy is wrong. orz needs topology-aware
guide/ALT/portal supply and fleet shaping; iron can retain the direct-field path and
use parallel guide generation only where it increases accepted supply.

## 9. Map-by-map root cause and next isolated arm

| map class | current diagnosis | next isolated arm | do not start with |
|---|---|---|---|
| fulfill | Atlas lanes engage, but starved+contended remains 29.7%; dp_fork has full guide/FW plus wide lane coverage | Atlas shell + dp-equivalent trajectory objective; scheduler distance isolation | more local lane penalties or executor rewrite |
| random | static guide/FW/local phi exist in dp_fork; Atlas uses raw field descent | static-guidance/global-trajectory parity | head-on/crowd price replay |
| maze | already 0.907; dp has measured rot-rank and soft lanes | planner isolation, then exact missing guide term | unopened-task reassignment (engaged NULL) |
| room | Atlas productive only .243, starved .249, contended .181; dp caps fleet at 100 | fleet-cap factorial plus scheduler O(1) price | room lane claim; prior single-run result was noise/retracted |
| orz | no_route .106, starved .175, route miss about 98-100%; dp uses ALT, cap 1200, guide share | ALT/portal route service plus cap factorial | per-goal full-map dynamic price |
| iron | Atlas already wins 1.14x | preserve current arm; test changes for non-regression | replacing it globally with warehouse policy |

## 10. Rejected or insufficient explanations

The following are not supported as global root causes:

- **"Atlas causalPIBT is still action-ranked."** Fixed; both are cell-based.
- **"Executor drops most staged motion."** Current ledgers refute this.
- **"TPG alone produces the gain."** Prior factorial showed TPG alone NULL; it is
  a prerequisite that makes deep prefix safe.
- **"All order_cut can be recovered."** The cut ledger refutes this.
- **"Unopened reassignment is the missing global lever."** Atlas maze arm was
  engaged NULL; dp_fork uses it only on selected scheduler routes.
- **"Head-on/crowd local price is the missing flow."** Head-on was NULL; crowd was
  harmful. dp_fork's price is part of a full trajectory objective, not equivalent
  to the tested Atlas local field price.
- **"CPU parallelism alone closes the gap."** It can accelerate independent guide
  construction, but cannot repair the wrong objective or assignment prices.
- **"SA/LNS will compensate."** No current loss ledger assigns sufficient
  headroom to it; it should not precede route/scheduler parity.
- **"Atlas must be discarded."** Iron win and executor closure refute this.

Also retracted and forbidden as evidence:

- the old equation `2.91x = 1.73x * 1.68x`;
- the old inference that Atlas selected tasks `1.8x` farther from output replay;
- room's old lane gain attribution without `lane_alt=1`;
- any comparison using guessed/fallback instance names.

## 11. Revised implementation sequence

### R0: repair the comparison path

Owner-scoped protected changes:

1. update `harness/configs/engines.yaml` to the live Atlas controller gate;
2. register the exact Atlas banner token and `--expect` contract;
3. ensure bench environment passthrough for all four-point Atlas knobs;
4. use `atlas/tools/instances.tsv` as the only canonical resolver;
5. run same-binary A/A calibration and eight-seed ABBA on a resource profile that
   is either evaluation-identical or explicitly named as a separate key.

Exit: the harness can reject a silently inactive Atlas arm, different binary,
different instance hash, different resource key, or dirty provenance.

### R1: build hybrid component-isolation adapters

Development-only, never submission fallback:

1. fixed accepted assignments + starts + residuals + delays, Atlas planner vs
   dp_fork planner, both through Atlas executor;
2. fixed spatial plans + delays, Atlas executor vs dp_fork executor;
3. fixed planner/executor, Atlas scheduler vs dp_fork scheduler.

Exit: each scheduler/planner/executor delta has a paired task verdict and the same
input identity. Internal counters may explain a result but cannot select the winner.

### R2: scheduler distance-service parity

One mechanism, default-OFF, per-map pins:

1. expose goal-field/ALT/portal lookup behind an immutable Atlas distance interface;
2. remove exact A* from candidate pricing on the target map class;
3. preserve exact route generation only for accepted assignments;
4. add differential fixtures against live dp_fork distance answers;
5. measure assignment legality, candidate recall, p99, and full-stack tasks.

Exit: scheduler isolation is noninferior to dp_fork and accepted route demand rises.

### R3: globally priced TrajectoryGuide

One trajectory service with subarms, not a bundle:

1. base persistent global A* trajectory;
2. lane/static artifact term;
3. opposite-flow term;
4. vertex-volume term only if its isolated arm wins;
5. causalPIBT trajectory-distance consumer;
6. versioned immutable snapshot and transactional adoption.

Start with fulfill/random/maze. Keep iron on the existing direct-field path unless
its own ABBA proves a change.

Exit 1: planner-isolation lower CI reaches at least 95% of dp_fork.

Exit 2: full-stack lower CI reaches at least 95% on every target class.

### R4: fleet shaping and map dispatch

Separate default-OFF arms:

- room active fleet cap around the proven dp_fork class boundary;
- orz active fleet cap and guide admission/share;
- iron no-op/non-regression control.

The exact value is not copied as dogma; it is a reference point for a registered
four-point sweep. A pin ships only on its map class.

### R5: deterministic parallel route construction

Only after R2/R3 functional parity:

1. immutable input snapshot;
2. independent per-agent route jobs;
3. stable output slots and deterministic tie breaks;
4. `T=1` versus `T=N` byte identity;
5. serial deterministic flow reduction first;
6. prove that wall-time reduction increases accepted route supply and tasks.

CPU utilisation or speedup without a positive task CI is not a performance win.

### R6: current parity and only then 2x

Current parity gate:

- eight paired seeds;
- same binary, ABBA order;
- every correctness/deadline/ledger gate clean;
- each class ratio lower CI at least 0.95;
- normalized portfolio lower CI above zero for an Atlas-over-dp claim.

Only after this gate should a 2x campaign begin. Its likely candidates are parallel
multi-trajectory refinement and assignment/route co-optimization, not another
local tie-break. The strict registry gate remains lower 95% CI of every class ratio
above 2.0 plus the normalized `D2` portfolio gate.

## 12. Architecture decision

Keep from Atlas:

- framework bridge and accepted-assignment identity;
- SchedulePatch legality boundary;
- deep action prefix and temporal-order contract;
- ExecutionRuntime GO/STOP authority and certification;
- conservation ledgers and deadline telemetry;
- current iron-compatible direct-field path.

Port or reimplement behind Atlas-owned interfaces:

- dp_fork-quality O(1)/ALT distance supply;
- persistent globally priced trajectories;
- map-class fleet shaping and dispatch;
- deterministic parallel guide construction.

Do not make Atlas depend at submission time on `default_planner/**` or
`src/dp_fork/**`. Differential tests may compare against the live reference in an
exempt test layer; production code remains Atlas-owned. dp_fork stays frozen as the
incumbent arm until Atlas passes the parity gate.

## 13. Final answer

Atlas is not currently better than dp_fork overall. The current canonical remote
diagnostic is five losses and one win. The plan should be revised, but the Atlas
shell should not be discarded.

The fundamental correction is:

> Stop treating the remaining gap as executor leakage, local PIBT behaviour, or a
> total order-cut recovery problem. First give Atlas the same class of cheap
> scheduler distance supply and globally priced persistent trajectory that dp_fork
> already feeds into causalPIBT, then isolate map-specific fleet shaping. Preserve
> Atlas's executor and telemetry unless a same-plan executor arm proves otherwise.

That sequence can plausibly reach dp_fork parity. A claim that it will produce
`2x dp_fork` is not yet supported; the 2x work begins only after parity is measured.

## 14. Source index

- canonical fixtures: `atlas/tools/instances.tsv`
- measurement contract: `atlas/plans/ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`
- historical ABBA: `atlas/plans/evidence/p5_remote/README.md`
- current Atlas diagnostic verifier: `atlas/plans/evidence/m0cut_v2/verify.sh`
- current scoreboard context: `leaderboard_summary.md`
- remote orchestration: `Makefile:282-305,448-466,579-581`
- Atlas live linkage: `CMakeLists.txt:143-166,193-201`
- stale engine registry: `harness/configs/engines.yaml:49-61`
- Atlas scheduler: `atlas/schedule/greedy_scheduler.cpp:35-105,233-353`
- Atlas causalPIBT: `atlas/joint/pibt.cpp:135-270,422-565`
- dp_fork scheduler/reassignment: `src/TaskScheduler.cpp:108-118,223-333`
- dp_fork causalPIBT: `src/dp_fork/pibt.cpp:92-235`
- dp_fork global search: `src/dp_fork/search.cpp:62-369`
- dp_fork search objective: `default_planner/search_node.h:111-132`
- dp_fork guide/FW rollout: `src/dp_fork/planner.cpp:456-708,2402-2413`
- dp_fork map dispatch: `src/dp_fork/map_config.h:353-493`
- dp_fork executor/TPG: `default_planner/default_executor.cpp:146-280,502-534,1042-1081`
